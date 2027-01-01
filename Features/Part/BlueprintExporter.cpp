// ============================================================================
// BlueprintExporter.cpp —— 把当前选中的零件导出为游戏蓝图文本
// ----------------------------------------------------------------------------
// 职责：
//   调用 BuildGrid.GetSelectedParts() 取选中零件，交给游戏 PartSave.CreateSaves()
//   序列化，再把 PartSave 转成 JSON 写入 Saving/Blueprints/<名字>/Blueprint.txt。
// 在整体流程中的位置：
//   BlueprintAutoImport 修改 fragment / 烧痕时，会先调用这里导出 mod_export，
//   再重新导入；用户手动导出也走这里。
// 被谁调用：
//   BlueprintAutoImport::ProcessAutoImport_MainThread（必须主线程）。
// ----------------------------------------------------------------------------
// 蓝图文件格式（Blueprint.txt，JSON）：
// {
//   "center": 10.0,                 // 蓝图中心缩放基准，导出固定 10
//   "parts": [                      // 每个零件一项
//     {
//       "n": "零件名",
//       "p": { "x": 1.0, "y": 2.0 },             // 建造平面内位置
//       "o": { "x": 1.0, "y": 1.0, "z": 0.0 },   // 缩放(x,y)与旋转角(z)
//       "t": "20.0",                             // 温度；特殊值写作 "NaN"/"Infinity"
//       "N": { 变量名: 数值 },                    // double 变量表，可省略
//       "B": { 变量名: true/false },              // bool 变量表，可省略
//       "T": { 变量名: "字符串" }                 // string 变量表（贴图/fragment 等）
//     }
//   ],
//   "stages": [],                   // 级段信息，导出时留空
//   "rotation": 0.0,                // 整张蓝图旋转
//   "offset": { "x": 0.0, "y": 0.0 },
//   "interiorView": false
// }
// 同目录还会写 Version.txt（从已有蓝图目录抄版本号，缺省 1.5.10.2）：
// 游戏靠它判断该蓝图能否被当前版本读取。
// 坑：
//   1) 数值是 JSON number，但 NaN/Infinity 不是合法 JSON，所以用字符串表示；
//      温度字段统一输出为字符串。
//   2) PartSave 字段通过固定偏移读取，布局与游戏版本绑定。
//   3) 调用 il2cpp 前必须 il2cpp_thread_attach。
// ============================================================================

#include "BlueprintExporter.h"
#include "Common.h"
#include "Log.h"
#include "PathUtils.h"
#include "PartOps.h"
#include "ObfuscatedNames.h"
#include <cstdio>
#include <cmath>
#include <cstring>
#include <cerrno>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>

// ============================================================
// JSON 工具
// ============================================================
// JSON 字符串转义：只处理会影响解析的字符（引号/反斜杠/换行/回车/制表）。
static std::string JsonEscape(const std::string& s) {
    std::string o;
    o.reserve(s.size() + 8);
    for (char c : s) {
        switch (c) {
            case '"':  o += "\\\""; break;
            case '\\': o += "\\\\"; break;
            case '\n': o += "\\n";  break;
            case '\r': o += "\\r";  break;
            case '\t': o += "\\t";  break;
            default:   o += c;
        }
    }
    return o;
}

// 数值转 JSON：标准 JSON 不接受 NaN/Infinity，所以用带引号的字符串表示；
// 其余保留 6 位小数并去掉末尾多余的 0（保证 1.0 不会变成 "1."）。
static std::string NumToJson(double v) {
    if (std::isnan(v)) return "\"NaN\"";
    if (std::isinf(v)) return v < 0 ? "\"-Infinity\"" : "\"Infinity\"";
    char buf[64];
    snprintf(buf, sizeof(buf), "%.6f", v);
    std::string s(buf);
    while (s.size() > 1 && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s += "0";
    return s;
}

// 不带引号的数字串，用于温度字段：温度在蓝图里本来就写成字符串，
// 外层再加引号，因此这里不能再转义成 "\"NaN\""。
static std::string NumToJsonRaw(double v) {
    if (std::isnan(v)) return "NaN";
    if (std::isinf(v)) return v < 0 ? "-Infinity" : "Infinity";
    char buf[64];
    snprintf(buf, sizeof(buf), "%.6f", v);
    std::string s(buf);
    while (s.size() > 1 && s.back() == '0') s.pop_back();
    if (!s.empty() && s.back() == '.') s += "0";
    return s;
}

// ============================================================
// Dictionary 遍历
// ------------------------------------------------------------
// 游戏使用 .NET Dictionary 的 il2cpp 实现，内存布局：
//   Dictionary +0x18 -> entries 数组指针
//   Dictionary +0x20 -> count
//   entries 数组 +0x18 -> length
//   entry 步长 24 字节：+0x0 hashCode(int)，+0x8 key，+0x10 value
// hashCode < 0 表示该槽位已删除，必须跳过。
// value 的类型由调用方按 kind 解释：double / bool / 指向 Il2CppString 的指针。
// ============================================================
static int DictCount(void* dict) {
    if (!dict) return 0;
    int c = *(int*)((uintptr_t)dict + Layout::kDictCount);
    return (c > 0 && c < 500) ? c : 0;
}
static int DictEntriesLen(void* dict) {
    if (!dict) return 0;
    void* ent = *(void**)((uintptr_t)dict + Layout::kDictEntries);
    if (!ent) return 0;
    int n = *(int*)((uintptr_t)ent + Layout::kArrayLength);
    return (n > 0 && n < 500) ? n : 0;
}
static uintptr_t DictEntryPtr(void* dict, int i) {
    void* ent = *(void**)((uintptr_t)dict + Layout::kDictEntries);
    return (uintptr_t)ent + Layout::kArrayData + i * Layout::kDictEntrySize;
}

// key 是 Il2CppString*，转 UTF-8 后返回；空 key 视为无效项。
static bool DictReadKey(void* dict, int i, std::string& out) {
    uintptr_t ep = DictEntryPtr(dict, i);
    if (*(int*)ep < 0) return false;
    Il2CppString* key = *(Il2CppString**)(ep + Layout::kEntryKey);
    if (!key) return false;
    out = Il2CppStringToUtf8(key);
    return !out.empty();
}
// 注意：double 与 string 共用 +0x10 这个位置，只是解释方式不同。
static bool DictReadDouble(void* dict, int i, double& out) {
    uintptr_t ep = DictEntryPtr(dict, i);
    if (*(int*)ep < 0) return false;
    out = *(double*)(ep + Layout::kEntryValue);
    return true;
}
static bool DictReadBool(void* dict, int i, bool& out) {
    uintptr_t ep = DictEntryPtr(dict, i);
    if (*(int*)ep < 0) return false;
    out = *(bool*)(ep + Layout::kEntryValue);
    return true;
}
static bool DictReadString(void* dict, int i, std::string& out) {
    uintptr_t ep = DictEntryPtr(dict, i);
    if (*(int*)ep < 0) return false;
    Il2CppString* val = *(Il2CppString**)(ep + Layout::kEntryValue);
    out = Il2CppStringToUtf8(val);
    return true;
}

// ============================================================
// PartSave -> JSON
// ============================================================
// PartSave -> JSON 片段。
// 固定偏移（与游戏版本绑定）：
//   +0x10 name(Il2CppString*)
//   +0x18 x(float) / +0x1C y(float)          建造平面位置
//   +0x20 orientation 对象（含 x/y/z 三个字段）
//   +0x28 temperature(float)
//   +0x30 N(double 变量 Dictionary)
//   +0x38 B(bool 变量 Dictionary)
//   +0x40 T(string 变量 Dictionary，含 fragment / 贴图名)
// fragmentOverride 非空时覆盖 T 里的 "fragment"，这是 AutoImport 改分段的入口。
static std::string PartSaveToJson(void* ps, const char* fragmentOverride) {
    if (!ps) return "    {}";
    std::ostringstream out;

    Il2CppString* nm = *(Il2CppString**)((uintptr_t)ps + Layout::kPartSaveName);
    std::string name = Il2CppStringToUtf8(nm);
    if (name.empty()) name = "Unknown";

    float px = *(float*)((uintptr_t)ps + Layout::kPartSaveX);
    float py = *(float*)((uintptr_t)ps + Layout::kPartSaveY);

    void* orientPtr = *(void**)((uintptr_t)ps + Layout::kPartSaveOrientation);
    float temp = *(float*)((uintptr_t)ps + Layout::kPartSaveTemperature);

    float ox_v = 1, oy_v = 1, oz_v = 0;
    if (orientPtr) {
        Il2CppClass* oc = il2cpp_object_get_class(orientPtr);
        if (oc) {
            FieldInfo* xf = il2cpp_class_get_field_from_name(oc, "x");
            FieldInfo* yf = il2cpp_class_get_field_from_name(oc, "y");
            FieldInfo* zf = il2cpp_class_get_field_from_name(oc, "z");
            if (xf) il2cpp_field_get_value(orientPtr, xf, &ox_v);
            if (yf) il2cpp_field_get_value(orientPtr, yf, &oy_v);
            if (zf) il2cpp_field_get_value(orientPtr, zf, &oz_v);
        }
    }

    // 三张变量字典：N = double，B = bool，T = string
    void* N = *(void**)((uintptr_t)ps + Layout::kPartSaveN);
    void* B = *(void**)((uintptr_t)ps + Layout::kPartSaveB);
    void* T = *(void**)((uintptr_t)ps + Layout::kPartSaveT);

    // 只输出非空字典，保持蓝图尽量短
    struct Sec { const char* key; void* dict; int kind; };
    std::vector<Sec> secs;
    if (N && DictCount(N) > 0) secs.push_back({ "N", N, 0 });
    if (B && DictCount(B) > 0) secs.push_back({ "B", B, 1 });
    if (T && DictCount(T) > 0) secs.push_back({ "T", T, 2 });

    out << "    {\n";
    out << "      \"n\": \"" << JsonEscape(name) << "\",\n";
    out << "      \"p\": {\n"
        << "        \"x\": " << NumToJson(px) << ",\n"
        << "        \"y\": " << NumToJson(py) << "\n"
        << "      },\n";
    out << "      \"o\": {\n"
        << "        \"x\": " << NumToJson(ox_v) << ",\n"
        << "        \"y\": " << NumToJson(oy_v) << ",\n"
        << "        \"z\": " << NumToJson(oz_v) << "\n"
        << "      },\n";
    out << "      \"t\": \"" << NumToJsonRaw(temp) << "\"";

    if (!secs.empty()) out << ",\n";
    else out << "\n";

    for (size_t s = 0; s < secs.size(); s++) {
        out << "      \"" << secs[s].key << "\": {\n";
        void* dict = secs[s].dict;
        int elen = DictEntriesLen(dict);
        bool firstKV = true;
        for (int k = 0; k < elen; k++) {
            std::string key;
            if (!DictReadKey(dict, k, key)) continue;
            if (!firstKV) out << ",\n";
            firstKV = false;
            out << "        \"" << JsonEscape(key) << "\": ";
            if (secs[s].kind == 0) {
                double v = 0; DictReadDouble(dict, k, v);
                out << NumToJson(v);
            } else if (secs[s].kind == 1) {
                bool v = false; DictReadBool(dict, k, v);
                out << (v ? "true" : "false");
            } else {
                std::string v; DictReadString(dict, k, v);
                if (fragmentOverride && key == "fragment") {
                    out << "\"" << JsonEscape(fragmentOverride) << "\"";
                } else {
                    out << "\"" << JsonEscape(v) << "\"";
                }
            }
        }
        out << "\n      }";
        if (s + 1 < secs.size()) out << ",";
        out << "\n";
    }
    out << "    }";
    return out.str();
}

// ============================================================
// 写文件
// ============================================================
// 写蓝图文件：
//   - 目标目录：Saving/Blueprints/<fileName>/
//   - Version.txt 从任意已存在的蓝图子目录抄一份；都没有就用默认版本，
//     因为游戏加载器要求每个蓝图目录必须带版本文件。
//   - WriteFileAll 会自动创建父目录。
static bool WriteBlueprintFile(const std::string& fileName,
                                const std::string& json) {
    // 通用存储工具：自动按系统版本选择 base 目录（data/files 或 media）
    std::string bpRoot = SFSMod::GetModPath("Saving/Blueprints");
    std::string bpDir  = bpRoot + "/" + fileName;

    std::string verContent;
    for (const auto& sub : SFSMod::ListDirs(bpRoot)) {
        std::string v;
        if (!SFSMod::ReadFileAll(bpRoot + "/" + sub + "/Version.txt", v, 4096)) continue;
        while (!v.empty() && (v.back() == '\n' || v.back() == '\r' || v.back() == ' '))
            v.pop_back();
        if (!v.empty()) { verContent = v; break; }
    }
    if (verContent.empty()) verContent = "1.5.10.2";

    // WriteFileAll 会自动创建父目录
    if (!SFSMod::WriteFileAll(bpDir + "/Blueprint.txt", json)) return false;
    SFSMod::WriteFileAll(bpDir + "/Version.txt", verContent + "\n");
    return true;
}

// ============================================================
// 导出选中
// ============================================================
// 导出选中零件：
//  1) BuildManager.main -> buildGrid -> GetSelectedParts()；
//  2) 过滤已销毁的空槽位（数组里可能有 null）；
//  3) PartSave.CreateSaves(parts) 生成存档对象数组；
//  4) 逐个转 JSON，拼成完整蓝图写盘。
// 进入前先 thread_attach：被非主线程调用时也能安全使用 il2cpp API。
bool ExportSelectedParts(const std::string& fileName, const char* fragmentOverride) {
    if (gameDomain) il2cpp_thread_attach(gameDomain);

    if (!cachedBuildManagerClass || !cachedInstanceField) return false;
    void* bm = nullptr;
    il2cpp_field_static_get_value(cachedInstanceField, &bm);
    if (!bm) return false;

    FieldInfo* bgf = il2cpp_class_get_field_from_name(cachedBuildManagerClass, OBF_FIELD_BUILD_GRID);
    if (!bgf) return false;
    void* bg = nullptr;
    il2cpp_field_get_value(bm, bgf, &bg);
    if (!bg) return false;

    Il2CppClass* bgc = il2cpp_object_get_class(bg);
    if (!bgc) return false;
    MethodInfo* gsp = il2cpp_class_get_method_from_name(bgc, OBF_METHOD_GET_SELECTED_PARTS, 0);
    if (!gsp) return false;

    Il2CppException* ex = nullptr;
    void* selectedArr = il2cpp_runtime_invoke(gsp, bg, nullptr, &ex);
    if (!selectedArr || ex) return false;
    int pcount = *(int*)((uintptr_t)selectedArr + Layout::kArrayLength);
    if (pcount <= 0) return false;

    void** src = (void**)((uintptr_t)selectedArr + Layout::kArrayData);
    int nonNullCount = 0;
    for (int i = 0; i < pcount; i++) if (src[i]) nonNullCount++;
    if (nonNullCount <= 0) return false;

    // 全是有效零件就直接复用原数组；否则新建一个紧凑数组，避免 null 传进 CreateSaves
    void* cleanArr = nullptr;
    if (nonNullCount == pcount) {
        cleanArr = selectedArr;
    } else {
        Il2CppClass* arrCls = il2cpp_object_get_class(selectedArr);
        Il2CppClass* elemCls = il2cpp_class_get_element_class
                               ? il2cpp_class_get_element_class(arrCls) : nullptr;
        if (!elemCls || !il2cpp_array_new) return false;
        Il2CppArray* newArr = il2cpp_array_new(elemCls, nonNullCount);
        if (!newArr) return false;
        // 新数组要活到 CreateSaves 调用结束，先钉住防止中途 GC
        if (il2cpp_gchandle_new) il2cpp_gchandle_new((Il2CppObject*)newArr, true);
        void** dst = (void**)((uintptr_t)newArr + Layout::kArrayData);
        int di = 0;
        for (int i = 0; i < pcount; i++) if (src[i]) dst[di++] = src[i];
        cleanArr = newArr;
    }

    // PartSave 类提供静态方法 CreateSaves(零件数组) -> PartSave[]
    Il2CppClass* psc = FindClassByNameAcrossAssemblies(OBF_PartSave);
    if (!psc) return false;
    MethodInfo* cs = il2cpp_class_get_method_from_name(psc, OBF_METHOD_CREATE_SAVES, 1);
    if (!cs) return false;
    void* csArgs[1] = { cleanArr };
    Il2CppException* ex2 = nullptr;
    void* savesArr = il2cpp_runtime_invoke(cs, nullptr, csArgs, &ex2);
    if (!savesArr || ex2) return false;

    int scount = *(int*)((uintptr_t)savesArr + Layout::kArrayLength);
    if (scount <= 0) return false;
    void** sdata = (void**)((uintptr_t)savesArr + Layout::kArrayData);

    // 顶层字段顺序无关，这里按可读性排列
    std::ostringstream out;
    out << "{\n";
    out << "  \"center\": 10.0,\n";
    out << "  \"parts\": [\n";
    for (int i = 0; i < scount; i++) {
        if (i > 0) out << ",\n";
        out << PartSaveToJson(sdata[i], fragmentOverride);
    }
    out << "\n  ],\n";
    out << "  \"stages\": [],\n";
    out << "  \"rotation\": 0.0,\n";
    out << "  \"offset\": {\n"
        << "    \"x\": 0.0,\n"
        << "    \"y\": 0.0\n"
        << "  },\n";
    out << "  \"interiorView\": false\n";
    out << "}\n";

    return WriteBlueprintFile(fileName, out.str());
}