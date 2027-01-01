// ============================================================================
// BlueprintAutoImport.cpp —— 用“导出-修改-重导入”实现零件结构修改
// ----------------------------------------------------------------------------
// 背景 / 为什么这样设计：
//   游戏的 fragment（左右半分割）、烧痕挂接没有可用的运行时修改 API。
//   唯一可靠的路径是：
//     选中零件导出为蓝图 -> 修改 PartSave 数据 ->
//     holdGrid.StartImport(Blueprint) 重新生成 -> 删除旧零件 ->
//     把新零件挪回原位置。
//   本文件就是这条流水线。
// 在整体流程中的位置：
//   UI（MenuPartEditor）通过 QueueAutoImportFragment / QueueAutoImportBurns 入队；
//   主线程 tick 调用：
//     ProcessAutoImport_MainThread()          —— 导出 + 关界面，延迟 30 帧
//     ProcessDelayedStartImport_MainThread()   —— 真正执行导入、刷新网格
// 被谁调用：
//   菜单 / 主循环 tick。
// 坑：
//   1) 必须等 UI 关闭、建造界面重建完成后再导入，所以用 30 帧延迟；
//      否则 StartImport 会与界面状态冲突。
//   2) 流程中 new 出来的托管对象（选中数组、PartSave 数组、Blueprint、
//      fragment 字符串）必须 gchandle 钉住，防止在调用间隙被 GC 回收。
//   3) 新零件位置靠 ctx.origPos 按下标恢复，顺序必须与 saves 对齐。
//   4) 导入后新零件出现在 activeGrid 零件列表的尾部，顺序依赖游戏实现。
// ============================================================================

#include "BlueprintAutoImport.h"
#include "BlueprintExporter.h"
#include "Log.h"
#include "PartOps.h"
#include "Variables.h"
#include "MenuCommon.h"
#include "ObfuscatedNames.h"
#include <cstring>
#include <cstdint>
#include <string>
#include <mutex>
#include <vector>
#include <utility>

// ============================================================
// 操作类型
// ============================================================
namespace {

// 三种操作：改 fragment / 加烧痕 / 移除烧痕。
struct ImportOp {
    enum Kind { SetFragment, AddBurns, RemoveBurns };
    Kind kind = SetFragment;
    std::string fragment;
};

struct Queue {
    std::mutex mtx;
    ImportOp op;
    bool pending = false;
};

// g_queue 是“请求队列”，g_delay 是“延迟执行队列”：
// 第一次 tick 只做导出并关 UI，30 帧后才真正 StartImport；
// 用 --g_delayTicks 倒数，跨帧保存进度。
Queue g_queue;
Queue g_delay;
int g_delayTicks = 0;

int g_refreshTicks = 0;
void* g_refreshTarget = nullptr;

}

// ============================================================
// IL2CPP 通用辅助
// ============================================================
namespace {

// ────── IL2CPP 调用小工具 ──────
struct Call {
    void* ret = nullptr;
    Il2CppException* ex = nullptr;
    bool ok() const { return ex == nullptr; }
};

// 统一封装 runtime_invoke，同时捕获异常，避免异常逃逸导致进程崩溃。
Call Invoke(MethodInfo* m, void* obj, void** args = nullptr) {
    Call c;
    if (m) c.ret = il2cpp_runtime_invoke(m, obj, args, &c.ex);
    return c;
}

// 读静态字段（例如 ScreenManager.main、BuildManager.main）。
void* GetStatic(Il2CppClass* c, const char* name) {
    if (!c) return nullptr;
    FieldInfo* f = il2cpp_class_get_field_from_name(c, name);
    if (!f) return nullptr;
    void* v = nullptr;
    il2cpp_field_static_get_value(f, &v);
    return v;
}

// 读实例字段；对象为空或字段不存在时返回 nullptr。
void* GetField(void* obj, const char* name) {
    if (!obj) return nullptr;
    Il2CppClass* c = il2cpp_object_get_class(obj);
    FieldInfo* f = c ? il2cpp_class_get_field_from_name(c, name) : nullptr;
    if (!f) return nullptr;
    void* v = nullptr;
    il2cpp_field_get_value(obj, f, &v);
    return v;
}

} // namespace

// ============================================================
// 数组 / List / Dictionary
// ============================================================
namespace {

// il2cpp 数组布局：+0x18 = length，+0x20 = 元素指针起始。
int ArrayLen(void* arr) {
    if (!arr) return 0;
    int n = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    return (n > 0 && n < 500) ? n : 0;
}

void** ArrayData(void* arr) {
    return arr ? (void**)((uintptr_t)arr + Layout::kArrayData) : nullptr;
}

// List<T> 直接读 _size，避免泛型反射。
int ListSize(void* list) {
    if (!list) return 0;
    Il2CppClass* c = il2cpp_object_get_class(list);
    FieldInfo* f = c ? il2cpp_class_get_field_from_name(c, "_size") : nullptr;
    if (!f) return 0;
    int n = 0;
    il2cpp_field_get_value(list, f, &n);
    return (n > 0 && n < 500) ? n : 0;
}

void** ListItems(void* list) {
    if (!list) return nullptr;
    Il2CppClass* c = il2cpp_object_get_class(list);
    FieldInfo* f = c ? il2cpp_class_get_field_from_name(c, "_items") : nullptr;
    if (!f) return nullptr;
    void* arr = nullptr;
    il2cpp_field_get_value(list, f, &arr);
    return ArrayData(arr);
}

// Dictionary.entries 数组 +0x18 是长度；entry 步长 24 字节。
int DictLen(void* dict) {
    if (!dict) return 0;
    void* ent = *(void**)((uintptr_t)dict + Layout::kDictEntries);
    if (!ent) return 0;
    int n = *(int*)((uintptr_t)ent + Layout::kArrayLength);
    return (n > 0 && n < 500) ? n : 0;
}

uintptr_t DictEntry(void* dict, int i) {
    return (uintptr_t)(*(void**)((uintptr_t)dict + Layout::kDictEntries))
           + Layout::kArrayData + i * Layout::kDictEntrySize;
}

// entry +0x0 的 hashCode < 0 表示该槽位已删除，必须跳过。
std::string DictKey(void* dict, int i) {
    uintptr_t ep = DictEntry(dict, i);
    if (*(int*)ep < 0) return "";
    return Il2CppStringToUtf8(*(Il2CppString**)(ep + Layout::kEntryKey));
}

// 只替换 value 指针（string 字典）；游戏读取时就会拿到新字符串。
void DictSetValue(void* dict, int i, Il2CppString* s) {
    *(Il2CppString**)(DictEntry(dict, i) + Layout::kEntryValue) = s;
}

} // namespace

// ============================================================
// 定位入口
// ============================================================
namespace {

// BuildManager.main 是游戏唯一的建造管理器静态实例。
void* GetBuildManager() {
    Il2CppClass* c = FindClassByNameAcrossAssemblies(OBF_BuildManager);
    return c ? GetStatic(c, "main") : nullptr;
}

// BuildState 通过启动时缓存的静态字段取，缺失时返回空。
void* GetBuildState() {
    if (!cachedBuildManagerClass || !cachedInstanceField) return nullptr;
    void* v = nullptr;
    il2cpp_field_static_get_value(cachedInstanceField, &v);
    return v;
}

// ScreenManager 用于关闭当前 UI 栈（导入前必须关掉编辑界面）。
// 宏命中后还额外验证 CloseStack 方法存在，防止同名类误匹配。
Il2CppClass* FindScreenManager() {
    static Il2CppClass* cached = nullptr;
    if (cached) return cached;

    cached = FindClassByNameAcrossAssemblies(OBF_ScreenManager);
    if (!cached) {
        AddDebugLog("ScreenMgr: WARN macro miss -> %s", OBF_ScreenManager);
        return nullptr;
    }

    if (!il2cpp_class_get_method_from_name(cached, OBF_METHOD_CLOSE_STACK, 0)) {
        AddDebugLog("ScreenMgr: WARN macro hit but no CloseStack -> %s", OBF_ScreenManager);
        cached = nullptr;
        return nullptr;
    }

    return cached;
}

// 关闭所有打开的 UI 界面；失败不致命，只影响导入时的界面状态。
bool CloseUIStack() {
    Il2CppClass* c = FindScreenManager();
    if (!c) return false;
    void* main = GetStatic(c, "main");
    if (!main) return false;
    Invoke(il2cpp_class_get_method_from_name(c, OBF_METHOD_CLOSE_STACK, 0), main);
    return true;
}

} // namespace

// ============================================================
// 导入上下文
// ============================================================
namespace {

// ────── 导入上下文 ──────
// 一次导入涉及多个托管对象，全部 Pin 住，DoStartImport 结束统一 ReleaseAll。
// 包括：选中零件数组、PartSave 数组、每个 PartSave、Blueprint、fragment 字符串。
// 少 pin 一个，就可能在两次 il2cpp 调用之间被 GC 回收。
struct ImportCtx {
    void* buildManager = nullptr;
    void* holdGrid = nullptr;
    void* buildGrid = nullptr;
    void* selected = nullptr;
    void* savesArr = nullptr;
    int selectedCount = 0;
    int savesCount = 0;
    int startIdx = 0;
    std::vector<std::pair<float, float>> origPos;

    // ★ 所有 pin 的 handle 统一存这里，DoStartImport 结束统一 free
    std::vector<Il2CppGCHandle> handles;

    // Pin：建立强引用句柄；返回空表示失败（不加入列表）。
    Il2CppGCHandle Pin(Il2CppObject* o) {
        Il2CppGCHandle h = il2cpp_gchandle_new(o, true);
        if (h) handles.push_back(h);
        return h;
    }
    void ReleaseAll() {
        for (Il2CppGCHandle h : handles) if (h) il2cpp_gchandle_free(h);
        handles.clear();
    }
};

// 收集导入所需对象并记录旧零件位置：
//   buildManager.holdGrid / buildState.buildGrid / GetSelectedParts()
// 位置记录保证新旧零件按下标一一对应。
bool PrepareContext(ImportCtx& ctx) {
    ctx.buildManager = GetBuildManager();
    if (!ctx.buildManager) return false;

    ctx.holdGrid = GetField(ctx.buildManager, "holdGrid");
    if (!ctx.holdGrid) return false;

    void* bs = GetBuildState();
    if (!bs) return false;

    ctx.buildGrid = GetField(bs, "buildGrid");
    if (!ctx.buildGrid) return false;

    Il2CppClass* bgc = il2cpp_object_get_class(ctx.buildGrid);
    auto r = Invoke(il2cpp_class_get_method_from_name(bgc, OBF_METHOD_GET_SELECTED_PARTS, 0),
                    ctx.buildGrid);
    if (!r.ok() || !r.ret) return false;

    ctx.selected = r.ret;
    ctx.Pin((Il2CppObject*)ctx.selected);
    ctx.selectedCount = ArrayLen(ctx.selected);
    if (ctx.selectedCount <= 0) return false;

    // 记录原零件 localPosition（null 补 {0,0}，保证 origPos.size() == selectedCount）
    // 记录每个旧零件的 localPosition；取不到就记 (0,0)，但绝不跳过，
    // 否则 origPos 与 selected 的下标会错位。
    void** data = ArrayData(ctx.selected);
    ctx.origPos.clear();
    ctx.origPos.reserve((size_t)ctx.selectedCount);
    for (int i = 0; i < ctx.selectedCount; i++) {
        void* p = data[i];
        bool ok = false;
        if (p) {
            Il2CppClass* pc = il2cpp_object_get_class(p);
            auto tr = Invoke(il2cpp_class_get_method_from_name(pc, "get_transform", 0), p);
            if (tr.ok() && tr.ret) {
                Il2CppClass* tc = il2cpp_object_get_class(tr.ret);
                auto pos = Invoke(il2cpp_class_get_method_from_name(tc, "get_localPosition", 0), tr.ret);
                if (pos.ok() && pos.ret) {
                    Vector3* v = (Vector3*)il2cpp_object_unbox((Il2CppObject*)pos.ret);
                    if (v) { ctx.origPos.emplace_back(v->x, v->y); ok = true; }
                }
            }
        }
        if (!ok) ctx.origPos.emplace_back(0.0f, 0.0f);
    }

    return true;
}

// 生成 PartSave 数组并按操作类型修改：
//   SetFragment  -> 改 T 字典里的 "fragment" 值（新字符串需 pin）
//   AddBurns     -> ApplyBurnsToPartSave（内部自行 pin BurnSave）
//   RemoveBurns  -> RemoveBurnsFromPartSave
bool PrepareSaves(ImportCtx& ctx, const ImportOp& op) {
    Il2CppClass* psc = FindClassByNameAcrossAssemblies(OBF_PartSave);
    if (!psc) return false;

    void* args[1] = { ctx.selected };
    auto r = Invoke(il2cpp_class_get_method_from_name(psc, OBF_METHOD_CREATE_SAVES, 1),
                    nullptr, args);
    if (!r.ok() || !r.ret) return false;

    ctx.savesArr = r.ret;
    ctx.Pin((Il2CppObject*)ctx.savesArr);
    ctx.savesCount = ArrayLen(ctx.savesArr);
    if (ctx.savesCount <= 0) return false;

    void** data = ArrayData(ctx.savesArr);
    for (int i = 0; i < ctx.savesCount; i++) {
        void* ps = data[i];
        if (!ps) continue;
        ctx.Pin((Il2CppObject*)ps);

        if (op.kind == ImportOp::SetFragment) {
            void* T = *(void**)((uintptr_t)ps + Layout::kPartSaveT);
            if (T) {
                for (int k = 0; k < DictLen(T); k++) {
                    if (DictKey(T, k) != "fragment") continue;
                    Il2CppString* s = il2cpp_string_new(op.fragment.c_str());
                    if (s) {
                        ctx.Pin((Il2CppObject*)s);
                        DictSetValue(T, k, s);
                    }
                    break;
                }
            }
        } else if (op.kind == ImportOp::AddBurns) {
            ApplyBurnsToPartSave(ps);
        } else if (op.kind == ImportOp::RemoveBurns) {
            RemoveBurnsFromPartSave(ps);
        }
    }
    return true;
}

// 构造一个空的 Blueprint 对象，再按“字段名 -> 偏移”直接 memcpy 写字段：
// parts / center / rotation / offset / interiorView。
// 这些是公开纯数据字段，直接写比逐个调 setter 简单可靠。
void* BuildBlueprint(ImportCtx& ctx) {
    Il2CppClass* bpc = FindClassByNameAcrossAssemblies(OBF_Blueprint);
    if (!bpc) return nullptr;

    Il2CppObject* bp = il2cpp_object_new(bpc);
    if (!bp) return nullptr;
    ctx.Pin(bp);

    Invoke(il2cpp_class_get_method_from_name(bpc, ".ctor", 0), bp);

    double center = 10.0;
    float rotation = 0.0f;
    float offset[2] = { 0, 0 };
    uint8_t interior = 0;

    // 字段名 -> 源数据。offset 用数组传入，其内存正好是连续的 x, y。
    struct Entry { const char* name; const void* src; size_t size; };
    const Entry entries[] = {
        { "parts",        &ctx.savesArr, sizeof(void*) },
        { "center",       &center,       sizeof(center) },
        { "rotation",     &rotation,     sizeof(rotation) },
        { "offset",       offset,        sizeof(offset) },
        { "interiorView", &interior,     sizeof(interior) },
    };
    for (const auto& e : entries) {
        FieldInfo* f = il2cpp_class_get_field_from_name(bpc, e.name);
        if (!f) continue;
        size_t off = il2cpp_field_get_offset(f);
        if (off == 0 || off > 0x1000) continue;
        memcpy((char*)bp + off, e.src, e.size);
    }
    return bp;
}

} // namespace

// ============================================================
// 执行
// ============================================================
namespace {

// EndHold(false)：结束“手持放置”状态并合并到网格，导入后必须调用。
bool AutoMerge(void* holdGrid) {
    Il2CppClass* hgc = il2cpp_object_get_class(holdGrid);
    MethodInfo* m = il2cpp_class_get_method_from_name(hgc, OBF_METHOD_END_HOLD, 1);
    if (!m) return false;
    bool f = false;
    void* args[1] = { &f };
    return Invoke(m, holdGrid, args).ok();
}

// 删除旧零件：
//   buildGrid.RemoveParts(true, true, selected) 处理建造网格侧；
//   再逐个调用零件自己的 DestroyPart 释放对象。
// 两步都要做：只调其一可能留下幽灵零件或崩溃。
void RemoveOldParts(ImportCtx& ctx) {
    Il2CppClass* bgc = il2cpp_object_get_class(ctx.buildGrid);
    MethodInfo* rp = il2cpp_class_get_method_from_name(bgc, OBF_METHOD_REMOVE_PARTS, 3);
    if (rp) {
        bool t1 = true, t2 = true;
        void* args[3] = { &t1, &t2, ctx.selected };
        Invoke(rp, ctx.buildGrid, args);
    }

    void** data = ArrayData(ctx.selected);
    for (int i = 0; i < ctx.selectedCount; i++) {
        void* p = data[i];
        if (!p) continue;
        Il2CppClass* pc = il2cpp_object_get_class(p);
        MethodInfo* dp = il2cpp_class_get_method_from_name(pc, OBF_METHOD_DESTROY_PART, 3);
        if (!dp) continue;
        bool f1 = false, f2 = false;
        int reason = 0;
        void* args[3] = { &f1, &f2, &reason };
        Invoke(dp, p, args);
    }
}

// 遍历 activeGrid.partsHolder.parts，逐个 RegenerateMesh，
// 让新导入的零件正确重建网格（导入时网格数据可能还是空的）。
void RefreshBuildGridParts(void* buildGrid) {
    if (!buildGrid) return;
    void* ag = GetField(buildGrid, "activeGrid");
    if (!ag) return;
    void* holder = GetField(ag, "partsHolder");
    if (!holder) return;
    void* list = GetField(holder, "parts");
    if (!list) return;

    int total = ListSize(list);
    void** items = ListItems(list);
    if (!items) return;

    for (int i = 0; i < total; i++) {
        void* p = items[i];
        if (!p) continue;
        Il2CppClass* pc = il2cpp_object_get_class(p);
        MethodInfo* rm = il2cpp_class_get_method_from_name(pc, OBF_METHOD_REGENERATE_MESH, 0);
        if (!rm) continue;
        Invoke(rm, p);
    }
}

// 把新零件设为选中，恢复用户原来的选择状态：
// 优先走 selector.selected 列表的 Clear/Add；
// 没有 Add 方法时退化为直接构造数组写字段。
void SelectNewParts(void* buildManager, const std::vector<void*>& newParts) {
    if (newParts.empty()) return;
    void* selector = GetField(buildManager, "selector");
    if (!selector) return;

    Il2CppClass* selClass = il2cpp_object_get_class(selector);
    FieldInfo* selF = il2cpp_class_get_field_from_name(selClass, OBF_FIELD_SELECTED);
    if (!selF) return;

    void* selected = nullptr;
    il2cpp_field_get_value(selector, selF, &selected);
    if (!selected) return;

    Il2CppClass* lc = il2cpp_object_get_class(selected);
    MethodInfo* clearM = il2cpp_class_get_method_from_name(lc, "Clear", 0);
    if (clearM) {
        Invoke(clearM, selected);
        MethodInfo* addM = il2cpp_class_get_method_from_name(lc, "Add", 1);
        if (addM) {
            for (void* p : newParts) {
                void* args[1] = { p };
                Invoke(addM, selected, args);
            }
        }
    } else {
        Il2CppClass* elemCls = il2cpp_class_get_element_class(lc);
        if (!elemCls) return;
        Il2CppArray* newArr = il2cpp_array_new(elemCls, newParts.size());
        if (!newArr) return;
        // 该数组会被 selector 长期持有，句柄故意不释放（泄漏可接受，避免悬空）
        il2cpp_gchandle_new((Il2CppObject*)newArr, true);  // 长生命周期，泄漏可接受
        void** data = (void**)((uintptr_t)newArr + Layout::kArrayData);
        for (size_t i = 0; i < newParts.size(); i++) data[i] = newParts[i];
        il2cpp_field_set_value(selector, selF, newArr);
    }
}

} // namespace

// ============================================================
// 主流程
// ============================================================
namespace {

// 核心流程：
//   准备上下文 -> 修改 PartSave -> 构造 Blueprint ->
//   holdGrid.StartImport(bp) -> EndHold 合并 ->
//   从 activeGrid 列表尾部取出新零件并恢复位置 ->
//   删除旧零件 -> 刷新网格 -> 重新选中新零件。
// 末尾必须 ReleaseAll，否则所有 pin 都会泄漏。
bool DoStartImport(const ImportOp& op) {
    ImportCtx ctx;
    if (!PrepareContext(ctx)) { ctx.ReleaseAll(); return false; }
    if (!PrepareSaves(ctx, op)) { ctx.ReleaseAll(); return false; }

    void* bp = BuildBlueprint(ctx);
    if (!bp) { ctx.ReleaseAll(); return false; }

    Il2CppClass* hgc = il2cpp_object_get_class(ctx.holdGrid);
    MethodInfo* si = il2cpp_class_get_method_from_name(hgc, OBF_METHOD_START_IMPORT, 2);
    if (!si) { ctx.ReleaseAll(); return false; }
    void* siArgs[2] = { bp, nullptr };
    auto siR = Invoke(si, ctx.holdGrid, siArgs);
    if (!siR.ok()) { ctx.ReleaseAll(); return false; }

    if (!AutoMerge(ctx.holdGrid)) { ctx.ReleaseAll(); return false; }

    void* ag = GetField(ctx.buildGrid, "activeGrid");
    if (!ag) { ctx.ReleaseAll(); return false; }
    void* newHolder = GetField(ag, "partsHolder");
    if (!newHolder) { ctx.ReleaseAll(); return false; }
    void* newList = GetField(newHolder, "parts");
    if (!newList) { ctx.ReleaseAll(); return false; }

    int total = ListSize(newList);
    void** items = ListItems(newList);

    std::vector<void*> newParts;
    // 新零件被追加到列表末尾；数量足够才认为导入成功
    if (items && total >= ctx.savesCount) {
        int startIdx = total - ctx.savesCount;
        for (int i = 0; i < ctx.savesCount; i++) {
            void* p = items[startIdx + i];
            if (!p) continue;
            newParts.push_back(p);

            // ★ 越界保护
            if (i >= (int)ctx.origPos.size()) continue;
            Il2CppClass* pc = il2cpp_object_get_class(p);
            auto tr = Invoke(il2cpp_class_get_method_from_name(pc, "get_transform", 0), p);
            if (tr.ok() && tr.ret) {
                Il2CppClass* tc = il2cpp_object_get_class(tr.ret);
                MethodInfo* setter = il2cpp_class_get_method_from_name(tc, "set_localPosition", 1);
                if (setter) {
                    struct V3 { float x, y, z; };
                    V3 v = { ctx.origPos[i].first, ctx.origPos[i].second, 0 };
                    void* args[1] = { &v };
                    Invoke(setter, tr.ret, args);
                }
            }
        }
    }

    // 先删旧件再刷新网格：避免新旧零件同时参与自适应/对齐计算
    RemoveOldParts(ctx);
    RefreshBuildGridParts(ctx.buildGrid);
    // 再延迟 10 帧补一次网格刷新，等游戏内部状态稳定
    g_refreshTarget = ctx.buildGrid;
    g_refreshTicks = 10;

    if (!newParts.empty()) SelectNewParts(ctx.buildManager, newParts);

    // 所有 pin 必须解除；此时新零件已由网格/选择器持有
    ctx.ReleaseAll();
    return true;
}

} // namespace

// ============================================================
// 对外接口
// ============================================================
// 入队修改 fragment；空字符串表示恢复整块。
// 这里只改队列（加锁），真正的导出/导入在主线程分两个阶段完成。
void QueueAutoImportFragment(const char* fragment) {
    std::lock_guard<std::mutex> lk(g_queue.mtx);
    g_queue.op.kind = ImportOp::SetFragment;
    g_queue.op.fragment = fragment ? fragment : "";
    g_queue.pending = true;
}

// 入队添加 / 移除烧痕。
// 与 fragment 共用同一个请求槽位，后入队的操作会覆盖先入队的。
void QueueAutoImportBurns(bool enable) {
    std::lock_guard<std::mutex> lk(g_queue.mtx);
    g_queue.op.kind = enable ? ImportOp::AddBurns : ImportOp::RemoveBurns;
    g_queue.op.fragment.clear();
    g_queue.pending = true;
}

// 第一阶段（主线程）：导出当前选中零件为 mod_export，关闭 UI 栈，
// 然后把真正的导入推迟 30 帧。
// 延时目的：给游戏时间完成 UI 关闭与建造界面重建，
// 否则 StartImport 会与正在关闭的界面状态冲突。
void ProcessAutoImport_MainThread() {
    ImportOp op;
    {
        std::lock_guard<std::mutex> lk(g_queue.mtx);
        if (!g_queue.pending) return;
        op = g_queue.op;
        g_queue.pending = false;
    }

    if (op.kind == ImportOp::SetFragment) {
        // 导出时就把 fragment 覆盖进 PartSave 的 T 字典，
        // 这样重新导入得到的就是改好分段的零件。
        ExportSelectedParts("mod_export", op.fragment.c_str());
    } else {
        ExportSelectedParts("mod_export", "");
    }

    CloseUIStack();

    std::lock_guard<std::mutex> lk(g_delay.mtx);
    g_delay.op = op;
    g_delayTicks = 30;
    g_delay.pending = true;
}

// 第二阶段（主线程）：先处理导入后的延迟网格刷新（10 帧），
// 再检查延迟队列是否到期，到期则执行 DoStartImport。
void ProcessDelayedStartImport_MainThread() {
    if (g_refreshTicks > 0) {
        if (--g_refreshTicks == 0) {
            if (g_refreshTarget) {
                RefreshBuildGridParts(g_refreshTarget);
                g_refreshTarget = nullptr;
            }
        }
    }

    ImportOp op;
    {
        std::lock_guard<std::mutex> lk(g_delay.mtx);
        if (!g_delay.pending) return;
        if (--g_delayTicks > 0) return;
        op = g_delay.op;
        g_delay.pending = false;
    }
    if (!DoStartImport(op)) {
        ShowToast("操作失败", 2.5);
    }
}