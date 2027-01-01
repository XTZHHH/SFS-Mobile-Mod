// ============================================================================
// TextureScan.cpp —— 扫描模组目录下的贴图包
// ----------------------------------------------------------------------------
// 职责：
//   遍历 Mods/Custom_Assets/Texture Packs/<包名>/{Color,Shadow,Shape} Textures
//   下的 *.txt，解析每个文件里的 "name" 字段，汇总成三份候选名字列表，
//   供零件编辑器“换贴图”时选择。
// 在整体流程中的位置：
//   属于只读资源索引环节；列表中保存的就是游戏变量（color_tex / shape_tex /
//   shade_tex 等）可直接接受的名字。
// 被谁调用：
//   MenuPartEditor 打开时调用 EnsureTexturesScanned()；
//   贴图弹窗里的“重新扫描”按钮直接调用 ScanTexturePacks()。
// 坑：
//   1) 三类贴图必须分别扫描、分别存表，绝不能交叉合并（名字空间不同）。
//   2) txt 不是严格 JSON，只保证含 "name": "..."，解析失败时退回文件名。
//   3) 默认只扫一次（static done），换了贴图包要手动点“重新扫描”。
// ============================================================================

#include "TextureScan.h"
#include "Log.h"
#include <dirent.h>
#include <sys/stat.h>
#include <cstring>
#include <cstdio>
#include <algorithm>
#include <strings.h>

#include "PathUtils.h"

// 贴图包根目录。目录名用下划线 Custom_Assets（与游戏内置布局一致）；
// GetModPath 会自动适配 Android 的 data/files 与 media 两种存储位置。
// 你确认过的路径：Custom_Assets（下划线）
static std::string TexturePacksDir() {
    return SFSMod::GetModPath("Mods/Custom_Assets/Texture Packs");
}

std::vector<std::string> g_colorTextureNames;
std::vector<std::string> g_shadowTextureNames;
std::vector<std::string> g_shapeTextureNames;

namespace {

// 极简 JSON 字段提取：找 "name" 后的冒号，再取引号内的内容，支持 \" 转义。
// 不引入 JSON 库是为了减少依赖，且贴图描述文件结构固定。
std::string ExtractNameField(const std::string& content) {
    size_t pos = content.find("\"name\"");
    if (pos == std::string::npos) return "";
    pos = content.find(':', pos);
    if (pos == std::string::npos) return "";
    pos = content.find('"', pos);
    if (pos == std::string::npos) return "";
    pos++;
    std::string out;
    while (pos < content.size() && content[pos] != '"') {
        if (content[pos] == '\\' && pos + 1 < content.size()) {
            out += content[pos + 1];
            pos += 2;
            continue;
        }
        out += content[pos];
        pos++;
    }
    return out;
}

// 解析失败时的兜底：去掉 .txt 后缀，用文件名当贴图名。
std::string StripTxt(const char* name) {
    std::string s = name;
    if (s.size() > 4) {
        const char* tail = s.c_str() + s.size() - 4;
        if (strcasecmp(tail, ".txt") == 0) s = s.substr(0, s.size() - 4);
    }
    return s;
}

// ★ 关键：每个目录单独扫描、单独日志，绝不串列表
// 读取上限 512KB 是为了容纳大纹理描述；超限会读取失败并记日志，不会静默跳过。
// 同名去重：同一个 name 出现在多份 txt 中时只保留一次（手机端避免列表过长）。
void ScanTxtDir(const std::string& dir, std::vector<std::string>& out, const char* tag) {
    (void)tag;
    if (!SFSMod::IsDirectory(dir)) return;
    // 通用存储工具：按扩展名过滤、返回完整路径（已排序）
    std::vector<std::string> files = SFSMod::ListFilesFull(dir, {".txt"});
    for (const auto& full : files) {
        size_t slash = full.find_last_of('/');
        std::string fileName = (slash == std::string::npos) ? full : full.substr(slash + 1);

        std::string content, name;
        // 放宽到 512KB，避免大纹理描述被静默跳过
        if (SFSMod::ReadFileAll(full, content, 512 * 1024)) {
            name = ExtractNameField(content);
            if (name.empty()) {
                AddDebugLog("TexScan: 无法解析 %s", fileName.c_str());
            }
        } else {
            AddDebugLog("TexScan: 读取失败 %s", full.c_str());
        }
        if (name.empty()) name = StripTxt(fileName.c_str());  // 兜底文件名

        if (name.empty()) continue;
        if (std::find(out.begin(), out.end(), name) == out.end()) {
            out.push_back(name);
        }
    }
}

} // namespace

// 全量扫描：清空三张表 -> 枚举所有贴图包 -> 每包扫三个固定子目录
// -> 排序（便于查找）。
void ScanTexturePacks() {
    g_colorTextureNames.clear();
    g_shadowTextureNames.clear();
    g_shapeTextureNames.clear();

    std::string root = TexturePacksDir();
    if (!SFSMod::IsDirectory(root)) {
        AddDebugLog("TexScan: root missing %s", root.c_str());
        return;
    }
    for (const auto& packName : SFSMod::ListDirs(root)) {
        std::string packPath = root + "/" + packName;

        // ★ 三个目录严格分开，绝不交叉
        ScanTxtDir(packPath + "/Color Textures",  g_colorTextureNames,  "COLOR");
        ScanTxtDir(packPath + "/Shadow Textures", g_shadowTextureNames, "SHADOW");
        ScanTxtDir(packPath + "/Shape Textures",  g_shapeTextureNames,  "SHAPE");
    }

    std::sort(g_colorTextureNames.begin(),  g_colorTextureNames.end());
    std::sort(g_shadowTextureNames.begin(), g_shadowTextureNames.end());
    std::sort(g_shapeTextureNames.begin(),  g_shapeTextureNames.end());

}

// 惰性一次性扫描：首次调用执行，之后直接返回。
void EnsureTexturesScanned() {
    static bool done = false;
    if (done) return;
    done = true;
    ScanTexturePacks();
}