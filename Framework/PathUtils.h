#pragma once
#include <string>
#include <vector>

// ==============================================================================
// 通用存储工具
// ------------------------------------------------------------------------------
// 背景：游戏在不同 Android 版本下使用的外部数据目录不同：
//   Android 10 及以下 (API <= 29) -> /storage/emulated/<user>/Android/data/<pkg>/files
//   Android 11+      (API >= 30) -> /storage/emulated/<user>/Android/media/<pkg>
// 旧版本系统中游戏不会创建 media 目录，导致模组读写配置/蓝图/贴图/覆盖图全部
// 找不到路径。这里统一按系统版本选择根目录，并处理多用户/应用分身（user id）
// 与改包名 APK（从 /proc/self/cmdline 读取真实包名），再提供通用的文件读写/
// 目录遍历接口。蓝图导出、图片覆盖、贴图扫描、悬浮图标、配置文件全部走同一套。
// ==============================================================================
namespace SFSMod {

// ---------------- 路径 ----------------

// 返回 Build.VERSION.SDK_INT，读取失败返回 0（视为低版本）
int GetAndroidSdkInt();

// 模组根目录（末尾不带 '/'）。内部会保证目录存在；若首选目录创建失败则回退到
// 另一候选，最后回退到 /data/local/tmp。结果会被缓存且线程安全。
const std::string& GetModBaseDir();

// 返回 baseDir + "/" + rel（rel 可带或不带前导 '/'）
std::string GetModPath(const std::string& rel);

// 当前根目录是否落在 data/files（低版本或回退到 data/files 时为 true）。
// 用途：Android 11+ 下 media 目录对 file:// 访问更友好，data 目录则可能
// 被 scoped storage 限制；需要给外部进程/相册暴露文件时按此选择策略。
bool IsUsingDataFilesDir();

// 确保模组根目录存在（幂等，每次调用都检查）
bool EnsureModBaseDir();

// mkdir -p，已存在则直接返回 true；任意一级创建失败返回 false
bool EnsureDirRecursive(const std::string& path);

// 为文件路径创建其父目录（例：/a/b/c.txt -> 确保 /a/b 存在）
bool EnsureParentDir(const std::string& filePath);

// ---------------- 查询 ----------------

bool FileExists(const std::string& path);
bool IsDirectory(const std::string& path);

// ---------------- 读写 ----------------

// 读取整个文件；超过 maxBytes 视为非法并返回 false
bool ReadFileAll(const std::string& path, std::string& out,
                 size_t maxBytes = 4u * 1024u * 1024u);

// 读取为文本，失败返回空串
std::string ReadFileText(const std::string& path,
                         size_t maxBytes = 4u * 1024u * 1024u);

// 覆盖写入；autoMkdir=true 时自动创建父目录
bool WriteFileAll(const std::string& path, const std::string& data,
                  bool autoMkdir = true);

// ---------------- 目录遍历 ----------------

// 返回 dir 下的条目名（不含路径），已排序。
//   dirsOnly=true 只返回子目录，false 只返回普通文件。
//   exts 非空时按扩展名过滤（大小写不敏感，需带点，如 ".txt"）
std::vector<std::string> ListDir(const std::string& dir, bool dirsOnly,
                                 const std::vector<std::string>& exts = {});

// 只列子目录名
std::vector<std::string> ListDirs(const std::string& dir);

// 列文件完整路径（dir + "/" + name），可按扩展名过滤
std::vector<std::string> ListFilesFull(const std::string& dir,
                                       const std::vector<std::string>& exts = {});

} // namespace SFSMod
