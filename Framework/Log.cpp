#include "Log.h"
#include "PathUtils.h"
#include <cstdarg>
#include <cstdio>
#include <android/log.h>
#include <fstream>
#include <mutex>
#include <sys/stat.h>
#include <cerrno>

// ==============================================================================
// Log.cpp —— 日志三路输出：内存环形队列 / logcat / 文件
// ------------------------------------------------------------------------------
// 为什么要三路：
//   - 内存队列给游戏内“日志”窗口实时显示，不需要 adb；
//   - logcat 方便开发者用 adb logcat 过滤 "SFSMod" 现场排查；
//   - 文件让用户在不方便连电脑时也能把日志发出来。
//
// 并发设计：两把独立的锁。
//   logMutex   只保护内存队列（极短临界区）；
//   s_fileMutex 保护文件写与路径初始化（磁盘 IO 慢，不能占着 logMutex）。
// 若合并成一把锁，游戏线程写日志时会因为等磁盘而卡住渲染/逻辑。
//
// 注意：PathUtils.cpp 内部刻意不调用 AddDebugLog，正是为了避免
// “拿 s_fileMutex -> 初始化路径 -> 再调 AddDebugLog -> 再拿 s_fileMutex”的死锁。
// ==============================================================================

#define LOG_TAG "SFSMod"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

std::deque<std::string> debugLogs;
std::mutex logMutex;

static std::string s_logPath;
static std::ofstream* s_file = nullptr;
static std::mutex s_fileMutex;
static bool s_pathInited = false;

// 首次写日志时才解析路径：此时 PathUtils 的目录探测通常已完成，
// 也避免在静态初始化阶段做文件系统操作（那时代码/环境还不完整）。
// 文件采用 trunc 模式：每次启动覆盖，防止日志无限增长占满用户存储。
static void InitLogPath() {
    if (s_pathInited) return;
    s_pathInited = true;
    // 统一按 Android 版本选择根目录（PathUtils 内部已保证目录存在并带回退）
    s_logPath = SFSMod::GetModPath("sfsmod_debug.log");
}

void AddDebugLog(const char* fmt, ...) {
    // 定长缓冲避免每次日志都堆分配；超长内容直接截断，日志不允许影响主流程。
    char buffer[512];
    va_list args; va_start(args, fmt);
    vsnprintf(buffer, sizeof(buffer), fmt, args); va_end(args);

    {
        // 内存队列上限 300 条。deque 头部弹出是 O(1)，
        // 因此高频日志也不会造成明显卡顿。
        std::lock_guard<std::mutex> lock(logMutex);
        debugLogs.emplace_back(buffer);
        if (debugLogs.size() > 300) debugLogs.pop_front();   // ★ O(1)
    }
    LOGI("%s", buffer);

    {
        // 文件写入独立加锁；每行 flush 是为了进程被杀时尽量不丢最后几条日志，
        // 代价是频繁 IO，所以日志本身要克制（不要每帧刷）。
        std::lock_guard<std::mutex> flock(s_fileMutex);
        InitLogPath();
        if (!s_file) {
            s_file = new std::ofstream(s_logPath, std::ios::out | std::ios::trunc);
        }
        if (s_file && s_file->is_open()) {
            *s_file << buffer << "\n";
            s_file->flush();
        }
    }
}