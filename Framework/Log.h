#pragma once
#include <deque>
#include <string>
#include <mutex>

// ==============================================================================
// Log.h —— 极简日志：环形内存缓冲 + logcat + 文件
// ------------------------------------------------------------------------------
// debugLogs 供游戏内“日志”窗口直接遍历显示；logMutex 保护它。
// 之所以用 deque：超过上限时从头部弹出是 O(1)，而 vector 的 erase 是 O(n)，
// 日志在海量输出时不希望拖慢游戏线程。
// AddDebugLog 是 printf 风格可变参数，内部加锁且可被任意线程调用。
// ==============================================================================

extern std::deque<std::string> debugLogs;
extern std::mutex logMutex;

// 追加一条日志（printf 格式）。超过 512 字节会被截断。
void AddDebugLog(const char* fmt, ...);