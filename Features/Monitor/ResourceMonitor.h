#pragma once

// ============ 线程信息 ============
struct ThreadInfo {
    int   tid;
    char  name[32];
    float cpuPercent;   // 占单核百分比
};

#define THREAD_TOP_MAX 16
#define TIMELINE_MAX   600   // 最近 60 秒 @ 100ms

// ============ 时间线采样点 ============
struct TimelinePoint {
    float timeSec;      // 距模组启动的秒数
    float cpuPercent;
    float pssMb;
    float fps;
};

// ============ 当前资源 ============
struct ResourceStats {
    // 内存（KB）
    long pssTotal  = 0;
    long pssDex    = 0;
    long pssNative = 0;
    long rss       = 0;

    // CPU / GPU
    float cpuPercent = 0.0f;
    float gpuPercent = -1.0f;

    // 线程 Top 16（按 CPU% 排序）
    ThreadInfo topThreads[THREAD_TOP_MAX];
    int  topThreadCount = 0;
    int  totalThreads   = 0;

    bool valid = false;
};

// ============ 峰值 ============
struct ResourcePeaks {
    long pssPeak  = 0;
    long rssPeak  = 0;
    float cpuPeak = 0.0f;
    float gpuPeak = 0.0f;
    bool valid = false;
};

// ============ 接口 ============
void StartResourceMonitor();
void GetResourceStats(ResourceStats* out);
void GetResourcePeaks(ResourcePeaks* out);
void ResetResourcePeaks();

// 时间线
void GetTimeline(TimelinePoint* out, int* outCount);

// 在 ResourceMonitor.h 末尾加上

// ============ 历史峰值线程（抓拍幽灵线程） ============
struct PeakThreadInfo {
    char name[32];
    int  tid;
    float maxCpu;
    bool valid;
};

void GetPeakThread(PeakThreadInfo* out);
void ResetPeakThread();