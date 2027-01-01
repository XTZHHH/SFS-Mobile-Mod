#include "ResourceMonitor.h"
#include "Common.h"
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cmath>
#include <string>
#include <mutex>
#include <thread>
#include <chrono>
#include <unistd.h>
#include <dirent.h>

extern double GetCurrentTime();

// ============ 全局状态 ============
static ResourceStats g_stats;
static ResourcePeaks g_peaks;
static PeakThreadInfo g_peakThread = {0}; // ★ 新增：记录最高峰值线程
static TimelinePoint g_timeline[TIMELINE_MAX];
static int           g_timelineHead  = 0;
static int           g_timelineCount = 0;
static std::mutex    g_statsMutex;

static double        g_startTime = 0.0;   // 采样线程启动时间

// ============ 逐线程 CPU 追踪 ============
struct ThreadPrev {
    int tid;
    unsigned long long utime, stime;
};
static ThreadPrev    g_prevThreads[64];
static int           g_prevThreadCount = 0;

// ============ 文件读取工具 ============
static bool ReadFileToString(const char* path, std::string& out) {
    FILE* f = fopen(path, "r");
    if (!f) return false;
    char buf[1024];
    size_t n;
    out.clear();
    while ((n = fread(buf, 1, sizeof(buf), f)) > 0) out.append(buf, n);
    fclose(f);
    return !out.empty();
}

// ============ smaps 解析 ============
static void ParseSmaps(const char* path, long* totalPss, long* dexPss, long* nativePss) {
    FILE* f = fopen(path, "r");
    if (!f) return;
    char line[512];
    bool isDex = false, isNative = false;
    while (fgets(line, sizeof(line), f)) {
        if (strchr(line, '/') || (strlen(line) > 20 && !strchr(line, ':'))) {
            isDex    = (strstr(line, ".dex") || strstr(line, ".vdex") || strstr(line, ".oat"));
            isNative = (strstr(line, ".so") != nullptr);
        }
        if (strncmp(line, "Pss:", 4) == 0) {
            long pss = strtol(line + 4, nullptr, 10);
            *totalPss += pss;
            if (isDex)    *dexPss    += pss;
            if (isNative) *nativePss += pss;
        }
    }
    fclose(f);
}

// ============ RSS ============
static long ReadRssKb() {
    FILE* f = fopen("/proc/self/status", "r");
    if (!f) return 0;
    char line[256];
    long rss = 0;
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "VmRSS:", 6) == 0) {
            rss = strtol(line + 6, nullptr, 10);
            break;
        }
    }
    fclose(f);
    return rss;
}

// ============ 读线程 stat（utime / stime） ============
struct CpuSample { unsigned long long utime, stime; };
static bool ReadStatFile(const char* path, CpuSample* out) {
    FILE* f = fopen(path, "r");
    if (!f) return false;
    char buf[2048];
    if (!fgets(buf, sizeof(buf), f)) { fclose(f); return false; }
    fclose(f);
    char* p = strrchr(buf, ')');
    if (!p) return false;
    p++;
    int field = 3;
    char* tok = strtok(p, " ");
    while (tok) {
        if (field == 14) out->utime = strtoull(tok, nullptr, 10);
        if (field == 15) { out->stime = strtoull(tok, nullptr, 10); return true; }
        tok = strtok(nullptr, " ");
        field++;
    }
    return false;
}

// ============ 读线程名 ============
static void ReadThreadName(int tid, char* out, size_t outSize) {
    char path[128];
    snprintf(path, sizeof(path), "/proc/self/task/%d/comm", tid);
    FILE* f = fopen(path, "r");
    if (!f) { snprintf(out, outSize, "?"); return; }
    if (!fgets(out, outSize, f)) snprintf(out, outSize, "?");
    fclose(f);
    size_t len = strlen(out);
    if (len > 0 && out[len - 1] == '\n') out[len - 1] = '\0';
}

// ============ CPU% 计算 ============
static float CalcCpuPercent(unsigned long long prevU, unsigned long long prevS,
                            unsigned long long curU, unsigned long long curS,
                            double elapsedSec) {
    if (elapsedSec <= 0.001) return 0.0f;
    unsigned long long dU = (curU >= prevU) ? (curU - prevU) : 0;
    unsigned long long dS = (curS >= prevS) ? (curS - prevS) : 0;
    long hz = sysconf(_SC_CLK_TCK);
    if (hz <= 0) hz = 100;
    double cpuSec = (double)(dU + dS) / (double)hz;
    float pct = (float)(cpuSec / elapsedSec * 100.0);
    if (pct < 0) pct = 0;
    if (pct > 100) pct = 100;
    return pct;
}

// ============ 遍历所有线程统计 ============
static void CollectThreadStats(double elapsedSec, ResourceStats* s) {
    DIR* taskDir = opendir("/proc/self/task");
    if (!taskDir) return;

    struct CurThread {
        int tid;
        unsigned long long utime, stime;
        char name[32];
        float cpuPercent;
    };
    CurThread cur[64];
    int curCount = 0;

    struct dirent* ent;
    while ((ent = readdir(taskDir)) != nullptr && curCount < 64) {
        if (ent->d_name[0] == '.') continue;
        int tid = atoi(ent->d_name);
        if (tid <= 0) continue;

        char path[128];
        snprintf(path, sizeof(path), "/proc/self/task/%d/stat", tid);
        CpuSample cs;
        if (!ReadStatFile(path, &cs)) continue;

        cur[curCount].tid = tid;
        cur[curCount].utime = cs.utime;
        cur[curCount].stime = cs.stime;
        ReadThreadName(tid, cur[curCount].name, sizeof(cur[curCount].name));
        cur[curCount].cpuPercent = 0.0f;
        curCount++;
    }
    closedir(taskDir);

    // 与上次对比，算每个线程的 CPU%
    for (int i = 0; i < curCount; i++) {
        for (int j = 0; j < g_prevThreadCount; j++) {
            if (g_prevThreads[j].tid == cur[i].tid) {
                cur[i].cpuPercent = CalcCpuPercent(
                    g_prevThreads[j].utime, g_prevThreads[j].stime,
                    cur[i].utime, cur[i].stime, elapsedSec);
                break;
            }
        }
        
        // ★ 记录历史最高 CPU 线程
        if (cur[i].cpuPercent > g_peakThread.maxCpu) {
            g_peakThread.maxCpu = cur[i].cpuPercent;
            g_peakThread.tid = cur[i].tid;
            strncpy(g_peakThread.name, cur[i].name, sizeof(g_peakThread.name) - 1);
            g_peakThread.valid = true;
        }
    }

    // 更新 prevThreads
    g_prevThreadCount = curCount;
    for (int i = 0; i < curCount; i++) {
        g_prevThreads[i].tid = cur[i].tid;
        g_prevThreads[i].utime = cur[i].utime;
        g_prevThreads[i].stime = cur[i].stime;
    }

    // 排序（简单插入排序，64 个元素无压力）
    for (int i = 1; i < curCount; i++) {
        CurThread key = cur[i];
        int j = i - 1;
        while (j >= 0 && cur[j].cpuPercent < key.cpuPercent) {
            cur[j + 1] = cur[j];
            j--;
        }
        cur[j + 1] = key;
    }

    // 取前 16
    int n = (curCount < THREAD_TOP_MAX) ? curCount : THREAD_TOP_MAX;
    s->topThreadCount = n;
    s->totalThreads = curCount;
    for (int i = 0; i < n; i++) {
        s->topThreads[i].tid = cur[i].tid;
        s->topThreads[i].cpuPercent = cur[i].cpuPercent;
        strncpy(s->topThreads[i].name, cur[i].name, sizeof(s->topThreads[i].name) - 1);
        s->topThreads[i].name[sizeof(s->topThreads[i].name) - 1] = '\0';
    }
}

// ============ GPU 探测 ============
static float ProbeGpuPercent() {
    struct Candidate { const char* path; float scale; bool isRatio; };
    static const Candidate cands[] = {
        { "/sys/class/kgsl/kgsl-3d0/gpu_busy_percentage", 0.1f, false },
        { "/sys/class/kgsl/kgsl-3d0/gpubusy",             1.0f, true  },
        { "/sys/class/misc/mali0/device/utilization",     1.0f, false },
        { "/sys/class/misc/mali0/device/utilisation",     1.0f, false },
        { "/sys/kernel/gpu/gpu_busy",                     1.0f, false },
        { "/sys/kernel/gpu/gpu_load",                     1.0f, false },
    };
    for (const auto& c : cands) {
        FILE* f = fopen(c.path, "r");
        if (!f) continue;
        char buf[128] = {0};
        size_t n = fread(buf, 1, sizeof(buf) - 1, f);
        fclose(f);
        if (n == 0) continue;
        if (c.isRatio) {
            unsigned long long busy = 0, total = 0;
            if (sscanf(buf, "%llu %llu", &busy, &total) == 2 && total > 0) {
                float pct = (float)((double)busy / (double)total * 100.0);
                if (pct >= 0 && pct <= 100) return pct;
            }
            continue;
        }
        double raw = strtod(buf, nullptr);
        if (raw < 0) continue;
        float pct = (float)(raw * c.scale);
        if (pct >= 0 && pct <= 100) return pct;
    }
    return -1.0f;
}

// ============ 时间线追加 ============
static void AppendTimeline(float timeSec, float cpu, float pssMb, float fps) {
    g_timeline[g_timelineHead].timeSec    = timeSec;
    g_timeline[g_timelineHead].cpuPercent = cpu;
    g_timeline[g_timelineHead].pssMb      = pssMb;
    g_timeline[g_timelineHead].fps        = fps;
    g_timelineHead = (g_timelineHead + 1) % TIMELINE_MAX;
    if (g_timelineCount < TIMELINE_MAX) g_timelineCount++;
}

// ============ 采样线程 ============
static void MonitorThread() {
    g_startTime = GetCurrentTime();
    double prevTime = g_startTime;

    // 初始化一次，让 prevThreads 有基线
    {
        ResourceStats dummy;
        CollectThreadStats(0.001, &dummy);
    }

    while (true) {
        // 应用在后台时不采样：既避免访问可能已被系统回收的资源，
        // 也降低后台 CPU/唤醒次数，减少被 ROM 后台清理的概率。
        if (IsAppPaused()) {
            std::this_thread::sleep_for(std::chrono::milliseconds(500));
            prevTime = GetCurrentTime();
            continue;
        }

        // 前 30 秒每 100ms 采样（捕获启动峰值），之后每 500ms
        double elapsedTotal = GetCurrentTime() - g_startTime;
        int sleepMs = (elapsedTotal < 30.0) ? 100 : 500;
        std::this_thread::sleep_for(std::chrono::milliseconds(sleepMs));

        double now = GetCurrentTime();
        double elapsed = now - prevTime;
        if (elapsed <= 0.001) elapsed = 0.001;
        prevTime = now;

        ResourceStats s;

        // 内存
        ParseSmaps("/proc/self/smaps", &s.pssTotal, &s.pssDex, &s.pssNative);
        s.rss = ReadRssKb();

        // 线程级
        CollectThreadStats(elapsed, &s);

        // 进程级 CPU
        static CpuSample s_prevProc{0, 0};
        static bool s_procInit = false;
        CpuSample procSample;
        if (ReadStatFile("/proc/self/stat", &procSample)) {
            if (s_procInit) {
                s.cpuPercent = CalcCpuPercent(
                    s_prevProc.utime, s_prevProc.stime,
                    procSample.utime, procSample.stime, elapsed);
            }
            s_prevProc = procSample;
            s_procInit = true;
        }

        // GPU
        s.gpuPercent = ProbeGpuPercent();
        s.valid = true;

        // FPS（外部变量）
        extern float displayFPS;
        float fps = displayFPS;

        double timeSec = now - g_startTime;

        {
            std::lock_guard<std::mutex> lk(g_statsMutex);
            g_stats = s;

            // 峰值
            if (!g_peaks.valid) {
                g_peaks.pssPeak = s.pssTotal;
                g_peaks.rssPeak = s.rss;
                g_peaks.cpuPeak = s.cpuPercent;
                g_peaks.gpuPeak = (s.gpuPercent >= 0) ? s.gpuPercent : 0.0f;
                g_peaks.valid = true;
            } else {
                if (s.pssTotal > g_peaks.pssPeak) g_peaks.pssPeak = s.pssTotal;
                if (s.rss > g_peaks.rssPeak)      g_peaks.rssPeak = s.rss;
                if (s.cpuPercent > g_peaks.cpuPeak) g_peaks.cpuPeak = s.cpuPercent;
                if (s.gpuPercent > g_peaks.gpuPeak) g_peaks.gpuPeak = s.gpuPercent;
            }

            // 时间线
            AppendTimeline((float)timeSec, s.cpuPercent, (float)s.pssTotal / 1024.0f, fps);
        }
    }
}

// ============ 导出接口 ============
void StartResourceMonitor() {
    std::thread(MonitorThread).detach();
}

void GetResourceStats(ResourceStats* out) {
    if (!out) return;
    std::lock_guard<std::mutex> lk(g_statsMutex);
    *out = g_stats;
}

void GetResourcePeaks(ResourcePeaks* out) {
    if (!out) return;
    std::lock_guard<std::mutex> lk(g_statsMutex);
    *out = g_peaks;
}

void ResetResourcePeaks() {
    std::lock_guard<std::mutex> lk(g_statsMutex);
    g_peaks = ResourcePeaks{};
}

void GetTimeline(TimelinePoint* out, int* outCount) {
    if (!out || !outCount) return;
    std::lock_guard<std::mutex> lk(g_statsMutex);
    int n = g_timelineCount;
    int start = (g_timelineHead - n + TIMELINE_MAX) % TIMELINE_MAX;
    for (int i = 0; i < n; i++) {
        out[i] = g_timeline[(start + i) % TIMELINE_MAX];
    }
    *outCount = n;
}

// ★ 新增接口
void GetPeakThread(PeakThreadInfo* out) {
    if (!out) return;
    std::lock_guard<std::mutex> lk(g_statsMutex);
    *out = g_peakThread;
}

void ResetPeakThread() {
    std::lock_guard<std::mutex> lk(g_statsMutex);
    g_peakThread = PeakThreadInfo{};
}