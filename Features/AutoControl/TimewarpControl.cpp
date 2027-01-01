// =============================================================================
// TimewarpControl.cpp —— 时间加速/慢放/暂停 与“跳转转移窗口”
//
// 作用：直接读写游戏 WorldTime 单例（混淆类名见 ObfuscatedNames.h）的字段与方法，
//       改变时间倍率、物理/非物理模式，以及暂停、慢放。
//
// 在整体流程中的位置：
//   · AutoLaunch.cpp 滑行段调用 Timewarp_SetRailsSpeedEx(speed, false) 自动加速，
//     到点火前调用 Timewarp_Stop() 退出加速；
//   · MenuAutoControl.cpp 的“时间控制”面板调用其余接口；
//   · 本文件不参与姿态/油门，只负责“时间”。
//
// 倍率编码（这是最容易看错的地方）：
//   WorldTime.timewarpIndex 同时编码模式和档位：
//     0..3          = 物理加速，倍率 {1, 2, 3, 5}
//     4 + railsIdx  = 轨道加速（RAILS），倍率见 GetRailsSpeedByIndex：
//                     mult ∈ {1,5,25} 循环，每 3 档乘 100：
//                     1, 5, 25, 100, 500, 2500, 10000, 50000, 250000, …
//   所以 railsIdx=0 → index 4 → 1x，railsIdx=3 → index 7 → 100x。
//
// 两种模式的区别（关键）：
//   · PHYSICS：物理正常模拟，时间流逝有加速度精度，适合低倍率；
//   · RAILS：物理被“轨道化”，物体按圆锥曲线解析推进，物理引擎停更，
//     所以不能在 RAILS 中点火/分离——必须在到达关键点前先退出。
//
// 转移窗口跳转：
//   游戏的 Map.navigation.window 是一个 Option 结构体（字段名混淆，只能按偏移读）：
//      +0x00 bool hasFuture, +0x08 Location* loc, +0x10 bool hasCurrent, +0x11 bool planetWindow
//   跳转时先按 log10(warpTime) 估算初速度，再 hook CheckStopTimewarp_ForUpdate，
//   把游戏原本“到点直接停”的逻辑改成“指数式逼近 + 精确停在窗口时刻”。
//
// 坑：
//   · 所有 il2cpp 调用前必须 EnsureThreadAttached()，否则从非 Unity 线程调用会崩。
//   · StopTimewarp 被 hook 只是为了让转移窗口状态一并清理，不要在这里做重活。
//   · SetState 可能被游戏自身条件拒绝：写入后必须读回 timewarpSpeed 验证。
// =============================================================================
#include "TimewarpControl.h"
#include "Common.h"
#include "Log.h"
#include "Il2CppUtils.h"
#include "ObfuscatedNames.h"
#include <cmath>
#include <atomic>

extern bool IsUnityObjAlive(Il2CppObject* obj);
extern "C" void DobbyHook(void *address, void *replace, void **origin);

extern std::atomic<bool>  g_auto_enabled;
extern std::atomic<bool>  g_auto_staging_enabled;
extern void AutoPilot_ClearTarget();

// ─────────────────────────────────────────────────────────────
// WorldTime 字段
// ─────────────────────────────────────────────────────────────
static Il2CppClass* s_wtCls = nullptr;
static FieldInfo* f_wt_main = nullptr;
static FieldInfo* f_wt_index = nullptr;
static FieldInfo* f_wt_speed = nullptr;
static FieldInfo* f_wt_realtime = nullptr;
static FieldInfo* f_wt_realtime_value = nullptr;
static FieldInfo* f_wt_worldTime = nullptr;
static MethodInfo* m_wt_setState = nullptr;
static MethodInfo* m_wt_canTimewarp = nullptr;
static MethodInfo* m_wt_stopTimewarp = nullptr;
static MethodInfo* m_wt_accelerate = nullptr;
static MethodInfo* m_wt_decelerate = nullptr;
static MethodInfo* m_wt_getMaxSpeed = nullptr;
static MethodInfo* m_wt_checkStop = nullptr;

// ─────────────────────────────────────────────────────────────
// Map 相关
// ─────────────────────────────────────────────────────────────
static FieldInfo* f_map_manager = nullptr;
static FieldInfo* f_map_navigation = nullptr;
static FieldInfo* f_mapMgr_timewarpTo = nullptr;
static FieldInfo* f_mapNav_window = nullptr;
static FieldInfo* f_twTo_warp = nullptr;
static FieldInfo* f_loc_time = nullptr;

// ─────────────────────────────────────────────────────────────
// 状态
// ─────────────────────────────────────────────────────────────
static bool s_inited = false;
static TimewarpMode s_mode = TimewarpMode::OFF;
// s_transferEndTime > 0 表示“正在跳转转移窗口”，同时是 hook 的总开关：
//   为 0 时 hook 完全退回游戏原逻辑，不产生任何副作用。
// s_maxTimewarpSpeed 初始 2.5e7，Init 成功后被游戏自己的 MaxTimewarpSpeed 覆盖。
static double s_transferEndTime = 0.0;
static double s_maxTimewarpSpeed = 25000000.0;
static double s_lastValidWindowTime = 0.0;

// timewarpIndex 0..3 是物理档（1/2/3/5x），4 起是 RAILS，故 railsIdx 要加 4。
static const int kMaxPhysicsIndex = 3;
static const float kMinSlowMo = 0.05f;
static const float kMaxSlowMo = 0.50f;

// hook
typedef void (*StopTimewarpFunc)(void* self, bool showMsg);
typedef void (*CheckStopFunc)(void* self, double timeOld, double timeNew);
static StopTimewarpFunc orig_StopTimewarp = nullptr;
static CheckStopFunc orig_CheckStopTimewarp = nullptr;
static bool s_hooked_stopTimewarp = false;
static bool s_hooked_checkStop = false;

// ─────────────────────────────────────────────────────────────
// 前向声明
// ─────────────────────────────────────────────────────────────
static void* GetMain();

// ────── 线程 attach ──────
// il2cpp 的 runtime_invoke/field_get 要求当前线程已注册到 Unity 的 GC/域。
// 模组自己的线程（渲染/输入）默认未注册，直接调用会崩或静默失败。
// 用 thread_local 缓存，避免每帧重复 attach；返回值 false 表示没有 gameDomain 可用。
static bool EnsureThreadAttached() {
    static thread_local bool s_attached = false;
    if (s_attached) return true;
    if (!gameDomain || !il2cpp_thread_attach) return false;
    il2cpp_thread_attach(gameDomain);
    s_attached = true;
    return true;
}

// 清理“跳转转移窗口”留下的三处状态：
//   · MapManager.timewarpTo.warp 置空：否则游戏地图会继续认为有一次待执行的跳转；
//   · s_transferEndTime = 0：hook_CheckStopTimewarp 看到 0 就退回原逻辑；
//   · s_lastValidWindowTime = 0：重置“窗口连续失效 5 秒”的计时。
static void ClearTransferWarp() {
    void* mapMgr = nullptr;
    if (f_map_manager) il2cpp_field_static_get_value(f_map_manager, &mapMgr);
    if (mapMgr && IsUnityObjAlive((Il2CppObject*)mapMgr) && f_mapMgr_timewarpTo) {
        void* twTo = nullptr;
        il2cpp_field_get_value(mapMgr, f_mapMgr_timewarpTo, &twTo);
        if (twTo && IsUnityObjAlive((Il2CppObject*)twTo) && f_twTo_warp) {
            void* existing = nullptr;
            il2cpp_field_get_value(twTo, f_twTo_warp, &existing);
            if (existing) {
                void* nullWarp = nullptr;
                il2cpp_field_set_value(twTo, f_twTo_warp, &nullWarp);
            }
        }
    }
    s_transferEndTime = 0.0;
    s_lastValidWindowTime = 0.0;
}

// ─────────────────────────────────────────────────────────────
// hook StopTimewarp：先清 warp，再调原方法
// ─────────────────────────────────────────────────────────────
static void hook_StopTimewarp(void* self, bool showMsg) {
    ClearTransferWarp();
    if (orig_StopTimewarp) orig_StopTimewarp(self, showMsg);
}

// ────── hook CheckStopTimewarp_ForUpdate：接管“何时/如何停加速” ──────
// 原逻辑用固定公式算停点，遇到行星在动、窗口时刻变化会越界或停早。
// 这里自己实现：
//   1) window.hasCurrent 为真（已经追上当前窗口）→ 把 worldTime 精确写到窗口时刻
//      （优先用最新窗口 Location.time，因为行星运动会刷新它），然后停加速；
//   2) 没有未来窗口且已连续 5 秒读不到 → 认为任务失效，停；
//   3) 否则每帧把世界时间推进 (locTime − timeNew)/120 + 3：
//      num2 = 剩余差/120 + 3，剩余差越大推进越快，越接近越慢（指数逼近），
//      再用 timeOld + num2 覆盖 worldTime，实现平滑减速而不是硬跳。
static void hook_CheckStopTimewarp(void* self, double timeOld, double timeNew) {
    if (s_transferEndTime <= 0.0) {
        if (orig_CheckStopTimewarp) orig_CheckStopTimewarp(self, timeOld, timeNew);
        return;
    }

    // 读最新的 window
    void* mapNav = nullptr;
    if (f_map_navigation) il2cpp_field_static_get_value(f_map_navigation, &mapNav);
    if (!mapNav || !IsUnityObjAlive((Il2CppObject*)mapNav)) {
        if (orig_CheckStopTimewarp) orig_CheckStopTimewarp(self, timeOld, timeNew);
        return;
    }

    uint8_t buf[32] = {0};
    il2cpp_field_get_value(mapNav, f_mapNav_window, buf);
    bool hasFuture  = *(bool*)(buf + Layout::kWindowHasFuture);
    void* loc       = *(void**)(buf + Layout::kWindowLocation);
    bool hasCurrent = *(bool*)(buf + Layout::kWindowHasCurrent);

    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    double now = GetCurrentTime();

    // 窗口追上 → 精确停在 endTime（用最新 window.time）
    if (hasCurrent) {
        double endTime = s_transferEndTime;
        if (hasFuture && loc && IsUnityObjAlive((Il2CppObject*)loc)) {
            double latestTime = 0.0;
            il2cpp_field_get_value(loc, f_loc_time, &latestTime);
            if (std::isfinite(latestTime) && latestTime > 0.0) {
                endTime = latestTime;
            }
        }
        il2cpp_field_set_value(main, f_wt_worldTime, &endTime);
        ClearTransferWarp();
        if (orig_StopTimewarp) orig_StopTimewarp(self, false);
        return;
    }

    // 窗口失效 → 5 秒没窗口才停，否则等下一帧
    if (!hasFuture || !loc || !IsUnityObjAlive((Il2CppObject*)loc)) {
        if (s_lastValidWindowTime == 0.0 ||
            now - s_lastValidWindowTime > 5.0) {
            ClearTransferWarp();
            if (orig_StopTimewarp) orig_StopTimewarp(self, false);
        }
        return;
    }
    s_lastValidWindowTime = now;

    // 读最新窗口时间，动态减速
    double locTime = 0.0;
    il2cpp_field_get_value(loc, f_loc_time, &locTime);

    // 更新 s_transferEndTime 为最新窗口时间（行星会动）
    if (std::isfinite(locTime) && locTime > 0.0) {
        s_transferEndTime = locTime;
    }

    // IL_0124：每帧增量 = (locTime - timeNew)/120 + 3
    double num2 = (locTime - timeNew) / 120.0;
    if (num2 < 0.0) num2 = 0.0;
    num2 += 3.0;
    if (timeOld + num2 < timeNew) {
        double newWorldTime = timeOld + num2;
        il2cpp_field_set_value(main, f_wt_worldTime, &newWorldTime);
    }
}

// ─────────────────────────────────────────────────────────────
// 辅助
// ─────────────────────────────────────────────────────────────
static void* GetMain() {
    if (!f_wt_main) return nullptr;
    void* main = nullptr;
    il2cpp_field_static_get_value(f_wt_main, &main);
    return main;
}

static bool ReadRealtimePhysics(void* main) {
    if (!main || !f_wt_realtime || !f_wt_realtime_value) return true;
    void* wrapper = nullptr;
    il2cpp_field_get_value(main, f_wt_realtime, &wrapper);
    if (!wrapper) return true;
    bool v = true;
    il2cpp_field_get_value(wrapper, f_wt_realtime_value, &v);
    return v;
}

// 物理档位固定为 {1,2,3,5}x，index 0..3 与之一一对应。
// 返回 -1 表示 index 越界（调用方会当成“不合法档位”拒绝）。
static double GetPhysicsSpeedByIndex(int idx) {
    static const int speeds[] = { 1, 2, 3, 5 };
    if (idx < 0 || idx > 3) return -1.0;
    return (double)speeds[idx];
}

// RAILS 档位 → 倍率：mult 每 3 档循环 {1,5,25}，每满 3 档 pow 加 1、整体乘 100。
// 展开就是 1, 5, 25, 100, 500, 2500, 1e4, 5e4, 2.5e5, 1e6, …
// 这是游戏原生档位表，不能改成“任意连续倍率”，否则 timewarpIndex 与倍率会对不上，
// SetState 之后游戏会按 index 重新解释速度。
static double GetRailsSpeedByIndex(int railsIdx) {
    if (railsIdx < 0) return -1.0;
    static const int mult[] = { 1, 5, 25 };
    double m = (double)mult[railsIdx % 3];
    int pow = railsIdx / 3;
    return m * std::pow(100.0, (double)pow);
}

static int FindPhysicsIndex(double speed) {
    static const int speeds[] = { 1, 2, 3, 5 };
    int bestIdx = 0;
    double bestDist = 1e18;
    for (int i = 0; i < 4; i++) {
        double d = std::fabs(speeds[i] - speed);
        if (d < bestDist) { bestDist = d; bestIdx = i; }
    }
    return bestIdx;
}

// 反查：给定目标倍率，找最接近的合法档位。从低到高扫，遇到 >= 目标就停，
// 因此结果总是“不超过目标太多”的档位，避免自动加速时冲过目标速度。
static int FindRailsIndex(double speed) {
    if (speed < 1.0) speed = 1.0;
    int bestIdx = 0;
    double bestDist = 1e18;
    for (int i = 0; i < 30; i++) {
        double s = GetRailsSpeedByIndex(i);
        double d = std::fabs(s - speed);
        if (d < bestDist) { bestDist = d; bestIdx = i; }
        if (s >= speed) break;
    }
    return bestIdx;
}

// 真正写游戏状态：先写 timewarpIndex，再调用 SetState(speed, physics, showMsg)。
// 之所以两个都写：index 决定“档位 UI/后续加减速的起点”，speed 决定当前实际倍率，
// 游戏内部两者并不总是自动同步。调用后读回 timewarpSpeed 是唯一的成功判据。
static bool ApplyState(double speed, bool physics, int index) {
    if (!EnsureThreadAttached()) return false;
    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return false;

    ClearTransferWarp();
    il2cpp_field_set_value(main, f_wt_index, &index);

    bool showMsg = false;
    void* args[3] = { &speed, &physics, &showMsg };
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m_wt_setState, main, args, &ex);
    if (ex) {
        AddDebugLog("[Timewarp] SetState 异常");
        return false;
    }

    return true;
}

// 主动关闭所有“会与时间加速冲突”的自动功能：
// RAILS 下物理停更，若还留着自动油门/自动分级，恢复物理的瞬间会突然点火或分离，
// 姿态控制也会因为角速度差分跨度太大而输出错误舵量。所以三者一起清。
static void DisableAutoFeatures() {
    if (g_auto_enabled.load()) {
        g_auto_enabled.store(false);
    }
    if (g_auto_staging_enabled.load()) {
        g_auto_staging_enabled.store(false);
    }
    AutoPilot_ClearTarget();
}

// ────── 初始化：缓存 WorldTime / Map 的字段与方法，并挂两个 hook ──────
// 类名与字段名都是混淆过的，统一走 OBF_* 宏（ObfuscatedNames.h）。
// Map.navigation.window 是 Option<T> 结构体，字段名不可靠，所以后续按固定偏移读取。
void Timewarp_Init() {
    if (s_inited) return;
    if (!il2cpp_ready) return;

    EnsureThreadAttached();

    s_wtCls = FindClassByNameAcrossAssemblies(OBF_WorldTime);
    if (!s_wtCls) {
        AddDebugLog("[Timewarp] %s 未找到", OBF_WorldTime);
        return;
    }

    f_wt_main      = FindFieldInHierarchy(s_wtCls, OBF_FIELD_MAIN);
    f_wt_index     = FindFieldInHierarchy(s_wtCls, OBF_FIELD_WT_INDEX);
    f_wt_speed     = FindFieldInHierarchy(s_wtCls, OBF_FIELD_WT_SPEED);
    f_wt_realtime  = FindFieldInHierarchy(s_wtCls, OBF_FIELD_WT_REALTIME);
    f_wt_worldTime = FindFieldInHierarchy(s_wtCls, OBF_FIELD_WT_WORLD_TIME);

    if (f_wt_realtime && il2cpp_class_from_il2cpp_type) {
        const Il2CppType* t = il2cpp_field_get_type(f_wt_realtime);
        if (t) {
            Il2CppClass* rtCls = il2cpp_class_from_il2cpp_type(t);
            if (rtCls) f_wt_realtime_value = il2cpp_class_get_field_from_name(rtCls, OBF_FIELD_VALUE);
        }
    }

    m_wt_setState     = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_SET_STATE, 3);
    m_wt_canTimewarp  = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_CAN_TIMEWARP, 3);
    m_wt_stopTimewarp = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_STOP, 1);
    m_wt_accelerate   = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_ACCELERATE, 0);
    m_wt_decelerate   = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_DECELERATE, 0);
    m_wt_getMaxSpeed  = il2cpp_class_get_method_from_name(s_wtCls, OBF_METHOD_WT_GET_MAX_SPEED, 0);
    m_wt_checkStop    = il2cpp_class_get_method_from_name(s_wtCls, OBF_WorldTime_CheckStopTimewarp_ForUpdate, 2);

    Il2CppClass* mapCls = FindClassByNameAcrossAssemblies(OBF_Map);
    if (mapCls) {
        f_map_manager    = il2cpp_class_get_field_from_name(mapCls, OBF_FIELD_MAP_MANAGER);
        f_map_navigation = il2cpp_class_get_field_from_name(mapCls, OBF_FIELD_MAP_NAVIGATION);
    }
    Il2CppClass* mapMgrCls = FindClassByNameAcrossAssemblies(OBF_MapManager);
    if (mapMgrCls) {
        f_mapMgr_timewarpTo = il2cpp_class_get_field_from_name(mapMgrCls, OBF_FIELD_MAP_TIMEWARP_TO);
    }
    Il2CppClass* mapNavCls = FindClassByNameAcrossAssemblies(OBF_MapNavigation);
    if (mapNavCls) {
        f_mapNav_window = il2cpp_class_get_field_from_name(mapNavCls, OBF_FIELD_MAP_WINDOW);
    }
    Il2CppClass* twToCls = FindClassByNameAcrossAssemblies(OBF_TimewarpTo);
    if (twToCls) {
        f_twTo_warp = il2cpp_class_get_field_from_name(twToCls, OBF_FIELD_TIMEWARP_WARP);
    }
    Il2CppClass* locCls = FindClassByNameAcrossAssemblies(OBF_Type_Location);
    if (locCls) {
        f_loc_time = il2cpp_class_get_field_from_name(locCls, OBF_FIELD_TIME);
    }

    if (m_wt_getMaxSpeed) {
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_wt_getMaxSpeed, nullptr, nullptr, &ex);
        if (!ex && boxed) {
            void* raw = il2cpp_object_unbox(boxed);
            if (raw) {
                double v = *(double*)raw;
                if (std::isfinite(v) && v > 100.0) s_maxTimewarpSpeed = v;
            }
        }
    }

    bool ok = f_wt_main && f_wt_index && f_wt_speed
           && f_wt_realtime && f_wt_realtime_value
           && m_wt_setState && m_wt_canTimewarp && m_wt_stopTimewarp
           && f_wt_worldTime;
    if (!ok) {
        AddDebugLog("[Timewarp] 初始化失败");
        return;
    }

    if (!s_hooked_stopTimewarp && m_wt_stopTimewarp) {
        void* ptr = *(void**)m_wt_stopTimewarp;
        if (ptr && (uintptr_t)ptr >= 0x1000) {
            DobbyHook(ptr, (void*)hook_StopTimewarp, (void**)&orig_StopTimewarp);
            s_hooked_stopTimewarp = true;
        }
    }

    if (!s_hooked_checkStop && m_wt_checkStop) {
        void* ptr = *(void**)m_wt_checkStop;
        if (ptr && (uintptr_t)ptr >= 0x1000) {
            DobbyHook(ptr, (void*)hook_CheckStopTimewarp, (void**)&orig_CheckStopTimewarp);
            s_hooked_checkStop = true;
        }
    }

    s_inited = true;
}

bool Timewarp_IsInitialized() { return s_inited; }

// 询问游戏当前是否允许加速。参数依次为 showMsg（是否弹游戏提示）、
// 一个内部开关（传 false）、以及 out 参数 isInWater（是否在水中）。
// 注意：这是游戏自己的判定，自动入轨道具也要尊重它，否则会出现“加速瞬间被游戏强制拉回”。
bool Timewarp_CanWarp(bool showMsg) {
    if (!s_inited || !m_wt_canTimewarp) return false;
    if (!EnsureThreadAttached()) return false;

    bool a = showMsg;
    bool b = false;
    bool isInWater = false;
    void* args[3] = { &a, &b, &isInWater };
    Il2CppException* ex = nullptr;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_wt_canTimewarp, nullptr, args, &ex);
    if (ex || !boxed) return false;
    void* raw = il2cpp_object_unbox(boxed);
    return raw ? *(bool*)raw : false;
}

// 停止加速/恢复 1x：先清理转移窗口状态，再调游戏的 StopTimewarp(false)。
// showMsg 传 false，避免自动流程每停一次就在屏幕上弹游戏原生提示。
void Timewarp_Stop() {
    if (!s_inited) return;
    if (!EnsureThreadAttached()) return;

    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    ClearTransferWarp();

    bool showMsg = false;
    void* args[1] = { &showMsg };
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m_wt_stopTimewarp, main, args, &ex);
    if (ex) {
        AddDebugLog("[Timewarp] Stop 异常");
        return;
    }
    s_mode = TimewarpMode::OFF;
}

// ★ 强制把物理时间设为 1：直接写 timewarpIndex=0 并 SetState(speed=1, physics=true)，
//   不依赖 s_mode 等缓存，也跳过 CanTimewarp（减速回 1x 永远合法）。
//   ApplyState 内部已做 ClearTransferWarp + 写 index + 调游戏 SetState。
//   用于自动转移“到点必须确实退出加速”：每帧调用，直到读回倍率为 1。
void Timewarp_ForceNormalSpeed() {
    if (!s_inited) return;
    if (!EnsureThreadAttached()) return;
    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    ApplyState(1.0, true, 0);   // index=0, speed=1, physics=true → 物理 1x
    s_mode = TimewarpMode::OFF;
}
// 物理加速：先查 CanTimewarp（大气内/着陆/加速中可能被游戏禁止），
// 再把请求倍率映射到最近的物理档位 {1,2,3,5}。映射不到时返回 false。
bool Timewarp_SetPhysicsSpeed(int speed) {
    if (!s_inited) return false;
    if (!EnsureThreadAttached()) return false;

    int idx = FindPhysicsIndex((double)speed);
    double actual = GetPhysicsSpeedByIndex(idx);
    if (actual <= 0) return false;

    if (!Timewarp_CanWarp(false)) {
        AddDebugLog("[Timewarp] 物理加速被拒：CanTimewarp=false");
        return false;
    }

    if (!ApplyState(actual, true, idx)) return false;
    s_mode = TimewarpMode::PHYSICS;
    return true;
}

// ─────────────────────────────────────────────────────────────
// 时间加速
// ─────────────────────────────────────────────────────────────
// 内部实现：disableAuto=true 时关闭自动算法（用户手动切换）
//          disableAuto=false 时保留自动算法（AutoLaunch 内部调用）
// 档位写入前先做两件事：把倍率钳到 maxTimewarpSpeed（游戏上限），
// 再把倍率映射到 railsIdx，最终 index = 4 + railsIdx（4 是物理档位的数量）。
bool Timewarp_SetRailsSpeedEx(int speed, bool disableAuto) {
    if (!s_inited) return false;
    if (!EnsureThreadAttached()) return false;

    if (speed < 1) speed = 1;
    if ((double)speed > s_maxTimewarpSpeed) {
        speed = (int)s_maxTimewarpSpeed;
    }

    int railsIdx = FindRailsIndex((double)speed);
    double actual = GetRailsSpeedByIndex(railsIdx);
    if (actual <= 0) return false;

    int newIdx = kMaxPhysicsIndex + 1 + railsIdx;
    if (!ApplyState(actual, false, newIdx)) return false;
    s_mode = TimewarpMode::RAILS;

    if (disableAuto) {
        DisableAutoFeatures();
    }

    return true;
}

// 用户手动调用的包装：默认关闭自动算法
bool Timewarp_SetRailsSpeed(int speed) {
    return Timewarp_SetRailsSpeedEx(speed, true);
}

// ─────────────────────────────────────────────────────────────
// 慢放
// ─────────────────────────────────────────────────────────────
// 慢放：倍率限制在 0.05~0.50。走物理档位 0（SetState(0.xx, physics=true)），
// 因为慢放本质是“物理照常跑、只是时间步变慢”，不能用 RAILS 的解析推进。
bool Timewarp_SetSlowMotion(float speed) {
    if (!s_inited) return false;
    if (!EnsureThreadAttached()) return false;

    if (speed < kMinSlowMo) speed = kMinSlowMo;
    if (speed > kMaxSlowMo) speed = kMaxSlowMo;

    if (!ApplyState((double)speed, true, 0)) return false;
    s_mode = TimewarpMode::SLOWMO;
    return true;
}

// ─────────────────────────────────────────────────────────────
// 暂停
// ─────────────────────────────────────────────────────────────
// 暂停：SetState(0, physics=true)。注意暂停不是“停止时间”，
// 恢复时仍用 Timewarp_Stop()，让游戏自己回到 1x，避免写错倍率。
bool Timewarp_Pause() {
    if (!s_inited) return false;
    if (!EnsureThreadAttached()) return false;

    if (!ApplyState(0.0, true, 0)) return false;
    s_mode = TimewarpMode::PAUSED;
    return true;
}

// ────── 转移窗口跳转 ──────
// 初速度取 speed = warpTime / (2 + log10(warpTime))：
//   warpTime 越大，速度按对数增长——等待时间每多一个数量级，倍率只多约 1/3，
//   这样既不会在长等待里用 2.5e5 倍直接冲过窗口，也能让大跨度转移在可接受时间内完成。
// 真正“停在窗口”不靠这个初速度，而靠 hook_CheckStopTimewarp 的动态逼近。
bool Timewarp_JumpToTransferWindow() {
    if (!s_inited) return false;
    if (!EnsureThreadAttached()) return false;

    if (!f_map_manager || !f_map_navigation || !f_mapNav_window || !f_loc_time || !f_wt_worldTime) {
        AddDebugLog("[Timewarp] 转移窗口依赖字段缺失");
        return false;
    }

    void* mapNav = nullptr;
    il2cpp_field_static_get_value(f_map_navigation, &mapNav);
    if (!mapNav || !IsUnityObjAlive((Il2CppObject*)mapNav)) {
        AddDebugLog("[Timewarp] Map.navigation 无效");
        return false;
    }

    uint8_t buf[32] = {0};
    il2cpp_field_get_value(mapNav, f_mapNav_window, buf);

    bool hasFutureWindow     = *(bool*)(buf + Layout::kWindowHasFuture);
    void* futureWindowLoc    = *(void**)(buf + Layout::kWindowLocation);

    if (!hasFutureWindow || !futureWindowLoc || !IsUnityObjAlive((Il2CppObject*)futureWindowLoc)) {
        return false;
    }

    double endTime = 0.0;
    il2cpp_field_get_value(futureWindowLoc, f_loc_time, &endTime);
    if (!std::isfinite(endTime) || endTime <= 0.0) {
        AddDebugLog("[Timewarp] endTime 无效: %f", endTime);
        return false;
    }

    void* wtMain = GetMain();
    if (!wtMain || !IsUnityObjAlive((Il2CppObject*)wtMain)) {
        AddDebugLog("[Timewarp] WorldTime.main 无效");
        return false;
    }

    double worldTime = 0.0;
    il2cpp_field_get_value(wtMain, f_wt_worldTime, &worldTime);

    double warpTime = endTime - worldTime;
    if (warpTime < 1.0) {
        return false;
    }

    // 动态速度（同 TimewarpTo.StartWarp）
    double log10w = std::log10(warpTime);
    double denom = 2.0 + log10w;
    double speed = warpTime / denom;
    if (speed < 2.0) speed = 2.0;
    if (speed > s_maxTimewarpSpeed) {
        speed = s_maxTimewarpSpeed;
    }

    // 直接 SetState
    int railsIdx = FindRailsIndex(speed);
    int newIdx = kMaxPhysicsIndex + 1 + railsIdx;
    il2cpp_field_set_value(wtMain, f_wt_index, &newIdx);

    bool physics = false;
    bool showMsg = false;
    void* args[3] = { &speed, &physics, &showMsg };
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m_wt_setState, wtMain, args, &ex);
    if (ex) {
        AddDebugLog("[Timewarp] SetState 异常");
        return false;
    }

    s_transferEndTime = endTime;
    s_lastValidWindowTime = GetCurrentTime();
    s_mode = TimewarpMode::RAILS;


    DisableAutoFeatures();
    return true;
}

// ────── 每帧兜底保护 ──────
// 正常情况下 hook_CheckStopTimewarp 会把加速停住；如果因为 hook 未生效、
// 游戏内部路径变化等原因漏停，这里在 Tick 里检查 worldTime 是否已越过
// s_transferEndTime，越过就强制写回窗口时刻并停加速。属于“第二道保险”。
void Timewarp_Tick() {
    if (!s_inited) return;
    if (s_transferEndTime <= 0.0) return;
    if (!EnsureThreadAttached()) return;

    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    double worldTime = 0.0;
    il2cpp_field_get_value(main, f_wt_worldTime, &worldTime);

    if (worldTime >= s_transferEndTime) {
        double endTime = s_transferEndTime;
        il2cpp_field_set_value(main, f_wt_worldTime, &endTime);
        ClearTransferWarp();
        if (orig_StopTimewarp) orig_StopTimewarp(main, false);
    }
}

// ─────────────────────────────────────────────────────────────
// 查询
// ─────────────────────────────────────────────────────────────
bool Timewarp_GetWorldTime(double& outTime) {
    outTime = 0.0;
    if (!s_inited || !f_wt_worldTime || !EnsureThreadAttached()) return false;
    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return false;
    il2cpp_field_get_value(main, f_wt_worldTime, &outTime);
    return std::isfinite(outTime) && outTime > 0.0;
}

bool Timewarp_IsTransferWarpActive() {
    return s_transferEndTime > 0.0;
}

TimewarpMode Timewarp_GetMode() { return s_mode; }

double Timewarp_GetCurrentSpeed() {
    if (!s_inited) return 1.0;
    if (!EnsureThreadAttached()) return 1.0;
    void* main = GetMain();
    if (!main) return 1.0;
    double v = 0.0;
    il2cpp_field_get_value(main, f_wt_speed, &v);
    return v;
}

double Timewarp_GetMaxSpeed() { return s_maxTimewarpSpeed; }

bool Timewarp_IsPhysics() {
    if (!s_inited) return true;
    if (!EnsureThreadAttached()) return true;
    void* main = GetMain();
    if (!main) return true;
    return ReadRealtimePhysics(main);
}

// ─────────────────────────────────────────────────────────────
// 旧接口
// ─────────────────────────────────────────────────────────────
bool Timewarp_SetSpeed(double speed, bool physics) {
    if (!s_inited || speed <= 0.0) return false;
    if (physics) return Timewarp_SetPhysicsSpeed((int)speed);
    return Timewarp_SetRailsSpeed((int)speed);
}

// 手动升一档：超过 s_maxTimewarpSpeed 就拒绝，避免一次加速冲过目标窗口。
void Timewarp_Accelerate() {
    if (!s_inited || !m_wt_accelerate) return;
    if (!EnsureThreadAttached()) return;
    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    int curIdx = 0;
    il2cpp_field_get_value(main, f_wt_index, &curIdx);
    int nextIdx = curIdx + 1;
    double nextSpeed = (nextIdx <= kMaxPhysicsIndex) ? GetPhysicsSpeedByIndex(nextIdx)
                                                     : GetRailsSpeedByIndex(nextIdx - kMaxPhysicsIndex - 1);
    if (nextSpeed > s_maxTimewarpSpeed) {
        return;
    }

    ClearTransferWarp();

    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m_wt_accelerate, main, nullptr, &ex);
    if (ex) {
        AddDebugLog("[Timewarp] Accelerate 异常");
        return;
    }

}

void Timewarp_Decelerate() {
    if (!s_inited || !m_wt_decelerate) return;
    if (!EnsureThreadAttached()) return;
    void* main = GetMain();
    if (!main || !IsUnityObjAlive((Il2CppObject*)main)) return;

    ClearTransferWarp();

    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m_wt_decelerate, main, nullptr, &ex);
    if (ex) {
        AddDebugLog("[Timewarp] Decelerate 异常");
        return;
    }

}