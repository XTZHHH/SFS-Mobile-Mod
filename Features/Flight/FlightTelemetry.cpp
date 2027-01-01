#include "FlightTelemetry.h"
#include "Log.h"
#include "PartOps.h"
#include "ObfuscatedNames.h"
#include "FlightHooks.h"
#include "Il2CppUtils.h"
#include "GCGuard.h"
#include <cmath>
#include <cstring>
#include <cstdio>
#include <limits>
#include <string>
#include <csetjmp>
#include <csignal>
#include <atomic>
#include <vector>

// ==============================================================================
// FlightTelemetry.cpp —— 飞行遥测数据采集核心
// ------------------------------------------------------------------------------
// 职责：周期性从游戏(Unity il2cpp)的火箭对象里读出实时飞行状态，写入全局
//       g_flightData，供 UI 面板、自动驾驶、Δv 计算等模块使用。
// 在整体流程中的位置：
//   FlightHooks 钩住 Rocket.Update -> 每帧调用 FlightTelemetry_Tick(rocket)
//   -> 本文件用 il2cpp 反射 API 逐字段读取并做物理换算 -> 写 g_flightData。
// 被谁调用：
//   * FlightHooks::hook_RocketUpdate（主循环）
//   * MenuFlightTelemetry（刷新按钮、判断是否在飞行）
//   * AutoControl / AutoPilot 等读取 g_flightData 做决策
// 采集内容：高度、速度、速度角、经纬度、远地点/近地点、质量、推力、TWR、
//           大气密度、行星半径/质量、分级 Δv（由 DeltaVCalculator 计算）。
// 主要坑：
//   1. il2cpp 对象随时可能被 GC 或换场景销毁，读前必须做指针合法性 + 存活检查，
//      读后再用 sigsetjmp 兜底，防止游戏偶发野指针导致模组整体崩溃。
//   2. 字段名可能被混淆（见 ObfuscatedNames.h），且类型多为包装类
//      (Float_Reference / Composed_Float 等)，需递归解包才能拿到数值。
//   3. 时间加速(warp)状态下速度变化是“跳变”，不能拿来算加速度，需丢弃。
// ==============================================================================

// ────── 外部依赖（计时 / Δv / 对象存活） ──────
// GetCurrentTime：真实墙钟时间(秒)，用于心跳、限频、判定数据新旧。
// DeltaV_Calculate：由 DeltaVCalculator.cpp 实现，本文件每秒(且质量稳定时)调一次刷新分级 Δv。
// IsUnityObjAlive：本文件内实现，判断 il2cpp/Unity 对象是否仍有效。
extern double GetCurrentTime();
extern double DeltaV_Calculate(Il2CppObject* rocket);
extern bool IsUnityObjAlive(Il2CppObject* obj); // ★ 修复：添加前置声明

// ────── 反射缓存：类/字段/方法句柄 ──────
// il2cpp 按名字查字段/方法开销较大，首次解析后缓存指针，后续直接复用。
// 这些指针只在同一进程内有效；换场景不会导致指针失效（类和元数据常驻）。
static Il2CppClass* s_pcClass = nullptr;
static FieldInfo* f_pcMain = nullptr;
static FieldInfo* f_pcPlayer = nullptr;
static FieldInfo* f_rb2d = nullptr;
static FieldInfo* f_name = nullptr;
static FieldInfo* f_location = nullptr;
static MethodInfo* m_getMass = nullptr;
static MethodInfo* m_getRotation = nullptr;
static MethodInfo* m_getTimeScale = nullptr;

static MethodInfo* s_cached_getValue = nullptr;
static Il2CppClass* s_cached_wrapperCls = nullptr;

// ────── 模块运行状态 ──────
// s_initialized：Init 只需执行一次；s_forceTick：UI 强制刷新标志。
static bool s_initialized = false;
static volatile bool s_forceTick = false;

// 上一帧的速度/时间，用于数值微分求加速度：
//   a ≈ Δv / Δt（游戏时间优先，退化为真实时间）
// s_prevValid 表示上一帧样本可用（加速倍率过高或瞬移时会被置 false）。
static double s_prevVelX = 0.0, s_prevVelY = 0.0, s_prevGameTime = 0.0, s_prevRealTime = 0.0;
static bool s_prevValid = false;
// 速度方向与机身朝向的夹角做一阶低通平滑(0.8/0.2)，避免数字抖动。
static float s_smoothProgradeErr = 0.0f;

// ────── 分级 Δv 的相对低频计算 ──────
// Δv 需要遍历所有零件(开销大)，按“距上次 ≥1 秒”触发。
// 若检测到质量突变(±30%)，说明刚分离/加注，跳过若干帧等数据稳定。
static double s_lastDVTime = 0.0;
static float  s_lastDVMass = 0.0f;
static int    s_dvSkipFrames = 0;

// invoke 连续失败计数：连续失败就暂停读取质量/姿态，避免每帧异常拖慢游戏。
static int s_invoke_fail_streak = 0;
static const int kMaxFailStreak = 1;
// 失败后最多暂停这么久就无条件重试一次。以前只加不减、成功也不清零，
// 一次瞬时异常（切场景/时间加速边界很常见）就会永久停掉质量/姿态读取，
// 表现和“数据卡在旧值”一模一样。
static double s_invoke_retry_time = 0.0;
static int s_tick_counter = 0;
// 质量、姿态读取降频（每 2 次有效 tick 读一次）。
static const int kRb2dMassInterval = 2, kRb2dRotInterval = 2;

// ────── 场景切换检测 ──────
// BuildState 单例变化意味着“建造/飞行场景切换”，需要清空所有缓存避免脏数据。
static void* s_lastBuildState = nullptr;
static int s_sceneCooldown = 0;
// gchandle：给 C++ 侧长期持有的 Unity 对象加“强引用”，防止被 GC 回收成为野指针。
static Il2CppGCHandle s_cachedLocationHandle = nullptr;
static Il2CppGCHandle s_lastPlanetHandle = nullptr;

// ────── 行星切换检测 ──────
// 传送/进入另一颗天体 SOI 后，rocket.location.planet 会换成另一颗行星。
// 半径/质量(μ)/重力/大气这些字段都只在 ReadStatics 成功时才写，
// 一旦新行星这一拍没读到，面板就会继续沿用上一颗行星的数字——
// 轨道根数(a/e/远地点/近地点/周期)全都按旧行星的 μ 和 R 算，
// 表现就是“已经到新行星了，轨道数据还是旧行星的”。
// 因此这里记录上一次读到的行星对象：指针一变就把行星派生数据全部作废。
static void* s_lastPlanetSeen = nullptr;
// 连续读不到行星的采样次数；超过阈值才清空，避免单帧瞬断造成面板闪一下 0。
static int s_planetMissCount = 0;
static const int kMaxPlanetMiss = 30;
// 已登记进 GCGuard 的玩家火箭对象（只在指针变化时登记一次，避免每帧加锁）。
static Il2CppObject* s_pinnedRocket = nullptr;
// 连续读不到火箭 location 的采样次数（限制沿用缓存 location 的时长）。
static int s_locMissCount = 0;

// ★ 同 BuildHooks：信号处理器由出错线程执行，jmp_buf/标志必须线程私有，
//   否则其它线程崩溃时 siglongjmp 会跳到本线程栈，导致二次崩溃。
static thread_local sigjmp_buf s_fc_jmp;
static thread_local volatile sig_atomic_t s_in_fc = 0;
static struct sigaction s_fc_old_segv, s_fc_old_bus;

// ────── 推力 / 发动机状态字段缓存 ──────
// 通过 partHolder -> parts[] -> part.modules["EngineModule"] 找到发动机模块，
// 再读 thrust(吨力)、throttle_Out(0..1 油门)、engineOn 等字段。
// 推力相关字段缓存
static FieldInfo* f_rocket_partHolder = nullptr;
static Il2CppClass* s_partHolderCls = nullptr;
static MethodInfo* m_getArray = nullptr;
static FieldInfo* f_p_modules = nullptr;
static FieldInfo* f_e_thrust = nullptr;
static FieldInfo* f_e_throttle_out = nullptr;

// ★ 发动机状态识别所需字段（与 AutoControl 同一套）
// thrust：满推力（单位吨力 tf；1 tf = 9.8 kN，燃料质量单位吨）。
// throttle_Out：当前油门输出 0..1，>0 表示正在喷。
// source：指向 FlowModule，用来判断该发动机是否还有燃料可流。
// engineOn：Bool_Reference 包装，表示引擎开关状态。
static FieldInfo* f_e_source = nullptr;
static FieldInfo* f_e_engineOn = nullptr;   // Bool_Reference：引擎是否处于开启状态
static FieldInfo* f_flow_module_sources = nullptr;
static FieldInfo* f_flow_state = nullptr;

// ★ 当前级工作引擎缓存：靠“正在喷的引擎”识别当前级，熄火后继续沿用
static std::vector<void*> s_currentStageEngines;
static bool s_haveStageEngines = false;

// ────── 读取零件局部 Y 坐标 ──────
// 仅作为“最底层引擎”的兜底判据（用于没点火、还没识别出活动级时）。
// 注意：不能靠它识别“当前级”——助推器、不同直径发动机的 Y 各不相同，
// 所以真实活动级判定用的是 engineOn / throttle，不是 Y。
// ★ 参考 Dv 获取零件局部 Y 坐标的方法
static float GetPartLocalY(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return 0.0f;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return 0.0f;
    MethodInfo* gtm = il2cpp_class_get_method_from_name(pc, "get_transform", 0);
    if (!gtm) return 0.0f;
    void* tr = il2cpp_runtime_invoke(gtm, part, nullptr, nullptr);
    if (!tr || !IsUnityObjAlive((Il2CppObject*)tr)) return 0.0f;
    Il2CppClass* tc = il2cpp_object_get_class(tr);
    if (!tc) return 0.0f;
    FieldInfo* posF = il2cpp_class_get_field_from_name(tc, "m_LocalPosition");
    if (posF) {
        Vector3 pos;
        il2cpp_field_get_value(tr, posF, &pos);
        return pos.y;
    }
    MethodInfo* glp = il2cpp_class_get_method_from_name(tc, "get_localPosition", 0);
    if (glp) {
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(glp, tr, nullptr, nullptr);
        if (boxed) {
            Vector3* v = (Vector3*)il2cpp_object_unbox(boxed);
            if (v) return v->y;
        }
    }
    return 0.0f;
}

// ────── 递归解包“浮点包装类” ──────
// 游戏把很多数值包在 Float_Reference / Composed_Float / Float_Local 等类里，
// 真实值可能藏在 get_Value() 的返回值，或 value/Value/m_Value/localValue 字段，
// 且可能再套一层。这里递归往下钻，兼容 Single(float) 与 Double(double) 两种。
// ★ 万能递归解包浮点数（应对 Composed_Float / Float_Reference / Float_Local）
static float GetFloatValueFromWrapper(void* obj) {
    if (!obj || !IsUnityObjAlive((Il2CppObject*)obj)) return 0.0f;
    Il2CppClass* cls = il2cpp_object_get_class(obj);
    if (!cls) return 0.0f;
    
    MethodInfo* gm = il2cpp_class_get_method_from_name(cls, OBF_METHOD_GET_VALUE, 0);
    if (gm) {
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(gm, obj, nullptr, &ex);
        if (!ex && boxed) {
            void* raw = il2cpp_object_unbox(boxed);
            if (raw) {
                const Il2CppType* rt = il2cpp_method_get_return_type(gm);
                const char* rtn = rt ? il2cpp_type_get_name(rt) : nullptr;
                if (rtn && strstr(rtn, "Single")) return *(float*)raw;
                if (rtn && strstr(rtn, "Double")) return (float)(*(double*)raw);
            }
        }
    }
    
    FieldInfo* vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_VALUE);
    if (!vf) vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_VALUE_CAP);
    if (!vf) vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_M_VALUE);
    if (!vf) vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_LOCAL_VALUE);
    
    if (vf) {
        const Il2CppType* vt = il2cpp_field_get_type(vf);
        const char* vtn = vt ? il2cpp_type_get_name(vt) : nullptr;
        if (vtn) {
            if (strstr(vtn, "Single")) { float v = 0; il2cpp_field_get_value(obj, vf, &v); return v; }
            if (strstr(vtn, "Double")) { double v = 0; il2cpp_field_get_value(obj, vf, &v); return (float)v; }
        }
        void* nextWrapper = nullptr;
        il2cpp_field_get_value(obj, vf, &nextWrapper);
        if (nextWrapper) return GetFloatValueFromWrapper(nextWrapper);
    }
    return 0.0f;
}

// ────── 读取布尔包装类 ──────
// 用于 engineOn。包装类同样有 get_Value() 与 value 字段两种形态，
// 递归深度限制为 2，防止异常对象造成无限递归。
// ★ 读取 Bool_Reference.Value（引擎开启状态等）
static bool ReadBoolValue(void* obj, int depth = 0) {
    if (!obj || depth > 2 || !IsSafePtr(obj)) return false;
    Il2CppClass* cls = il2cpp_object_get_class(obj);
    if (!cls) return false;

    MethodInfo* gm = il2cpp_class_get_method_from_name(cls, OBF_METHOD_GET_VALUE, 0);
    if (gm) {
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(gm, obj, nullptr, &ex);
        if (!ex && boxed) {
            void* raw = il2cpp_object_unbox(boxed);
            if (raw) return *(bool*)raw;
        }
    }

    FieldInfo* vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_VALUE);
    if (!vf) vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_VALUE_CAP);
    if (!vf) vf = il2cpp_class_get_field_from_name(cls, OBF_FIELD_M_VALUE);
    if (vf) {
        const Il2CppType* vt = il2cpp_field_get_type(vf);
        const char* vtn = vt ? il2cpp_type_get_name(vt) : nullptr;
        if (vtn && strstr(vtn, "Boolean")) {
            bool v = false;
            il2cpp_field_get_value(obj, vf, &v);
            return v;
        }
        void* next = nullptr;
        il2cpp_field_get_value(obj, vf, &next);
        if (next) return ReadBoolValue(next, depth + 1);
    }
    return false;
}

// ────── 读取引擎燃料流动状态 ──────
// 访问链：EngineModule.source(FlowModule) -> sources(集合) -> flow.state(int)。
// 返回约定：
//   -1 读不到（字段缺失/对象失效）
//    0 未知
//    1 耗尽（没油，不能产生推力）
//    3 有燃料（正常）
//    4 有燃料但当前不能流动
// 用途：算“当前推力/最大推力”时把 fuelState==1 的引擎剔除，否则会高估推力。
// ★ 读取引擎燃料流动状态（与 AutoControl 相同的取值）：
//   -1 读不到 / 0 未知 / 1 耗尽(没油) / 3 有燃料 / 4 有燃料但不能流动
static int ReadEngineFuelState(void* engine) {
    if (!engine || !f_e_source || !f_flow_module_sources || !f_flow_state) return -1;
    if (!IsSafePtr(engine)) return -1;

    void* flowModule = nullptr;
    il2cpp_field_get_value(engine, f_e_source, &flowModule);
    if (!flowModule || !IsSafePtr(flowModule)) return -1;

    void* flows = nullptr;
    il2cpp_field_get_value(flowModule, f_flow_module_sources, &flows);
    if (!flows || !IsSafePtr(flows)) return -1;

    for (void* flow : ReadCollection(flows)) {
        if (!flow || !IsSafePtr(flow)) continue;
        void* stateObj = nullptr;
        il2cpp_field_get_value(flow, f_flow_state, &stateObj);
        if (!stateObj || !IsSafePtr(stateObj)) continue;

        Il2CppClass* slCls = il2cpp_object_get_class(stateObj);
        if (!slCls) continue;
        FieldInfo* fv = il2cpp_class_get_field_from_name(slCls, OBF_FIELD_VALUE);
        Il2CppClass* k = il2cpp_class_get_parent(slCls);
        while (!fv && k) {
            fv = il2cpp_class_get_field_from_name(k, OBF_FIELD_VALUE);
            k = il2cpp_class_get_parent(k);
        }
        if (fv) {
            int st = 0;
            il2cpp_field_get_value(stateObj, fv, &st);
            return st;
        }
    }
    return -1;
}

// ────── 崩溃兜底：信号 + siglongjmp ──────
// il2cpp 反射读到失效指针时可能触发 SIGSEGV/SIGBUS。这里捕获信号后跳回
// FlightTelemetry_Tick 的 sigsetjmp 点，直接放弃本次采样，保住游戏进程。
// 只在“本模块标记 s_in_fc 期间”生效；否则恢复默认处理并原样抛出。
static void FcSigHandler(int sig) {
    if (s_in_fc) {
        s_in_fc = 0;
        siglongjmp(s_fc_jmp, 1);
    }
    signal(sig, SIG_DFL);
    raise(sig);
}

// ────── Unity 对象存活检测 ──────
// Unity 的 MonoBehaviour/ScriptableObject 都继承带 m_CachedPtr 字段的原生基类；
// 该指针为 0 表示 C# 包装还在但底层原生对象已被销毁（即“假对象”）。
// 先在类层级里找到 m_CachedPtr，非 0 才算活。找不到该字段时保守返回 true。
bool IsUnityObjAlive(Il2CppObject* obj) {
    if (!obj) return false;
    if (!IsSafePtr(obj)) return false;
    Il2CppClass* k = il2cpp_object_get_class(obj);
    while (k) {
        FieldInfo* f = il2cpp_class_get_field_from_name(k, "m_CachedPtr");
        if (f) {
            void* ptr = nullptr;
            il2cpp_field_get_value(obj, f, &ptr);
            return (uintptr_t)ptr != 0;
        }
        k = il2cpp_class_get_parent(k);
    }
    return true;
}

// ────── 解包 “值包装对象” ──────
// location 等字段常是引用包装(Value_Reference 之类)，需要调用其 get_Value()
// 拿到真正的对象。按类缓存 get_Value 方法，避免每帧按名查找。
Il2CppObject* GetValueObj(Il2CppObject* wrapperObj) {
    if (!wrapperObj || !IsUnityObjAlive(wrapperObj)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(wrapperObj);
    if (cls != s_cached_wrapperCls) {
        s_cached_wrapperCls = cls;
        s_cached_getValue = il2cpp_class_get_method_from_name(cls, OBF_METHOD_GET_VALUE, 0);
    }
    if (s_cached_getValue) {
        Il2CppException* ex = nullptr;
        Il2CppObject* val = (Il2CppObject*)il2cpp_runtime_invoke(s_cached_getValue, wrapperObj, nullptr, &ex);
        if (ex || !val || !IsUnityObjAlive(val)) return nullptr;
        return val;
    }
    return nullptr;
}

// 从 il2cpp 的装箱对象(boxed)里取出 float：boxed 的 data 区就是内联值。
static float ReadBoxedFloat(Il2CppObject* boxed) {
    if (!boxed || !IsSafePtr(boxed)) return 0.0f;
    void* raw = il2cpp_object_unbox(boxed);
    return raw ? *(float*)raw : 0.0f;
}

// 把 il2cpp 的 System.String 转成 UTF-8 并安全拷贝到定长 char 缓冲，做截断保护。
static void CopyIl2CppString(Il2CppString* str, char* out, size_t outSize) {
    if (!str || outSize == 0) return;
    std::string s = Il2CppStringToUtf8(str);
    snprintf(out, outSize, "%s", s.c_str());
}

// ────── 行星环境读取器 ──────
// 目标：从当前星球对象里抽出半径、表面重力、质量、大气参数，并据此算大气密度。
// 访问链：Planet.data -> PlanetData.basics(半径/重力) / atmosPhysics(大气)；
//         Planet.mass 单独在 Planet 上。
// 单位：半径/高度为米，重力 m/s²，质量(游戏内重力参数 mu) 为 m³/s²，
//       密度系数 rhoCoef 为 kg/m³ 量级。
// 坑：data/basics/atmosPhysics 任一可能为空（无大气星球），读前都要判活。
struct PlanetEnvReader {
    Il2CppClass* pCls = nullptr;
    FieldInfo* fData = nullptr, *fCodeName = nullptr, *fMass = nullptr;
    Il2CppClass* pdCls = nullptr;
    FieldInfo* fBasics = nullptr, *fHasAtmosPhys = nullptr, *fAtmosPhysics = nullptr;
    Il2CppClass* bCls = nullptr;
    FieldInfo* fRadius = nullptr, *fGravity = nullptr;
    Il2CppClass* apCls = nullptr;
    FieldInfo* fAtmosHeight = nullptr, *fAtmosDensity = nullptr, *fAtmosCurve = nullptr;
    double H = 0.0, rhoCoef = 0.0, curve = 0.0;
    bool hasAtmos = false, ready = false;

    void Reset() { *this = PlanetEnvReader(); }

    // 绑定：只在该星球类首次出现时解析字段(类变了才重新解析)，避免每帧反射。
    void Bind(Il2CppObject* planet) {
        if (!planet || !IsUnityObjAlive(planet)) return;
        Il2CppClass* pc = il2cpp_object_get_class(planet);
        if (!pc || pc == pCls) return;
        pCls = pc;

        fData     = il2cpp_class_get_field_from_name(pc, OBF_FIELD_DATA);
        fCodeName = il2cpp_class_get_field_from_name(pc, OBF_FIELD_CODE_NAME);
        fMass     = il2cpp_class_get_field_from_name(pc, OBF_FIELD_MASS);

        Il2CppObject* data = nullptr;
        if (fData) il2cpp_field_get_value(planet, fData, &data);
        if (data && IsUnityObjAlive(data)) {
            pdCls = il2cpp_object_get_class(data);
            fBasics       = il2cpp_class_get_field_from_name(pdCls, OBF_FIELD_BASICS);
            fHasAtmosPhys = il2cpp_class_get_field_from_name(pdCls, OBF_FIELD_HAS_ATMOS);
            fAtmosPhysics = il2cpp_class_get_field_from_name(pdCls, OBF_FIELD_ATMOS_PHYSICS);

            Il2CppObject* basics = nullptr;
            if (fBasics) il2cpp_field_get_value(data, fBasics, &basics);
            if (basics && IsUnityObjAlive(basics)) {
                bCls = il2cpp_object_get_class(basics);
                fRadius  = il2cpp_class_get_field_from_name(bCls, OBF_FIELD_RADIUS);
                fGravity = il2cpp_class_get_field_from_name(bCls, OBF_FIELD_GRAVITY);
            }

            Il2CppObject* ap = nullptr;
            if (fAtmosPhysics) il2cpp_field_get_value(data, fAtmosPhysics, &ap);
            if (ap && IsUnityObjAlive(ap)) {
                apCls = il2cpp_object_get_class(ap);
                fAtmosHeight  = il2cpp_class_get_field_from_name(apCls, OBF_FIELD_ATMOS_HEIGHT);
                fAtmosDensity = il2cpp_class_get_field_from_name(apCls, OBF_FIELD_ATMOS_DENSITY);
                fAtmosCurve   = il2cpp_class_get_field_from_name(apCls, OBF_FIELD_ATMOS_CURVE);
            }
        }
        ready = (fData && fBasics && fRadius && fGravity);
    }

    // 读取静态环境：写入 planetName/planetRadius/gravity/planetMass，
    // 并更新大气参数 H/curve/rhoCoef 与海平面密度。任何字段缺失都只跳过该项。
    bool ReadStatics(Il2CppObject* planet) {
        if (!planet || !ready || !IsUnityObjAlive(planet)) return false;

        if (fCodeName) {
            Il2CppString* nameStr = nullptr;
            il2cpp_field_get_value(planet, fCodeName, &nameStr);
            if (nameStr) CopyIl2CppString(nameStr, g_flightData.planetName, sizeof(g_flightData.planetName));
        }

        Il2CppObject* data = nullptr;
        il2cpp_field_get_value(planet, fData, &data);
        Il2CppObject* basics = nullptr;
        if (data && fBasics) il2cpp_field_get_value(data, fBasics, &basics);

        if (basics && IsUnityObjAlive(basics)) {
            double radius = -1.0, gravity = -1.0;
            il2cpp_field_get_value(basics, fRadius,  &radius);
            il2cpp_field_get_value(basics, fGravity, &gravity);
            if (std::isfinite(radius) && radius > 0.0) g_flightData.planetRadius = radius;
            if (std::isfinite(gravity)) g_flightData.gravity = (float)gravity;
        }
        if (fMass) {
            double m = 0.0;
            il2cpp_field_get_value(planet, fMass, &m);
            if (std::isfinite(m) && m > 0.0) g_flightData.planetMass = m;
        }

        hasAtmos = false;
        if (data && fHasAtmosPhys) il2cpp_field_get_value(data, fHasAtmosPhys, &hasAtmos);
        H = 0.0; rhoCoef = 0.0; curve = 0.0;
        if (hasAtmos && fAtmosPhysics && data) {
            Il2CppObject* ap = nullptr;
            il2cpp_field_get_value(data, fAtmosPhysics, &ap);
            if (ap && IsUnityObjAlive(ap)) {
                il2cpp_field_get_value(ap, fAtmosHeight,  &H);
                il2cpp_field_get_value(ap, fAtmosDensity, &rhoCoef);
                il2cpp_field_get_value(ap, fAtmosCurve,   &curve);
            }
        }
        g_flightData.seaLevelDensity = DensityAt(0.0);
        return true;
    }

    // 大气密度模型（指数大气）：
    //   ρ(h) = ( e^(-curve·h/H) - e^(-curve) ) · rhoCoef
    // 其中 H=大气顶高度(m)，curve=衰减曲线系数，h=当前高度。
    // 该式保证 h=0 时 ρ 最大、h→H 时 ρ→0，符合游戏内大气随高度衰减的表现。
    // h 超出大气顶或非大气星球直接返回 0。
    double DensityAt(double h) const {
        if (!hasAtmos || H <= 0.0 || h > H) return 0.0;
        return (std::exp(h / H * (-curve)) - std::exp(-curve)) * rhoCoef;
    }
};
static PlanetEnvReader s_planetEnv;
static std::atomic<double> s_lastRocketAliveTime{0.0};

// ────── GC 强引用管理 ──────
// 用 gchandle 把 location / planet 对象钉住，避免它们在两次采样之间被 GC 回收。
// 每次替换前先释放旧句柄，防止句柄泄漏。
static void SetCachedLocation(Il2CppObject* loc) {
    if (s_cachedLocationHandle) {
        il2cpp_gchandle_free(s_cachedLocationHandle);
        s_cachedLocationHandle = nullptr;
    }
    if (loc) s_cachedLocationHandle = il2cpp_gchandle_new(loc, true);
}

static void SetLastPlanet(Il2CppObject* planet) {
    if (s_lastPlanetHandle) {
        il2cpp_gchandle_free(s_lastPlanetHandle);
        s_lastPlanetHandle = nullptr;
    }
    if (planet) s_lastPlanetHandle = il2cpp_gchandle_new(planet, true);
}

// ────── 行星派生数据清空 ──────
// 只清“跟当前行星绑定”的字段。行星切换(传送/入轨)或连续读不到行星时调用，
// 保证面板不会拿上一颗行星的半径/μ 继续算轨道。
static void ClearPlanetData() {
    g_flightData.planetName[0]  = '\0';
    g_flightData.planetRadius   = 0.0;
    g_flightData.planetMass     = 0.0;
    g_flightData.gravity        = 0.0f;
    g_flightData.localGravity   = 0.0f;
    g_flightData.seaLevelDensity = 0.0;
    g_flightData.currentDensity  = 0.0;
    g_flightData.altitude       = 0.0f;
    g_flightData.longitude      = 0.0f;
    // 轨道根数依赖 μ/R，行星换了就必须作废，等新行星数据到位后重新求解。
    g_flightData.hasOrbit         = false;
    g_flightData.apoapsisHeight   = 0.0;
    g_flightData.periapsisHeight  = 0.0;
    g_flightData.orbitalPeriod    = 0.0;
    g_flightData.eccentricity     = 0.0;
    g_flightData.timeToApoapsis   = -1.0f;
    g_flightData.timeToPeriapsis  = -1.0f;
}

// ────── 全量重置 ──────
// 切场景/换火箭时清空运动学历史与 g_flightData，避免用旧样本算出错误的加速度。
// 分级数组的质量比归位为 1.0（与 Δv 计算中“跳过级写 1.0”的约定一致）。
static void ResetAllFlightData() {
    s_prevVelX = s_prevVelY = s_prevGameTime = s_prevRealTime = 0.0;
    s_prevValid = false;
    s_smoothProgradeErr = 0.0f;
    s_invoke_fail_streak = 0;
    s_invoke_retry_time = 0.0;
    s_lastDVTime = 0.0;
    s_lastDVMass = 0.0f;
    s_dvSkipFrames = 0;
    s_currentStageEngines.clear();
    s_haveStageEngines = false;
    SetCachedLocation(nullptr);
    SetLastPlanet(nullptr);
    s_planetEnv.Reset();
    s_lastRocketAliveTime.store(0.0);
    s_lastPlanetSeen = nullptr;
    s_planetMissCount = 0;
    s_locMissCount = 0;

    // ★ 整表清零。以前是逐字段清零，漏掉了 planetName / planetRadius / planetMass /
    //   gravity / altitude / speed / 垂直水平速度 / 经度 / 轨道根数等，
    //   传送(切场景)后这些字段会保留上一颗行星的数值，面板看起来就是“旧行星的数据”。
    memset(&g_flightData, 0, sizeof(g_flightData));
    for (int i = 0; i < 8; i++) {
        g_flightData.dvStageMassRatio[i] = 1.0f;
    }
}

// 清空缓存的场景标识与玩家火箭引用，并重置数据。
void FlightTelemetry_ResetCache() {
    s_lastBuildState = nullptr;
    s_sceneCooldown = 0;
    SetPlayerRocketSafe(nullptr);
    ResetAllFlightData();
}

// 记录火箭存活时间戳（原子写，可能被 Hook 线程外的代码读）。
void FlightTelemetry_NotifyRocketAlive() {
    s_lastRocketAliveTime.store(GetCurrentTime());
}

// UI 侧用：最近 timeoutSec 秒内是否收到过存活通知。
bool FlightTelemetry_IsRocketRecentlyAlive(double timeoutSec) {
    double t = s_lastRocketAliveTime.load();
    if (t <= 0.0) return false;
    return (GetCurrentTime() - t) <= timeoutSec;
}

// 置强制刷新标志，下一次 Tick 跳过“每 6 帧一次”的降频。
void FlightTelemetry_ForceUpdate() {
    s_forceTick = true;
    s_sceneCooldown = 0;
}

// ────── 初始化：解析并缓存所有 il2cpp 类/字段/方法 ──────
// 只做一次。字段名可能被混淆，统一走 ObfuscatedNames.h 的符号；
// 若某个字段找不到，对应功能会降级（如读不到 thrust 则推力显示 0），
// 但模块不会崩溃。最后顺手安装飞行 Hook（TryInstallFlightHooks）。
void FlightTelemetry_Init() {
    if (s_initialized) return;

    if (strlen(OBF_Rocket) > 0) {
        Il2CppClass* rocketCls = FindClassByNameAcrossAssemblies(OBF_Rocket);
        if (rocketCls) {
            f_rb2d        = FindFieldInHierarchy(rocketCls, OBF_FIELD_RB2D);
            f_name        = FindFieldInHierarchy(rocketCls, OBF_FIELD_ROCKET_NAME);
            f_location    = FindFieldInHierarchy(rocketCls, OBF_FIELD_LOCATION);
            f_rocket_partHolder = FindFieldInHierarchy(rocketCls, OBF_FIELD_PART_HOLDER);
        }
    }
    
    s_partHolderCls = FindClassByNameAcrossAssemblies(OBF_PartHolder);
    if (s_partHolderCls) m_getArray = il2cpp_class_get_method_from_name(s_partHolderCls, OBF_METHOD_GET_ARRAY, 0);
    
    Il2CppClass* partCls = FindClassByNameAcrossAssemblies(OBF_Part);
    if (partCls) f_p_modules = FindFieldInHierarchy(partCls, OBF_Part_modules);
    
    Il2CppClass* engineCls = FindClassByNameAcrossAssemblies(OBF_EngineModule);
    if (engineCls) {
        f_e_thrust = FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_THRUST);
        f_e_throttle_out = FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_THROTTLE_OUT);
        f_e_source = FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_SOURCE);
        f_e_engineOn = FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_ON);
    }

    // ★ 解析 FlowModule.sources 及每个 flow 的 state，用于判断发动机是否还有燃料
    Il2CppClass* flowModuleCls = FindClassByNameAcrossAssemblies(OBF_FlowModule);
    if (flowModuleCls) {
        f_flow_module_sources = FindFieldInHierarchy(flowModuleCls, OBF_FIELD_FLOW_SOURCES);
        if (f_flow_module_sources && il2cpp_class_from_il2cpp_type && il2cpp_class_get_element_class) {
            const Il2CppType* ft = il2cpp_field_get_type(f_flow_module_sources);
            Il2CppClass* arrayCls = ft ? il2cpp_class_from_il2cpp_type(ft) : nullptr;
            Il2CppClass* flowCls = arrayCls ? il2cpp_class_get_element_class(arrayCls) : nullptr;
            if (flowCls) f_flow_state = FindFieldInHierarchy(flowCls, OBF_FIELD_FLOW_STATE);
        }
    }

    Il2CppClass* rbCls = FindClassByNameAcrossAssemblies(OBF_Type_Rigidbody2D);
    if (rbCls) {
        m_getMass     = il2cpp_class_get_method_from_name(rbCls, OBF_METHOD_GET_MASS, 0);
        m_getRotation = il2cpp_class_get_method_from_name(rbCls, OBF_METHOD_GET_ROTATION, 0);
    }

    if (gameDomain) {
        size_t asmCount = 0;
        const Il2CppAssembly** asms = il2cpp_domain_get_assemblies(gameDomain, &asmCount);
        if (asms) {
            for (size_t i = 0; i < asmCount; i++) {
                Il2CppImage* img = il2cpp_assembly_get_image(asms[i]);
                if (!img) continue;
                const char* imgName = il2cpp_image_get_name ? il2cpp_image_get_name(img) : nullptr;
                if (!imgName || !strstr(imgName, "UnityEngine")) continue;
                Il2CppClass* timeCls = il2cpp_class_from_name(img, "UnityEngine", OBF_Type_Time);
                if (timeCls) {
                    m_getTimeScale = il2cpp_class_get_method_from_name(timeCls, OBF_METHOD_GET_TIME_SCALE, 0);
                    if (m_getTimeScale) break;
                }
            }
        }
    }

    if (strlen(OBF_PlayerController) > 0) {
        s_pcClass = FindClassByNameAcrossAssemblies(OBF_PlayerController);
        if (s_pcClass) {
            f_pcMain   = il2cpp_class_get_field_from_name(s_pcClass, OBF_FIELD_MAIN);
            f_pcPlayer = il2cpp_class_get_field_from_name(s_pcClass, OBF_FIELD_PLAYER);
        }
    }

    s_initialized = true;

    TryInstallFlightHooks();
}

// ────── 采集主逻辑 ──────
// 一次 Tick 完成：降频 -> 判断场景 -> 读质量/姿态 -> 读位置速度 -> 算高度/
// 重力/大气 -> 统计推力与 TWR -> 分解速度 -> 求轨道根数 -> 触发 Δv 计算。
// 所有读取都按“取不到就跳过本次”处理，保证任何字段缺失都不影响其它数据。
static void FlightTelemetry_Tick_Internal(void* externalRocket) {
    // 降频：默认每 6 帧采一次，降低反射调用带来的开销；ForceUpdate 时立即执行。
    if (s_forceTick) {
        s_forceTick = false;
    } else {
        static int s_frame_counter = 0;
        if (++s_frame_counter % 6 != 0) return;
    }

    s_tick_counter++;

    // ── 时间加速检测 ──
    // Time.timeScale 由游戏 warp 控制。极低倍率(≈暂停)时速度不变化，算不出
    // 有效加速度，所以只把加速度/G力/推力加速度清零并作废上一帧样本；
    // 但不能整帧 return —— 暂停时位置/速度/轨道根数仍然有效，
    // 以前在这里直接返回会让面板停在暂停前的一帧，看起来像“不显示数据”。
    // 真正的空指针风险由下面的“场景切换 + 火箭存活”判断处理。
    float currentTimeScale = 1.0f;
    bool timePaused = false;
    if (m_getTimeScale) {
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getTimeScale, nullptr, nullptr, &ex);
        if (!ex && boxed) {
            float ts = ReadBoxedFloat(boxed);
            if (std::isfinite(ts)) {
                currentTimeScale = ts;
                if (ts < 0.01f) {
                    timePaused = true;
                    g_flightData.acceleration = 0.0f;
                    g_flightData.gForce = 0.0f;
                    g_flightData.thrustAccel = 0.0f;
                    g_flightData.twr = 0.0f;
                    g_flightData.twrValid = false;
                    s_prevValid = false;
                }
            }
        }
    }

    // ── 场景切换检测 ──
    // BuildState 是存档/建造场景的全局单例；它一变就说明不是同一架火箭了。
    // 切换后等一帧冷却(cooldown)再采样，让游戏先把对象建好。
    void* curBuildState = nullptr;
    if (cachedInstanceField) il2cpp_field_static_get_value(cachedInstanceField, &curBuildState);

    if (curBuildState != s_lastBuildState) {
        s_lastBuildState = curBuildState;
        s_sceneCooldown = 1;
        SetPlayerRocketSafe(nullptr);
        ResetAllFlightData();
    }
    if (s_sceneCooldown > 0) { s_sceneCooldown--; return; }
    // ★ 不再用“BuildState 单例还活着”当成“在建造场景”而整帧跳过采样。
    //   BuildState.main 在飞行中也可能被游戏重新挂上（例如打开过游戏内菜单/查看
    //   火箭信息后），一旦如此，旧的 return 会让遥测永久停在最后一帧，
    //   面板表现为“数据是旧的、怎么刷新都不动”，直到再开关一次游戏菜单才恢复。
    //   建造场景里根本没有玩家 Rocket.Update，这里不需要这道闸门；
    //   场景切换已经由上面的 BuildState 变化 + cooldown 处理。

    Il2CppObject* rocket = (Il2CppObject*)externalRocket;
    if (!rocket || !IsUnityObjAlive(rocket)) return;
    SetPlayerRocketSafe(rocket);
    // 后台的暂停保活线程(FlightTelemetry_SafeUpdate)会读这个裸指针判断火箭是否还活着，
    // 这里把火箭包装对象登记进 GCGuard，避免它被回收后指针悬空。
    if (rocket != s_pinnedRocket) {
        s_pinnedRocket = rocket;
        GcGuardProtect(rocket);
    }

    // ── 质量与姿态 ──
    // 质量取自 Rigidbody2D.get_mass（单位：吨），姿态取 get_rotation。
    // 姿态取负并归一化到 (-180,180]，因为游戏内部旋转方向与面板/物理学约定相反。
    if (f_rb2d) {
        bool readMass = (s_tick_counter % kRb2dMassInterval == 0);
        bool readRot = (s_tick_counter % kRb2dRotInterval == 0);   // kRb2dRotInterval = 2
        if (readMass || readRot) {
            Il2CppObject* rb2d = nullptr;
            il2cpp_field_get_value(rocket, f_rb2d, &rb2d);
            if (rb2d && IsUnityObjAlive(rb2d)) {
                // 失败退避：连续失败后最多暂停 2 秒就无条件重试，成功则立即清零。
                if (s_invoke_fail_streak >= kMaxFailStreak) {
                    double nowRetry = GetCurrentTime();
                    if (s_invoke_retry_time <= 0.0) s_invoke_retry_time = nowRetry;
                    if (nowRetry - s_invoke_retry_time >= 2.0) {
                        s_invoke_fail_streak = 0;
                        s_invoke_retry_time = 0.0;
                    }
                }
                if (s_invoke_fail_streak < kMaxFailStreak) {
                    Il2CppException* ex = nullptr;
                    if (readMass && m_getMass) {
                        ex = nullptr;
                        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getMass, rb2d, nullptr, &ex);
                        if (!ex && boxed) {
                            float v = ReadBoxedFloat(boxed);
                            if (std::isfinite(v)) {
                                g_flightData.mass = v;
                                s_invoke_fail_streak = 0;
                                s_invoke_retry_time = 0.0;
                            }
                        } else s_invoke_fail_streak++;
                    }
                    if (readRot && m_getRotation && s_invoke_fail_streak < kMaxFailStreak) {
                        ex = nullptr;
                        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getRotation, rb2d, nullptr, &ex);
                        if (!ex && boxed) {
                            float v = -ReadBoxedFloat(boxed);
                            if (std::isfinite(v)) {
                                v = std::fmod(v, 360.0f);
                                while (v > 180.0f) v -= 360.0f;
                                while (v < -180.0f) v += 360.0f;
                                g_flightData.rotation = v;
                                s_invoke_fail_streak = 0;
                                s_invoke_retry_time = 0.0;
                            }
                        } else s_invoke_fail_streak++;
                    }
                }
            }
        }
    }

    // 火箭名称（仅 UI 展示用，可能为空）。
    if (f_name) {
        Il2CppString* nameStr = nullptr;
        il2cpp_field_get_value(rocket, f_name, &nameStr);
        if (nameStr) CopyIl2CppString(nameStr, g_flightData.rocketName, sizeof(g_flightData.rocketName));
    }

    // ── 定位对象 ──
    // rocket.location 通常是包装对象，先尝试 get_Value() 解包成真正的 Location；
    // 解不出就直接用包装本身。再把它钉进 gchandle 供后续采样复用。
    Il2CppObject* realLoc = nullptr;
    if (f_location) {
        Il2CppObject* locWrapper = nullptr;
        il2cpp_field_get_value(rocket, f_location, &locWrapper);
        if (locWrapper && IsUnityObjAlive(locWrapper)) {
            realLoc = GetValueObj(locWrapper);
            if (!realLoc) realLoc = locWrapper;
            if (realLoc && IsUnityObjAlive(realLoc)) {
                SetCachedLocation(realLoc);
            }
        }
    }

    if (!realLoc && s_cachedLocationHandle) {
        // 兜底：这一拍读不到火箭的 location 时沿用上一拍缓存。
        // 但只容忍少数几拍——传送/切到另一颗行星后旧 location 对象可能仍然“活着”，
        // 无限沿用会让面板一直按旧行星的位置和μ算轨道，看起来就是数据没跟着走。
        if (++s_locMissCount <= 5) {
            realLoc = (Il2CppObject*)il2cpp_gchandle_get_target(s_cachedLocationHandle);
        }
    } else {
        s_locMissCount = 0;
    }

    // ── 位置 / 速度 / 游戏时间 / 所属行星 ──
    // Location 内含 velocity、position（均为 2D 的 double x,y）、time、planet。
    // position 是以星球中心为原点的平面坐标(米)，因此可反算高度与经度。
    // 速度大小 = √(vx²+vy²)，单位 m/s。
    double velX = 0.0, velY = 0.0, posX = 0.0, posY = 0.0, gameTime = 0.0;
    bool hasVel = false, hasPos = false, hasTime = false;

    if (realLoc && IsUnityObjAlive(realLoc)) {
        Il2CppClass* lCls = il2cpp_object_get_class(realLoc);
        if (lCls) {
            struct D2 { double x; double y; };
            FieldInfo* fVel = il2cpp_class_get_field_from_name(lCls, OBF_FIELD_VELOCITY);
            if (fVel) {
                D2 vel;
                il2cpp_field_get_value(realLoc, fVel, &vel);
                if (std::isfinite(vel.x) && std::isfinite(vel.y)) {
                    velX = vel.x; velY = vel.y; hasVel = true;
                    g_flightData.speed = (float)std::sqrt(velX * velX + velY * velY);
                }
            }
            FieldInfo* fPos = il2cpp_class_get_field_from_name(lCls, OBF_FIELD_POSITION);
            if (fPos) {
                D2 pos;
                il2cpp_field_get_value(realLoc, fPos, &pos);
                if (std::isfinite(pos.x) && std::isfinite(pos.y)) { posX = pos.x; posY = pos.y; hasPos = true; }
            }
            FieldInfo* fTime = il2cpp_class_get_field_from_name(lCls, OBF_FIELD_TIME);
            if (fTime) {
                double t = 0.0;
                il2cpp_field_get_value(realLoc, fTime, &t);
                if (std::isfinite(t) && t > 0.0) { gameTime = t; hasTime = true; }
            }
            FieldInfo* fPlanet = il2cpp_class_get_field_from_name(lCls, OBF_FIELD_PLANET);
            Il2CppObject* planet = nullptr;
            bool envOk = false;
            if (fPlanet) il2cpp_field_get_value(realLoc, fPlanet, &planet);
            if (planet && IsUnityObjAlive(planet)) {
                s_planetMissCount = 0;
                // ★ 行星指针变了 = 传送/进入另一颗天体 SOI：旧行星派生数据全部作废。
                //   不这么做的话，新行星这一拍只要有任何字段没读到，
                //   面板就会继续按旧行星的 μ/R 显示轨道根数。
                if (planet != s_lastPlanetSeen) {
                    s_lastPlanetSeen = planet;
                    s_planetEnv.Reset();      // 强制重新解析字段（新行星的 data 子对象可能是别的类）
                    SetLastPlanet(planet);
                    ClearPlanetData();
                    s_prevValid = false;      // 跨行星的速度样本不能拿来做微分
                    s_smoothProgradeErr = 0.0f;
                    s_lastDVTime = 0.0;       // 质量/Δv 也重新统计
                    s_lastDVMass = 0.0f;
                    s_dvSkipFrames = 0;
                }
                s_planetEnv.Bind(planet);
                envOk = s_planetEnv.ReadStatics(planet);
            } else {
                // 连续多拍读不到行星 → 认定行星数据已失效，清掉旧值。
                // 阈值给得比较大，避免单帧瞬断让面板闪一下 0。
                if (s_planetMissCount < kMaxPlanetMiss) s_planetMissCount++;
                if (s_planetMissCount == kMaxPlanetMiss) ClearPlanetData();
            }
            if (hasPos && envOk && g_flightData.planetRadius > 0.0) {
                double r = std::sqrt(posX * posX + posY * posY);
                g_flightData.altitude = (float)(r - g_flightData.planetRadius);
                g_flightData.currentDensity = s_planetEnv.DensityAt((double)g_flightData.altitude);
            }
        }
    }

    // ── 高度与大气密度 ──
    // 距星球中心距离 r = √(x²+y²)，高度 h = r - 行星半径。
    // 注意高度可能为负（部件陷入地表），此处不做截断，交由 UI 显示。
    g_flightData.localGravity = g_flightData.gravity;
    if (hasPos && g_flightData.planetRadius > 0.0) {
        double r_now = std::sqrt(posX * posX + posY * posY);
        double g0 = (double)g_flightData.gravity;
        if (r_now > 0.001 && g0 > 0.0) {
            // 平方反比重力：g(h) = g0 · (R / r)²，R=行星半径，r=到中心距离。
            // 这样高轨处重力衰减正确，G 力/燃料估算不至于失真。
            double ratio = g_flightData.planetRadius / r_now;
            g_flightData.localGravity = (float)(g0 * ratio * ratio);
        }
    }

    // ── 地面静止判定 ──
    // 高度 <30m 且速度 <3m/s 视为贴地静止：此时推力被地面反作用力抵消，
    // 实测加速度不可信，UI 会隐藏/标注 TWR 与推力加速度。
    g_flightData.twrOnGround =
        (hasPos && g_flightData.planetRadius > 0.0 && g_flightData.altitude < 30.0f &&
         (hasVel ? g_flightData.speed < 3.0f : true));

    // ★ 通过发动机状态识别“活动发动机”，不再依赖 Y 坐标：
    //   当前推力 = 所有正在喷的引擎（throttle_Out > 0）
    //   最大推力 = 记住当前级正在工作的引擎集合；熄火后继续沿用这套集合
    //   这样助推器引擎高度不同、同一级不同大小的发动机都能正确统计
    // 推力统计采用“吨力(tf)”作为中间单位，最后再统一乘 9.8 换成 kN。
    float totalMaxThrust_tf = 0.0f;
    float totalCurrentThrust_tf = 0.0f;

    if (f_rocket_partHolder && m_getArray && f_p_modules && f_e_thrust && f_e_throttle_out) {
        void* partHolder = nullptr;
        il2cpp_field_get_value(rocket, f_rocket_partHolder, &partHolder);
        if (partHolder && IsSafePtr(partHolder)) {
            Il2CppObject* partsArray = (Il2CppObject*)il2cpp_runtime_invoke(m_getArray, partHolder, nullptr, nullptr);
            if (partsArray) {
                struct EngineInfo { void* engine; float y; float thrust; float throttle; int fuelState; bool on; };
                std::vector<EngineInfo> engines;

                // 逐个零件扫 EngineModule，收集每台引擎的 thrust/throttle/燃料/开关状态。
                for (void* part : ReadCollection(partsArray)) {
                    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) continue;
                    void* moduleDict = nullptr;
                    il2cpp_field_get_value(part, f_p_modules, &moduleDict);
                    if (!moduleDict || !IsSafePtr(moduleDict)) continue;

                    float py = GetPartLocalY(part);

                    for (auto& pr : ReadDictionaryPairs(moduleDict)) {
                        if (Il2CppStringToUtf8(pr.key) != OBF_EngineModule) continue;
                        for (void* engine : ReadCollection(pr.value)) {
                            if (!engine || !IsUnityObjAlive((Il2CppObject*)engine)) continue;

                            EngineInfo info{};
                            info.engine = engine;
                            info.y = py;

                            void* thrustObj = nullptr;
                            il2cpp_field_get_value(engine, f_e_thrust, &thrustObj);
                            info.thrust = GetFloatValueFromWrapper(thrustObj);

                            void* throttleObj = nullptr;
                            il2cpp_field_get_value(engine, f_e_throttle_out, &throttleObj);
                            info.throttle = GetFloatValueFromWrapper(throttleObj);

                            info.fuelState = ReadEngineFuelState(engine);

                            if (f_e_engineOn) {
                                void* onObj = nullptr;
                                il2cpp_field_get_value(engine, f_e_engineOn, &onObj);
                                if (onObj) info.on = ReadBoolValue(onObj);
                            }
                            engines.push_back(info);
                        }
                    }
                }

                // 1) 当前推力：所有正在喷且还有燃料的引擎
                //    当前推力 = Σ thrust_i · throttle_i（throttle 0..1）
                std::vector<void*> burning;
                for (auto& e : engines) {
                    if (e.throttle > 0.001f && e.fuelState != 1) {
                        totalCurrentThrust_tf += e.thrust * e.throttle;
                        burning.push_back(e.engine);
                    }
                }

                bool maxReady = false;

                // 2) 优先用引擎开启状态（engineOn）：与油门无关，
                //    正好覆盖“有油且开启”“有油未开启”“没油无法开启”三种状态
                //    最大推力 = Σ 开启且有燃料引擎的满推力（不乘油门）。
                if (f_e_engineOn) {
                    int onCount = 0;
                    for (auto& e : engines) {
                        if (!e.on) continue;
                        onCount++;
                        if (e.fuelState == 1) continue;  // 没油的不产生推力
                        totalMaxThrust_tf += e.thrust;
                    }
                    if (onCount > 0) maxReady = true;
                }

                // 3) 兜底：engineOn 读不到时，用“正在喷的引擎”并缓存为当前级
                if (!burning.empty()) {
                    s_currentStageEngines = burning;
                    s_haveStageEngines = true;
                }
                if (!maxReady && s_haveStageEngines) {
                    std::vector<void*> stillOnRocket;
                    for (void* cached : s_currentStageEngines) {
                        for (auto& e : engines) {
                            if (e.engine != cached) continue;
                            stillOnRocket.push_back(cached);
                            if (e.fuelState != 1) {
                                totalMaxThrust_tf += e.thrust;
                                maxReady = true;
                            }
                            break;
                        }
                    }
                    s_currentStageEngines.swap(stillOnRocket);
                    if (s_currentStageEngines.empty()) s_haveStageEngines = false;
                }

                // 4) 还没点过火 / 缓存失效 → 回退：取还有燃料的最底层引擎
                //    “最底层”只是启发式：默认最下面那组是待点火的一级。
                //    容差 1.0 让同一层、安装高度略有差异的引擎算作一组。
                if (!maxReady && !engines.empty()) {
                    float minY = 1e30f;
                    bool anyFueled = false;
                    for (auto& e : engines) {
                        if (e.fuelState == 1) continue;
                        anyFueled = true;
                        if (e.y < minY) minY = e.y;
                    }
                    for (auto& e : engines) {
                        if (e.fuelState == 1) continue;
                        if (anyFueled && std::fabs(e.y - minY) < 1.0f) {
                            totalMaxThrust_tf += e.thrust;
                        }
                    }
                }
            }
        }
    }
    
    // 游戏单位：thrust 是 吨力 (tf)，1 tf = 9.8 kN，质量是吨(t)。推重比 = 吨力 / 吨。
    // 因此 g_flightData 里的推力是 kN（乘 9.8），而 TWR 直接用 tf/t 相除，
    // 因为 1 tf 恰好等于 1 吨质量所受的重力，量纲正好约掉。
    g_flightData.maxThrust = totalMaxThrust_tf * 9.8f;
    g_flightData.currentThrust = totalCurrentThrust_tf * 9.8f;
    
    // ── 推重比 TWR ──
    // TWR = 推力(tf) / 质量(t)。≥1 表示推力足以克服当地重力开始上升。
    // 质量过小时视为数据无效，避免除零。
    if (g_flightData.mass > 0.01f) {
        g_flightData.maxTWR = totalMaxThrust_tf / g_flightData.mass;
        g_flightData.currentTWR = totalCurrentThrust_tf / g_flightData.mass;
        g_flightData.twr = g_flightData.currentTWR;
        g_flightData.twrValid = true;
    } else {
        g_flightData.maxTWR = 0;
        g_flightData.currentTWR = 0;
        g_flightData.twr = 0;
        g_flightData.twrValid = false;
    }

    // ── 速度分解：径向(垂直) / 切向(水平) ──
    // 以“星球中心->火箭”的单位向量为径向 r̂，旋转 90° 得切向 t̂：
    //   v_径向 = v·r̂ ，v_切向 = v·t̂
    // 垂直速度用于判断上升/下降，水平速度接近轨道速度时说明快入轨。
    if (hasVel && hasPos) {
        double r_mag = std::sqrt(posX * posX + posY * posY);
        if (r_mag > 0.001) {
            double radialX = posX / r_mag, radialY = posY / r_mag;
            double tangentX = -radialY, tangentY = radialX;
            g_flightData.verticalSpeed   = (float)(velX * radialX + velY * radialY);
            g_flightData.horizontalSpeed = (float)(velX * tangentX + velY * tangentY);
        }

        // ── 速度角（沿用游戏 SFS 约定）──
        // 数学极角 θ=atan2(vy,vx)，换算成 velocityAngle = 90° - θ：
        //   velocityAngle = 0°  -> 速度正向上（垂直上升）
        //   velocityAngle = 90° -> 速度指向 +x（水平向东）
        //   velocityAngle = ±180° -> 速度向下
        // 归一化到 (-180,180]，低速(<5m/s)时方向无意义，直接不更新。
        if (g_flightData.speed > 5.0f) {
            double vAngMath = std::atan2(velY, velX) * 57.29578;
            float sfs_vAng = 90.0f - (float)vAngMath;
            if (std::isfinite(sfs_vAng)) {
                sfs_vAng = std::fmod(sfs_vAng, 360.0f);
                while (sfs_vAng >  180.0f) sfs_vAng -= 360.0f;
                while (sfs_vAng < -180.0f) sfs_vAng += 360.0f;
                g_flightData.velocityAngle = sfs_vAng;

                // 攻角误差 progradeError = 速度方向 - 机身朝向，取最短角差；
                // 一阶低通 (0.8 旧 + 0.2 新) 抑制定向抖动，供自动驾驶对正速度矢量。
                float pErr = g_flightData.velocityAngle - g_flightData.rotation;
                if (std::isfinite(pErr)) {
                    pErr = std::fmod(pErr, 360.0f);
                    while (pErr >  180.0f) pErr -= 360.0f;
                    while (pErr < -180.0f) pErr += 360.0f;
                    s_smoothProgradeErr = s_smoothProgradeErr * 0.8f + pErr * 0.2f;
                    g_flightData.progradeError = s_smoothProgradeErr;
                }
            }
        } else {
            g_flightData.progradeError = 0.0f;
            s_smoothProgradeErr = 0.0f;
        }

        bool highWarp = (currentTimeScale > 10.0f);

        // ── 计算采样间隔 dt ──
        // 优先用游戏内时间差(和物理一致，受 warp 影响)，没有则退化为真实时间差。
        // 后面 a≈Δv/dt 依赖 dt 可靠，所以 dt 异常时宁可丢弃样本。
        double dt = 0.0;
        if (hasTime && s_prevGameTime > 0.0 && gameTime > s_prevGameTime + 1e-6) {
            dt = gameTime - s_prevGameTime;
        }
        if (dt < 0.001 && s_prevRealTime > 0.0) {
            dt = GetCurrentTime() - s_prevRealTime;
        }

        // 瞬移/传送检测：单次采样速度突变 >1000 m/s，说明不是真实加速(而是读档或传送)，
        // 此时算出的加速度会是天文数字，必须作废样本。
        bool isTeleport = false;
        if (s_prevValid && dt > 0.001) {
            double dvx = velX - s_prevVelX, dvy = velY - s_prevVelY;
            double deltaV = std::sqrt(dvx * dvx + dvy * dvy);
            if (deltaV > 1000.0) isTeleport = true;
        }

        // 高倍速 warp(时间倍率>10)、暂停、瞬移、或 dt>1s，都跳过加速度/G力计算。
        if (highWarp || timePaused || isTeleport || dt > 1.0) {
            g_flightData.acceleration = 0.0f;
            g_flightData.gForce = 0.0f;
            g_flightData.thrustAccel = 0.0f;
            s_prevValid = false;
        } else {
            if (s_prevValid && dt > 0.001) {
                double dvx = velX - s_prevVelX, dvy = velY - s_prevVelY;
                double ax = dvx / dt, ay = dvy / dt;
                float accelMag = (float)std::sqrt(ax * ax + ay * ay);

                if (std::isfinite(accelMag)) {
                    if (g_flightData.acceleration == 0.0f) g_flightData.acceleration = accelMag;
                    else g_flightData.acceleration = g_flightData.acceleration * 0.9f + accelMag * 0.1f;
                    
                    // 合加速度 a = Δv/Δt。但其中包含重力，需要扣掉重力加速度才是“净推力加速度”：
                    //   g⃗ = -g_local · r̂（指向星球中心）
                    //   a_推力 = a⃗ - g⃗ ，G力 = |a_推力| / 9.80665
                    // 两者都做指数平滑(0.9/0.1)降噪；地面静止时推力加速度无意义置 0。
                    double r = std::sqrt(posX * posX + posY * posY);
                    double gCur = (double)g_flightData.localGravity;
                    double gx = (r > 0.0) ? -gCur * (posX / r) : 0.0;
                    double gy = (r > 0.0) ? -gCur * (posY / r) : 0.0;

                    double aPropX = ax - gx, aPropY = ay - gy;
                    float thrustAccelInst = (float)std::sqrt(aPropX * aPropX + aPropY * aPropY);
                    float gForceInst = thrustAccelInst / 9.80665f;
                    if (std::isfinite(gForceInst)) {
                        if (g_flightData.gForce == 0.0f) g_flightData.gForce = gForceInst;
                        else g_flightData.gForce = g_flightData.gForce * 0.9f + gForceInst * 0.1f;
                    }
                    if (std::isfinite(thrustAccelInst)) {
                        if (g_flightData.twrOnGround) {
                            g_flightData.thrustAccel = 0.0f;
                        } else {
                            if (thrustAccelInst < 0.05f && g_flightData.thrustAccel < 0.1f) {
                                g_flightData.thrustAccel = 0.0f;
                            } else if (g_flightData.thrustAccel == 0.0f) {
                                g_flightData.thrustAccel = thrustAccelInst;
                            } else {
                                g_flightData.thrustAccel = g_flightData.thrustAccel * 0.8f + thrustAccelInst * 0.2f;
                            }
                        }
                    }
                }
            }
        }

        s_prevVelX = velX; s_prevVelY = velY;
        s_prevRealTime = GetCurrentTime();
        if (hasTime) s_prevGameTime = gameTime;

        if (!highWarp && !timePaused && !isTeleport && dt <= 1.0) s_prevValid = true;

    } else {
        g_flightData.twrOnGround = false;
        g_flightData.thrustAccel = 0.0f;
    }

    // ── 二体轨道根数求解 ──
    // 以行星质点为中心的平面二体问题：
    //   比机械能   ε = v²/2 - μ/r      (μ = planetMass，即引力参数 GM)
    //   比角动量   h = x·vy - y·vx
    //   ε<0 为椭圆(束缚轨道)，ε≥0 为抛物线/双曲线(逃逸)。
    // 椭圆：
    //   半长轴 a = -μ/(2ε)
    //   偏心率 e = √(1 + 2ε·h²/μ²)
    //   远地点 = a(1+e) - R，近地点 = a(1-e) - R
    //   周期 T = 2π·√(a³/μ)，平近点角 M = E - e·sinE (E 为偏近点角)
    // 到拱点时间由当前偏近点角与平近点角推得(见下方分段)。
    g_flightData.hasOrbit = false;
    if (hasVel && hasPos && g_flightData.planetMass > 0.0 && g_flightData.planetRadius > 0.0) {
        double mu = g_flightData.planetMass;
        double r_mag = std::sqrt(posX * posX + posY * posY);
        double v2 = velX * velX + velY * velY;
        double epsilon = (v2 / 2.0) - (mu / r_mag);

        if (r_mag > 0.001) {
            double h = posX * velY - posY * velX;
            double h2 = h * h;
            double vr = (posX * velX + posY * velY) / r_mag;

            g_flightData.longitude = (float)(std::atan2(posY, posX) * 57.29578);
            if (g_flightData.longitude < 0.0f) g_flightData.longitude += 360.0f;

            g_flightData.timeToApoapsis = -1.0f;
            g_flightData.timeToPeriapsis = -1.0f;

            if (epsilon < 0.0) {
                // 椭圆轨道分支
                double a = -mu / (2.0 * epsilon);
                double e = std::sqrt(1.0 + (2.0 * epsilon * h2) / (mu * mu));
                if (e >= 0.0 && e < 1.0) {
                    g_flightData.apoapsisHeight  = a * (1.0 + e) - g_flightData.planetRadius;
                    g_flightData.periapsisHeight = a * (1.0 - e) - g_flightData.planetRadius;
                    g_flightData.eccentricity    = e;
                    g_flightData.orbitalPeriod   = 2.0 * 3.141592653589793 * std::sqrt((a * a * a) / mu);
                    g_flightData.hasOrbit = true;

                    // 由偏近点角 E 求平近点角 M，再除以平均角速度 n 得飞行时间。
                    // vr>0 表示正在远离近地点(上升段)，则下一个拱点是远地点；
                    // vr<0 表示正在接近近地点，则先到近地点。分段保证结果落在 0..2π。
                    double n = std::sqrt(mu / (a * a * a));
                    double cosE = (a - r_mag) / (a * e);
                    if (cosE > 1.0) cosE = 1.0;
                    if (cosE < -1.0) cosE = -1.0;

                    double E = std::acos(cosE);
                    if (vr < 0.0) E = 2.0 * 3.141592653589793 - E;

                    double M = E - e * std::sin(E);

                    if (vr > 0.0) {
                        g_flightData.timeToApoapsis = (float)((3.141592653589793 - M) / n);
                        g_flightData.timeToPeriapsis = (float)((2.0 * 3.141592653589793 - M) / n);
                    } else {
                        g_flightData.timeToApoapsis = (float)((3.0 * 3.141592653589793 - M) / n);
                        g_flightData.timeToPeriapsis = (float)(M / n);
                    }
                }
            } else {
                // 双曲线/抛物线分支（ε≥0）：无闭合轨道，远地点记为无穷(1e12)。
                // 半正焦弦 p = h²/μ，近地点 r_p = p/(1+e)。
                // 用双曲偏近点角 H 与平均近点角 M = e·sinhH - H 求到近地点的时间。
                g_flightData.apoapsisHeight  = 1e12;
                double p = h2 / mu;
                double e = std::sqrt(1.0 + (2.0 * epsilon * h2) / (mu * mu));
                g_flightData.eccentricity = e;
                g_flightData.orbitalPeriod = 0.0;
                g_flightData.hasOrbit = true;

                if (h2 > 1e-6) {
                    double r_p = p / (1.0 + e);
                    g_flightData.periapsisHeight = r_p - g_flightData.planetRadius;

                    double a = -mu / (2.0 * epsilon);
                    double coshH = (r_mag - a) / (-a * e);
                    if (coshH < 1.0) coshH = 1.0;
                    double H = std::acosh(coshH);
                    if (vr < 0.0) H = -H;

                    double M = e * std::sinh(H) - H;
                    double n = std::sqrt(-mu / (a * a * a));

                    if (vr > 0.0) {
                        g_flightData.timeToPeriapsis = (float)(-M / n);
                    } else {
                        g_flightData.timeToPeriapsis = (float)(M / n);
                    }
                    g_flightData.timeToApoapsis = -1.0f;
                } else {
                    g_flightData.periapsisHeight = -g_flightData.planetRadius;
                    g_flightData.timeToPeriapsis = -1.0f;
                    g_flightData.timeToApoapsis = -1.0f;
                }
            }
        }
    }

    // ── 分级 Δv 更新调度 ──
    // Δv 要遍历全部零件，属于重活，最多每秒算一次。
    // 质量相对上次变化超过 30% 视为刚分离/抛整流罩：跳过几帧等新火箭对象稳定，
    // 否则会拿“分离瞬间的中间态”算出错误级数。
    if (s_dvSkipFrames > 0) {
        s_dvSkipFrames--;
    } else {
        double now_dv = GetCurrentTime();
        if (now_dv - s_lastDVTime > 1.0) {
            float massNow = g_flightData.mass;
            bool massJump = (s_lastDVMass > 0.01f && massNow > 0.0f &&
                             fabsf(massNow - s_lastDVMass) > s_lastDVMass * 0.3f);
            if (massJump) {
                s_dvSkipFrames = 10;
                s_lastDVMass = massNow;
                s_lastDVTime = 0.0;
            } else {
                s_lastDVTime = now_dv;
                s_lastDVMass = massNow;
                DeltaV_Calculate(rocket);
            }
        }
    }
}

// ────── 带异常保护的外层入口 ──────
// 安装 SIGSEGV/SIGBUS 处理器 + sigsetjmp：内部采样一旦读崩就跳回这里，
// 恢复旧信号处理器后正常返回，绝不让游戏进程跟着崩。
// 用 thread_local 的 jmp_buf 保证只捕获本线程的崩溃。
void FlightTelemetry_Tick(void* externalRocket) {
    if (!il2cpp_ready || !s_initialized) return;

    if (s_in_fc) return;

    struct sigaction sa;
    sa.sa_handler = FcSigHandler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = SA_NODEFER;
    sigaction(SIGSEGV, &sa, &s_fc_old_segv);
    sigaction(SIGBUS,  &sa, &s_fc_old_bus);

    s_in_fc = 1;
    if (sigsetjmp(s_fc_jmp, 1) == 0) {
        FlightTelemetry_Tick_Internal(externalRocket);
        s_in_fc = 0;
    } else {
        s_in_fc = 0;
    }
    sigaction(SIGSEGV, &s_fc_old_segv, nullptr);
    sigaction(SIGBUS,  &s_fc_old_bus,  nullptr);
}

// ────── 暂停保活（由后台轮询线程调用） ──────
// 游戏暂停时通常不再调用 Rocket.Update，也就是说心跳（NotifyRocketAlive）会断掉。
// 而 UI 靠“最近是否收到过存活通知”判断“是否在飞行场景”，心跳一断，
// 面板就会整块切成“未检测到玩家火箭”，暂停前那一帧的数据全部看不到。
// 这里在暂停期间由常驻的后台线程代刷心跳，让面板保持暂停前的最后一帧数据；
// 一旦恢复运行，心跳重新由 Rocket.Update 提供，这里就不再插手。
static bool IsGamePausedNow() {
    if (!m_getTimeScale) return false;
    Il2CppException* ex = nullptr;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getTimeScale, nullptr, nullptr, &ex);
    if (ex || !boxed) return false;
    float ts = ReadBoxedFloat(boxed);
    return std::isfinite(ts) && ts < 0.01f;
}

void FlightTelemetry_SafeUpdate() {
    if (!il2cpp_ready || !s_initialized) return;

    // 降频到 ~10Hz：暂停判定不需要跟帧走，太频繁只是白白增加反射调用。
    static int s_pauseCheckCounter = 0;
    if (++s_pauseCheckCounter < 5) return;
    s_pauseCheckCounter = 0;

    // 只延长“仍在有效期内”的心跳，不复活早已过期的会话：
    // 否则从飞行退回太空中心后（那边火箭不再更新）再暂停，会把旧数据重新挂上面板。
    double last = s_lastRocketAliveTime.load();
    if (last <= 0.0) return;
    if (GetCurrentTime() - last > 3.0) return;

    // 判定为“暂停”的条件，避免误续：
    //   1) 游戏时间倍率 ≈ 0（与 Tick 内判定暂停用的是同一个信号）；
    //      Time.get_timeScale 没解析到时按“暂停”处理，交给下面的存活检查兜底；
    //   2) 玩家火箭对象仍然活着 —— 真正离开飞行时火箭会被销毁（m_CachedPtr 归零），
    //      这里就不会再续心跳，面板照常回到“未检测到玩家火箭”。
    if (m_getTimeScale && !IsGamePausedNow()) return;
    Il2CppObject* rocket = GetPlayerRocketSafe();
    if (!rocket || !IsUnityObjAlive(rocket)) return;

    FlightTelemetry_NotifyRocketAlive();
}