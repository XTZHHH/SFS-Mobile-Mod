#include "FlightHooks.h"
#include "Common.h"
#include "Log.h"
#include "FlightTelemetry.h"
#include "AutoControl.h"
#include "AutoPilot.h"
#include "TimewarpControl.h"
#include "AutoLaunch.h"
#include "AutoTransfer.h"
#include "ObfuscatedNames.h"
#include <cstring>

// ==============================================================================
// FlightHooks.cpp —— 给游戏的飞行主循环挂钩子
// ------------------------------------------------------------------------------
// 职责：用 DobbyHook(内联 Hook/函数指针替换)拦截游戏 Rocket.Update，
//       这样每次游戏更新玩家火箭时，模组能插一段自己的逻辑：
//       刷新遥测 -> 跑自动驾驶/时间加速/自动发射。
// 在整体流程中的位置：
//   TryInstallFlightHooks() 由 FlightTelemetry_Init 调用，找到 Rocket.Update 后挂钩。
//   之后游戏每帧 -> hook_RocketUpdate -> FlightTelemetry_Tick / AutoControl_Tick 等。
// 为什么挂在 Update 而不是自己开线程：
//   il2cpp/Unity 的对象只能在 Unity 主线程安全访问，必须借游戏自己的更新时机执行。
// 主要坑：
//   1. 必须调用原函数 orig_RocketUpdate，否则火箭逻辑会“卡死”。
//   2. 游戏里火箭对象不止一个(场景装饰/残骸)，要用 isPlayer 字段过滤出玩家的。
//   3. isPlayer 是包装类(Bool_Reference)，真实布尔在它的 value 字段里，
//      包装对象可能为空/已销毁，读前要判活，读不到时保守放行(返回 true)。
//   4. 字段/方法都可能被混淆，Update 也可能定义在父类，需要沿继承链查找。
// ==============================================================================

// DobbyHook：把 address 处的机器码替换为跳到 replace 的跳板，
// 并把原函数地址写回 origin，供我们“调用原函数”。
extern "C" void DobbyHook(void *address, void *replace, void **origin);
extern bool IsUnityObjAlive(Il2CppObject* obj);

// 原始 Rocket.Update 的函数指针(带 self 参数)；Hook 后由我们转调。
typedef void (*VoidSelfFunc)(void* self);
static VoidSelfFunc orig_RocketUpdate = nullptr;
// 防止重复挂钩(每次 Update 都会走到这里，必须只装一次)。
static bool s_flight_hooked = false;

// ────── isPlayer 字段缓存 ──────
// s_f_isPlayer：Rocket(或其父类)上的 isPlayer 字段，类型是布尔包装类的引用。
// s_f_isPlayerValue：包装类(或其父类)上的 value 字段，真正的 bool 存在这里。
// s_isPlayerCls：缓存包装类类型，类不变就不用重复找字段。
static FieldInfo* s_f_isPlayer = nullptr;
static Il2CppClass* s_isPlayerCls = nullptr;
static FieldInfo* s_f_isPlayerValue = nullptr;

// 判断该火箭是不是“玩家的火箭”。找不到 isPlayer 字段时返回 true(宁可多跑不漏跑)。
static bool IsPlayerRocket(Il2CppObject* rocket) {
    if (!rocket) return false;

    if (!s_f_isPlayer) {
        // 沿“当前类 -> 父类”向上找 isPlayer；Rocket 的基类可能才定义它。
        Il2CppClass* rc = il2cpp_object_get_class(rocket);
        if (rc) {
            Il2CppClass* k = rc;
            while (k) {
                s_f_isPlayer = il2cpp_class_get_field_from_name(k, OBF_FIELD_IS_PLAYER);
                if (s_f_isPlayer) break;
                k = il2cpp_class_get_parent(k);
            }
        }
    }
    if (!s_f_isPlayer) return true;

    // isPlayer 字段本身是个对象引用(布尔包装类)，先取出包装对象。
    void* ipObj = nullptr;
    il2cpp_field_get_value(rocket, s_f_isPlayer, &ipObj);
    if (!ipObj || !IsUnityObjAlive((Il2CppObject*)ipObj)) return false;

    Il2CppClass* cls = il2cpp_object_get_class(ipObj);
    if (!cls) return false;

    if (cls != s_isPlayerCls) {
        // 首次遇到该包装类：找 value 字段；类变了(理论上不会)则重新找。
        s_isPlayerCls = cls;
        s_f_isPlayerValue = il2cpp_class_get_field_from_name(cls, OBF_FIELD_VALUE);
        if (!s_f_isPlayerValue) {
            Il2CppClass* p = il2cpp_class_get_parent(cls);
            while (p && !s_f_isPlayerValue) {
                s_f_isPlayerValue = il2cpp_class_get_field_from_name(p, OBF_FIELD_VALUE);
                p = il2cpp_class_get_parent(p);
            }
        }
    }
    if (!s_f_isPlayerValue) return false;

    // 真正的玩家归属标记：读取包装对象里的 bool value。
    bool v = false;
    il2cpp_field_get_value(ipObj, s_f_isPlayerValue, &v);
    return v;
}

// ────── Hook 回调：替换 Rocket.Update ──────
// 流程：先跑原函数(保证游戏逻辑正常) -> 只处理玩家火箭 -> 记录存活时间戳
// -> 幂等初始化各子系统 -> 每帧刷遥测/时间加速/自动发射 -> 条件触发自动驾驶。
static void hook_RocketUpdate(void* self) {
    // 关键：必须先调用原 Update，否则火箭自身的物理/输入更新会停摆。
    if (orig_RocketUpdate) orig_RocketUpdate(self);
    if (!self) return;

    // 只接管玩家火箭，忽略残骸/场景里的其它 Rocket 实例。
    if (!IsPlayerRocket((Il2CppObject*)self)) {
        return;
    }

    // 打上“玩家火箭存活”的时间戳，UI 据此判断是否在飞行中。
    FlightTelemetry_NotifyRocketAlive();

    // 各子系统 Init 都是幂等的(内部有 bool 守卫)，这里每帧调是安全的。
    FlightTelemetry_Init();
    AutoControl_Init();
    AutoPilot_Init();
    AutoLaunch_Init();
    AutoTransfer_Init();

    // 刷新遥测数据(g_flightData)，是所有面板/自动驾驶的数据源。
    FlightTelemetry_Tick(self);

    Timewarp_Tick();                // ★ 无条件调用
    AutoLaunch_Tick();              // ★ 无条件调用（关键！）
    AutoTransfer_Tick(self);        // 自动地月转移（空闲时只刷新预览）

    // 只有用户开启自动驾驶/自动分级/手动分级请求时才跑 AutoControl，
    // 减少不必要开销，也避免在用户手动操作时抢控制权。
    if (g_auto_enabled.load()
        || g_auto_staging_enabled.load()
        || g_manual_stage_request.load()
        || AutoTransfer_IsActive()) {
        AutoControl_Tick(self);
    }
}

// ────── 安装 Hook ──────
// 找一个合适的每帧更新函数(Rocket.Update，找不到就 FixedUpdate)并替换。
// 装成功一次后 s_flight_hooked=true，后续直接返回。
void TryInstallFlightHooks() {
    if (s_flight_hooked) return;

    // 通过混淆符号拿到 Rocket 类；拿不到说明游戏版本不匹配，静默放弃(稍后重试)。
    Il2CppClass* rc = FindClassByNameAcrossAssemblies(OBF_Rocket);
    if (!rc) return;

    // 优先 Update(0 参数实例方法)；Rocket 可能没有重写，沿父类链继续找。
    MethodInfo* m = il2cpp_class_get_method_from_name(rc, OBF_METHOD_UPDATE, 0);
    if (!m) {
        Il2CppClass* parent = il2cpp_class_get_parent(rc);
        while (parent && !m) {
            m = il2cpp_class_get_method_from_name(parent, OBF_METHOD_UPDATE, 0);
            parent = il2cpp_class_get_parent(parent);
        }
    }

    // 没有 Update 就退回 FixedUpdate（固定步长物理更新），同样每帧都会跑到。
    if (!m) m = il2cpp_class_get_method_from_name(rc, OBF_METHOD_FIXED_UPDATE, 0);

    if (m) {
        // MethodInfo 的首个机器字是编译后的原生函数入口地址(绝对地址或指针)。
        // 校验地址 >0x1000，排除 null/未编译的占位值，避免 DobbyHook 崩溃。
        void* ptr = *(void**)m;
        if (ptr && (uintptr_t)ptr >= 0x1000) {
            DobbyHook(ptr, (void*)hook_RocketUpdate, (void**)&orig_RocketUpdate);
            s_flight_hooked = true;
        }
    }
}