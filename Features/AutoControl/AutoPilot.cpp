// =============================================================================
// AutoPilot.cpp —— 姿态（转向）闭环控制器
//
// 作用：把火箭转到指定角度并保持。它不自己调用游戏方法，而是用 DobbyHook
//       拦截 Rocket 的转向方法（GetTurnAxis，混淆名见 ObfuscatedNames.h），
//       在游戏每次向刚体施加转向力矩时，用自己的控制器算出舵量返回，从而“接管”
//       转向输入；其余火箭（非玩家/场景里其它物体）原样转发给原函数。
//
// 在整体流程中的位置：
//   AutoLaunch.cpp 调用 AutoPilot_SetTargetRotation()（角度模式，用于圆化对准）
//   或 AutoPilot_SetRateTarget()（角速度模式，用于重力转弯），
//   然后每帧由游戏的物理更新回调 hook_GetTurnAxis 读取目标并输出舵量。
//
// 两种控制模式：
//   1) 角度模式：位置环（制动曲线）→ 速度环（微分）→ 角加速度阻尼，
//      到位后进入“锁定”用小死区维持，偏大自动解锁重转。
//   2) 角速度模式：只做速度环+积分+阻尼，直接跟踪 dθ/dt，没有刹车切换，
//      专门给重力转弯这种“目标一直在动”的场景，避免来回摆动。
//
// 关键换算：
//   角加速度 a = 舵量(力矩) / 转动惯量。游戏里 torque 不是转动惯量，但
//   把 torque/mass 当作“单位质量角加速度”足够做归一化，单位换算乘 57.29578（rad→°）。
//
// 坑：
//   · isPlayer 字段在某个包装类里，字段名可能被混淆成 value/m_Value，
//     所以 IsPlayerRocket 逐级父类查找；找不到时按“是玩家”处理（宁可接管）。
//   · 分离后游戏会换一个新的 Rocket 实例，必须做 rocket_switched 处理，
//     否则角速度差分会在新旧实例之间算出一个巨大的假角速度。
//   · DobbyHook 要把方法指针 *method 当作函数地址（il2cpp 方法指针的首字）。
// =============================================================================
#include "AutoPilot.h"
#include "Common.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "Il2CppUtils.h"
#include <cmath>
#include <cstring>
#include <atomic>

extern bool IsUnityObjAlive(Il2CppObject* obj);
extern "C" void DobbyHook(void *address, void *replace, void **origin);

// ─────────────────────────────────────────────────────────────
// 字段
// ─────────────────────────────────────────────────────────────
static Il2CppClass* s_rocketCls = nullptr;
static FieldInfo* f_rk_rb2d = nullptr;

static MethodInfo* m_getSFSRotation = nullptr;
static MethodInfo* m_getTurnAxis = nullptr;
static MethodInfo* m_getMass = nullptr;

static FieldInfo* s_f_isPlayer = nullptr;
static Il2CppClass* s_isPlayerCls = nullptr;
static FieldInfo* s_f_isPlayerValue = nullptr;

// ─────────────────────────────────────────────────────────────
// 状态
// ─────────────────────────────────────────────────────────────
static std::atomic<bool>  s_enabled{false};
static std::atomic<bool>  s_arrived{true};
static std::atomic<bool>  s_locked{false};
static std::atomic<float> s_target_rotation{0.0f};
static std::atomic<float> s_current_rotation{0.0f};
static std::atomic<float> s_angular_velocity{0.0f};

// 转向超时上限。原来 30s 太短：157° 的大幅掉头按约 5°/s 需要 30s 以上，
// 会在还没转完时被判定超时并直接关闭自动驾驶，之后就只能斜着推。
// 这里放宽到 90s，足够完成 180° 掉头。
static const double kTimeoutSec = 900.0;

static double s_active_elapsed = 0.0;
static double s_last_tick_time = 0.0;

static float  s_prev_rot = 0.0f;
static double s_prev_time = 0.0;
static bool   s_prev_valid = false;
static float  s_filtered_angVel = 0.0f;

// ── 微积分级联控制器状态（位置环 → 速度环 → 角加速度） ──
// s_err_integral：位置误差积分，用来消除“恒定偏置”（如重心偏移、常值气动力矩）。
// s_filtered_angAccel：角速度的差分，作为二阶阻尼，抑制过冲。
// s_target_rate：目标角速度前馈（目标自身在移动时直接叠加，不需要等误差出现）。
// 这些状态在目标小步变化时保留、在目标大幅变化/分离时清零。
static float  s_err_integral = 0.0f;        // ∫error dt (°·s)，消除恒定偏置
static float  s_filtered_angAccel = 0.0f;   // d(angVel)/dt (°/s²)，角加速度反馈
static float  s_prev_angVel = 0.0f;
static double s_prev_accel_time = 0.0;

// 目标连续变化（重力转弯/顺行跟踪）时的目标角速度前馈
static float  s_target_rate = 0.0f;         // d(target)/dt (°/s)
static double s_target_rate_time = 0.0;

// 到位判定计数（连续 N 拍才锁定，避免瞬时穿过目标误判）
static int    s_settle_count = 0;

// ── 角速度模式（重力转弯专用：直接跟踪角速度，不做角度制动） ──
static std::atomic<bool>  s_rate_mode{false};
static std::atomic<float> s_target_angvel{0.0f};
static float  s_rate_integral = 0.0f;       // ∫(角速度误差)dt

// 控制增益
static const float kBrakeMargin   = 0.85f;  // 制动能力安全系数（留余量防超调）
static const float kVelGain       = 3.2f;   // 速度环增益（1/s）
static const float kIntegralGain  = 0.35f;  // 积分增益
static const float kAccelFeedback = 0.25f;  // 实测角加速度反馈（阻尼）
static const float kMaxSpinTime   = 1.1f;   // 最大角速度 ≈ 角加速度 × 该时间
static const float kRateGain      = 3.0f;   // 角速度模式：速度误差→角加速度 (1/s)
static const float kRateIntegral  = 0.7f;   // 角速度模式：积分增益
static const float kRateAccelFb   = 0.15f;  // 角速度模式：角加速度阻尼

// 火箭实例跟踪（玩家当前火箭）
static void* s_last_self = nullptr;

typedef void (*VoidSelfFunc)(void* self);
typedef float (*GetTurnAxisFunc)(void* self, float torque, bool useStopRotation);

static VoidSelfFunc orig_RocketFixedUpdate = nullptr;
static GetTurnAxisFunc orig_GetTurnAxis = nullptr;
static bool s_hooked_update = false;
static bool s_hooked_turnaxis = false;
static bool s_inited = false;

// ────── 判断“这是不是玩家当前操控的火箭” ──────
// 游戏里有多个 Rocket 实例（残骸、其它飞行器），只能接管玩家的那一个。
// isPlayer 是一个字段，但它通常指向一个布尔包装类而不是 bool 本身：
//   先在 Rocket 及其父类里找 isPlayer 字段；
//   再在包装类里找 value / m_Value 字段（混淆后名字不固定，逐级父类找）。
// 任何一步找不到时的策略：字段完全不存在 → 当成玩家（宁可接管，保证功能可用）；
// 字段存在但包装对象为空/已销毁 → 当成非玩家（避免对残骸输出舵量）。
static bool IsPlayerRocket(Il2CppObject* rocket) {
    if (!rocket) return false;
    if (!s_f_isPlayer) {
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
    void* ipObj = nullptr;
    il2cpp_field_get_value(rocket, s_f_isPlayer, &ipObj);
    if (!ipObj || !IsUnityObjAlive((Il2CppObject*)ipObj)) return false;
    Il2CppClass* cls = il2cpp_object_get_class(ipObj);
    if (!cls) return false;
    if (cls != s_isPlayerCls) {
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
    bool v = false;
    il2cpp_field_get_value(ipObj, s_f_isPlayerValue, &v);
    return v;
}

// ────── 从游戏对象读姿态与质量 ──────
// GetRotation 返回装箱 float：il2cpp_runtime_invoke 的返回值是 Il2CppObject*，
// 必须先 unbox 才能按 float* 读取，否则读到的是对象头而不是数值。
// 读失败时返回 0/1 这种“安全值”，让控制器不至于因 NaN 输出乱舵。
static float ReadSFSRotation(void* rocket) {
    if (!rocket || !m_getSFSRotation) return 0.0f;
    Il2CppException* ex = nullptr;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getSFSRotation, rocket, nullptr, &ex);
    if (ex || !boxed) return 0.0f;
    void* raw = il2cpp_object_unbox(boxed);
    if (!raw) return 0.0f;
    float v = *(float*)raw;
    while (v > 180.0f) v -= 360.0f;
    while (v < -180.0f) v += 360.0f;
    return v;
}

static float ReadMass(void* rocket) {
    if (!rocket || !f_rk_rb2d || !m_getMass) return 1.0f;
    void* rb2d = nullptr;
    il2cpp_field_get_value(rocket, f_rk_rb2d, &rb2d);
    if (!rb2d || !IsUnityObjAlive((Il2CppObject*)rb2d)) return 1.0f;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m_getMass, rb2d, nullptr, nullptr);
    if (!boxed) return 1.0f;
    void* raw = il2cpp_object_unbox(boxed);
    return raw ? *(float*)raw : 1.0f;
}

static float NormalizeAngle(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static float Clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

// ────── 差分求角速度（°/s） ──────
// 游戏没有直接暴露角速度，只能用 rotation 的一阶差分：
//   ω = Δθ / Δt，Δθ 先归一化到 −180~180，避免跨 ±180 时跳变 360°。
// 过滤规则：
//   dt < 5 ms  → 重复帧，沿用上次值；
//   dt > 100 ms → 掉帧/暂停，重置为 0（继续用旧值会算出错误的制动量）；
//   |ω| > 180°/s → 明显是异常跳变，丢弃本次原始值。
// 最后做一阶低通 0.6/0.4，抑制数值噪声，代价是约 1~2 帧延迟。
static float UpdateAngVelDiff(float current_rot, double now, bool rocket_switched) {
    if (rocket_switched) {
        s_prev_rot = current_rot;
        s_prev_time = now;
        s_prev_valid = true;
        return s_filtered_angVel;
    }

    if (!s_prev_valid) {
        s_prev_rot = current_rot;
        s_prev_time = now;
        s_prev_valid = true;
        s_filtered_angVel = 0.0f;
        return 0.0f;
    }

    double dt = now - s_prev_time;
    if (dt < 0.005) return s_filtered_angVel;
    if (dt > 0.1) {
        s_prev_rot = current_rot;
        s_prev_time = now;
        s_filtered_angVel = 0.0f;
        return 0.0f;
    }

    float dRot = NormalizeAngle(current_rot - s_prev_rot);
    float raw = dRot / (float)dt;

    if (fabsf(raw) > 180.0f) raw = s_filtered_angVel;
    s_filtered_angVel = s_filtered_angVel * 0.6f + raw * 0.4f;

    s_prev_rot = current_rot;
    s_prev_time = now;
    return s_filtered_angVel;
}

// ─────────────────────────────────────────────────────────────
// 角加速度（角速度的导数，度/秒²）
// ─────────────────────────────────────────────────────────────
static float UpdateAngAccel(float angVel, double now) {
    if (s_prev_accel_time <= 0.0) {
        s_prev_angVel = angVel;
        s_prev_accel_time = now;
        return 0.0f;
    }

    double dt = now - s_prev_accel_time;
    if (dt < 0.005 || dt > 0.1) {
        s_prev_angVel = angVel;
        s_prev_accel_time = now;
        return s_filtered_angAccel;
    }

    float raw = (angVel - s_prev_angVel) / (float)dt;
    if (fabsf(raw) > 360.0f) raw = s_filtered_angAccel;
    s_filtered_angAccel = s_filtered_angAccel * 0.7f + raw * 0.3f;

    s_prev_angVel = angVel;
    s_prev_accel_time = now;
    return s_filtered_angAccel;
}

// ─────────────────────────────────────────────────────────────
// 转向算法：位置环（制动曲线）→ 速度环（微分）→ 角加速度反馈
//   error       : 目标 - 当前 (°)
//   angVelDeg   : 角速度 (°/s，即误差的一阶导)
//   angAccelDeg : 角加速度 (°/s²，即误差的二阶导)
//   accelDeg    : 满舵可提供的角加速度 (°/s²)
//   dt          : 本拍时间步
//   targetRate  : 目标角速度 (°/s)，目标本身在移动时的前馈
// ─────────────────────────────────────────────────────────────
static float ComputeTurnAxis(float error, float angVelDeg, float angAccelDeg,
                             float accelDeg, float dt, float targetRate) {
    error = NormalizeAngle(error);
    float absError = fabsf(error);
    float a = (accelDeg > 0.05f) ? accelDeg : 0.05f;
    float aBrake = a * kBrakeMargin;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.02f;

    // ① 位置环：带执行延迟的精确制动速度（对运动方程积分得到）
    //    从当前时刻起满舵减速：延迟 Td 内速度不变，之后以 a_brk 匀减速
    //      制动距离 = v*Td + v²/(2*a_brk) = |e|
    //    ⇒ v_stop = -a_brk*Td + sqrt((a_brk*Td)² + 2*a_brk*|e|)
    float Td = dt * 1.5f;                       // 留 1.5 拍执行延迟余量
    float aTd = aBrake * Td;
    float vStop = -aTd + sqrtf(aTd * aTd + 2.0f * aBrake * absError);
    if (vStop < 0.0f) vStop = 0.0f;

    // 方向：误差足够大时按误差方向；已在目标上时按当前角速度反方向
    float sign;
    if (absError > 0.0005f) {
        sign = (error > 0.0f) ? 1.0f : -1.0f;
    } else {
        sign = (angVelDeg >= 0.0f) ? -1.0f : 1.0f;
    }

    // 目标移动前馈：误差越小越弱，接近目标时自然淡出，避免被移动目标拖过头
    float ff = targetRate * Clampf(absError * 0.5f, 0.0f, 1.0f);
    float vCmd = sign * vStop + ff;

    // 自适应最高角速度（时间最优 + 物理上限）
    float vMax = a * kMaxSpinTime;
    if (vMax < 2.0f) vMax = 2.0f;
    if (vCmd > vMax) vCmd = vMax;
    if (vCmd < -vMax) vCmd = -vMax;

    // ② 超速刹车：沿目标方向的实际角速度超过制动包络 → 直接满舵减速
    //    大角度转向“偏过头”的主因就是这里刹不住：比例环到末端只有部分舵量，
    //    达不到制动曲线假设的减速度，所以必须由满舵兜底。
    float wToward = (absError > 0.0005f) ? (angVelDeg * sign) : fabsf(angVelDeg);
    bool needBrake = (absError > 0.0005f) ? (wToward > vStop + 0.05f)
                                          : (fabsf(angVelDeg) > 0.05f);
    if (needBrake) {
        s_err_integral *= 0.9f;                        // 刹车期间泄放积分
        return (angVelDeg >= 0.0f) ? 1.0f : -1.0f;     // 游戏舵量：+ 使正角速度减小
    }

    // ③ 积分环：只在中段累积（消除恒定偏置），末段快速泄放防过冲
    bool overSpeed = wToward > vStop + 0.5f;
    if (absError > 0.5f && !overSpeed) {
        s_err_integral += error * dt;
    } else {
        s_err_integral *= 0.97f;
    }
    float iLimit = vMax * 0.25f;
    if (s_err_integral > iLimit) s_err_integral = iLimit;
    if (s_err_integral < -iLimit) s_err_integral = -iLimit;
    vCmd += kIntegralGain * s_err_integral;

    // ④ 速度环（微分）＋角加速度阻尼
    float ev = vCmd - angVelDeg;
    float aFb = Clampf(angAccelDeg, -a * 3.0f, a * 3.0f);   // 限幅，防微分噪声
    float aCmd = kVelGain * ev - kAccelFeedback * aFb;

    // 舵量符号与游戏 GetTurnAxis 约定一致：axis = -a_cmd / a
    float axis = -aCmd / a;
    return Clampf(axis, -1.0f, 1.0f);
}

// ─────────────────────────────────────────────────────────────
// 角速度模式：直接控制角速度（重力转弯）
//   只做“速度环 + 积分 + 角加速度阻尼”，没有角度到位判定和刹车切换，
//   所以不会出现“转一下→刹车→再转一下”的左右摆动。
// ─────────────────────────────────────────────────────────────
static float ComputeRateAxis(float wDes, float w, float angAccelDeg, float a, float dt) {
    if (a < 0.05f) a = 0.05f;
    if (dt <= 0.0f || dt > 0.1f) dt = 0.02f;

    float ev = wDes - w;

    // 积分环：消除气动/重心带来的恒定角加速度偏差
    if (fabsf(ev) > 0.02f) {
        s_rate_integral += ev * dt;
    } else {
        s_rate_integral *= 0.98f;
    }
    // 积分项最多贡献 50% 舵量对应的角加速度
    float iTerm = kRateIntegral * s_rate_integral;
    float iLimit = a * 0.5f;
    if (iTerm > iLimit) { iTerm = iLimit; s_rate_integral = iLimit / kRateIntegral; }
    if (iTerm < -iLimit) { iTerm = -iLimit; s_rate_integral = -iLimit / kRateIntegral; }

    // 角加速度阻尼（二阶导），抑制速率过冲
    float aFb = Clampf(angAccelDeg, -a * 3.0f, a * 3.0f);
    float aCmd = kRateGain * ev + iTerm - kRateAccelFb * aFb;

    return Clampf(-aCmd / a, -1.0f, 1.0f);
}

// ────── 拦截游戏转向方法 ──────
// 每帧游戏都会调用 GetTurnAxis(torque, useStopRotation) 取舵量并施加力矩。
// 我们在 hook 里：
//   1) 非玩家火箭 / 未启用转向 → 原样调用原函数；
//   2) 玩家火箭且启用 → 读出当前角度、角速度、角加速度，算出自定义舵量返回。
// torque 在此用作“满舵可给的角加速度”的参考量，不直接施加给刚体。
// 返回值语义与游戏一致：+1/−1 是满舵，正负号决定角加速度方向（见 ComputeTurnAxis 末尾）。
static float hook_GetTurnAxis(void* self, float torque, bool useStopRotation) {
    if (!self || !IsPlayerRocket((Il2CppObject*)self)) {
        return orig_GetTurnAxis ? orig_GetTurnAxis(self, torque, useStopRotation) : 0.0f;
    }

    bool rocket_switched = (s_last_self != nullptr && self != s_last_self);

    if (rocket_switched) {
        s_active_elapsed = 0.0;
        s_last_tick_time = 0.0;
        s_err_integral = 0.0f;
        s_filtered_angAccel = 0.0f;
        s_prev_accel_time = 0.0;
        s_target_rate = 0.0f;
        s_target_rate_time = 0.0;
        s_settle_count = 0;
        s_rate_integral = 0.0f;
        s_locked.store(false);
    } else if (s_last_self == nullptr && (s_enabled.load() || s_locked.load())) {
        s_enabled.store(false);
        s_arrived.store(true);
        s_locked.store(false);
        s_prev_valid = false;
        s_filtered_angVel = 0.0f;
        s_err_integral = 0.0f;
        s_filtered_angAccel = 0.0f;
        s_prev_accel_time = 0.0;
        s_target_rate = 0.0f;
        s_target_rate_time = 0.0;
        s_settle_count = 0;
        s_rate_integral = 0.0f;
    }
    s_last_self = self;

    if (!s_enabled.load() && !s_locked.load()) {
        return orig_GetTurnAxis ? orig_GetTurnAxis(self, torque, useStopRotation) : 0.0f;
    }

    double now = GetCurrentTime();
    double dtRaw = (s_last_tick_time > 0.0) ? (now - s_last_tick_time) : 0.0;
    if (dtRaw > 0.0 && dtRaw < 0.1) s_active_elapsed += dtRaw;
    s_last_tick_time = now;
    float dtCtrl = (dtRaw > 0.005 && dtRaw < 0.1) ? (float)dtRaw : 0.02f;

    float current = ReadSFSRotation(self);
    float angVel = UpdateAngVelDiff(current, now, rocket_switched);
    float angAccel = UpdateAngAccel(angVel, now);
    float mass = ReadMass(self);

    s_current_rotation.store(current);
    s_angular_velocity.store(angVel);

    float target = s_target_rotation.load();
    float error = NormalizeAngle(target - current);
    float absError = fabsf(error);
    float absVel = fabsf(angVel);

    float accelDeg = (mass > 0.1f) ? (torque * 57.29578f / mass) : 0.1f;
    if (accelDeg < 0.1f) accelDeg = 0.1f;

    // ── 角速度模式（重力转弯）：直接跟踪角速度，跳过角度制动/锁定 ──
    if (s_rate_mode.load()) {
        s_active_elapsed = 0.0;
        s_arrived.store(false);
        return ComputeRateAxis(s_target_angvel.load(), angVel, angAccel, accelDeg, dtCtrl);
    }

    // 目标角速度前馈（目标停止变化超过 0.25s 后归零）
    float targetRate = s_target_rate;
    if (s_target_rate_time <= 0.0 || now - s_target_rate_time > 0.25) {
        targetRate = 0.0f;
        s_target_rate = 0.0f;
    }

    // ── 已锁定：小死区保持，偏移过大自动解锁 ──
    if (s_locked.load()) {
        if (absError > 0.15f) {
            s_locked.store(false);
            s_arrived.store(false);
            s_settle_count = 0;
        } else {
            s_active_elapsed = 0.0;
            if (absError < 0.005f && absVel < 0.02f) return 0.0f;
            return ComputeTurnAxis(error, angVel, angAccel, accelDeg, dtCtrl, targetRate);
        }
    }

    // ── 到位判定：连续 3 拍都足够小才锁定（防止瞬间穿过目标误判） ──
    if (absError < 0.05f && absVel < 0.12f) {
        s_settle_count++;
        if (s_settle_count >= 3) {
            s_settle_count = 0;
            s_locked.store(true);
            s_arrived.store(true);
            s_active_elapsed = 0.0;
            return ComputeTurnAxis(error, angVel, angAccel, accelDeg, dtCtrl, targetRate);
        }
    } else {
        s_settle_count = 0;
    }

    if (s_active_elapsed > kTimeoutSec) {
        s_enabled.store(false);
        s_arrived.store(true);
        s_locked.store(false);
        s_prev_valid = false;
        AddDebugLog("[AutoPilot] 转向超时");
        s_active_elapsed = 0.0;
        s_settle_count = 0;
        return orig_GetTurnAxis ? orig_GetTurnAxis(self, torque, useStopRotation) : 0.0f;
    }

    return ComputeTurnAxis(error, angVel, angAccel, accelDeg, dtCtrl, targetRate);
}

// ────── hook FixedUpdate（只用于跟踪“当前玩家火箭实例”） ──────
// 不改变物理，只在每一帧记录 s_last_self，并处理两种边界：
//   · 场景刚进入：清理上一局残留的转向状态；
//   · 分离后实例变化：重置积分/微分状态，但保留目标角度，让新一级继续朝同一方向转。
static void hook_RocketFixedUpdate(void* self) {
    if (!self) {
        if (orig_RocketFixedUpdate) orig_RocketFixedUpdate(self);
        return;
    }

    if (!IsPlayerRocket((Il2CppObject*)self)) {
        if (orig_RocketFixedUpdate) orig_RocketFixedUpdate(self);
        return;
    }

    if (s_last_self == nullptr && (s_enabled.load() || s_locked.load())) {
        s_enabled.store(false);
        s_arrived.store(true);
        s_locked.store(false);
        s_prev_valid = false;
        s_filtered_angVel = 0.0f;
    }

    if (s_last_self != nullptr && self != s_last_self) {
        s_active_elapsed = 0.0;
        s_last_tick_time = 0.0;
        s_err_integral = 0.0f;
        s_filtered_angAccel = 0.0f;
        s_prev_accel_time = 0.0;
        s_settle_count = 0;
        s_rate_integral = 0.0f;
        s_prev_valid = false;
        s_filtered_angVel = 0.0f;
    }
    s_last_self = self;

    if (orig_RocketFixedUpdate) orig_RocketFixedUpdate(self);
}

// ────── 初始化：找类/字段/方法并挂 DobbyHook ──────
// 初始化失败只保留一条错误日志；版本敏感名称统一在 ObfuscatedNames.h 维护。
// DobbyHook 的目标地址取 *(void**)method：il2cpp 的 MethodInfo* 首字是指向
// 编译后 native 代码的指针，直接把 MethodInfo* 传给 DobbyHook 会挂错位置。
void AutoPilot_Init() {
    if (s_inited) return;
    if (!il2cpp_ready) return;

    s_rocketCls = FindClassByNameAcrossAssemblies(OBF_Rocket);
    if (!s_rocketCls) { AddDebugLog("[AutoPilot] Rocket 类未找到"); return; }

    f_rk_rb2d = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_RB2D);
    m_getSFSRotation = il2cpp_class_get_method_from_name(s_rocketCls, OBF_METHOD_GET_SFS_ROTATION, 0);
    // 2 参数版就是游戏的 GetTurnAxis(torque, useStopRotation)；这个名字被混淆过，
    // 版本更新后若变成 0 指针，需要重新从 il2cpp 导出里搜同名方法。
    m_getTurnAxis = il2cpp_class_get_method_from_name(s_rocketCls, OBF_Rocket_GetTurnAxis, 2);

    Il2CppClass* rb2dCls = FindClassByNameAcrossAssemblies(OBF_Type_Rigidbody2D);
    if (rb2dCls) m_getMass = il2cpp_class_get_method_from_name(rb2dCls, OBF_METHOD_GET_MASS, 0);

    bool ok = f_rk_rb2d && m_getSFSRotation && m_getTurnAxis && m_getMass;
    if (!ok) {
        AddDebugLog("[AutoPilot] 初始化失败");
        return;
    }

    if (!s_hooked_update) {
        MethodInfo* m = il2cpp_class_get_method_from_name(s_rocketCls, OBF_METHOD_FIXED_UPDATE, 0);
        if (m) {
            void* ptr = *(void**)m;
            if (ptr && (uintptr_t)ptr >= 0x1000) {
                DobbyHook(ptr, (void*)hook_RocketFixedUpdate, (void**)&orig_RocketFixedUpdate);
                s_hooked_update = true;
            }
        }
    }

    if (!s_hooked_turnaxis) {
        void* ptr = *(void**)m_getTurnAxis;
        if (ptr && (uintptr_t)ptr >= 0x1000) {
            DobbyHook(ptr, (void*)hook_GetTurnAxis, (void**)&orig_GetTurnAxis);
            s_hooked_turnaxis = true;
        }
    }

    s_inited = true;
}

// ─────────────────────────────────────────────────────────────
// 对外接口
// ─────────────────────────────────────────────────────────────
// 设置角度目标。两个细节：
//   1) 目标变化率作为角速度前馈（s_target_rate）：重力转弯每帧微调目标时，
//      控制器能提前知道目标在往哪走，而不是等误差累积后再追；
//   2) 小幅连续变化（<2°）只更新目标、保留积分/角速度状态；
//      大幅变化或首次启动才完整重置控制器，避免每帧重置导致抖振。
void AutoPilot_SetTargetRotation(float degrees) {
    if (!s_inited) return;
    degrees = NormalizeAngle(degrees);

    // 退出角速度模式，回到角度模式
    s_rate_mode.store(false);
    s_rate_integral = 0.0f;

    float oldTarget = s_target_rotation.load();
    float delta = NormalizeAngle(degrees - oldTarget);
    float absDelta = fabsf(delta);

    double now = GetCurrentTime();
    bool wasActive = s_enabled.load() && !s_arrived.load();
    bool wasLocked = s_locked.load();

    // 目标变化率（重力转弯每帧微调目标时，作为速度前馈）
    if (s_target_rate_time > 0.0) {
        double dt = now - s_target_rate_time;
        if (dt > 0.002 && dt < 0.5) {
            float raw = delta / (float)dt;
            if (raw > 60.0f) raw = 60.0f;
            if (raw < -60.0f) raw = -60.0f;
            s_target_rate = s_target_rate * 0.7f + raw * 0.3f;
        }
    }
    s_target_rate_time = now;
    s_target_rotation.store(degrees);

    if (absDelta < 0.02f) {
        // ★ 目标每帧几乎不变（顺行/切线跟踪）时不能一律直接返回：
        //   如果控制器此前已判定“到位”(s_arrived) 或被“转向超时”关闭，
        //   这里会永远拉不起来，表现就是飞船停在原地不转、怎么等都转不到位。
        float err = NormalizeAngle(degrees - AutoPilot_GetCurrentRotation());
        if (fabsf(err) > 2.0f) {
            s_arrived.store(false);
            s_locked.store(false);
            if (!s_enabled.load()) {
                s_enabled.store(true);
                s_active_elapsed = 0.0;
                s_last_tick_time = 0.0;
            }
        }
        return;
    }

    // ★ 小幅连续变化（重力转弯/顺行跟踪）：保留积分、角速度、角加速度状态，
    //   只更新目标。以前这里每帧重置，导致微分项归零、控制抖振、精度变差。
    if ((wasActive || wasLocked) && absDelta < 2.0f) {
        s_arrived.store(false);
        s_active_elapsed = 0.0;   // 连续移动的目标不触发“转向超时”
        s_last_tick_time = 0.0;
        if (wasLocked) {
            // ★ 解锁判据必须看“当前实际偏差”，不能只看目标变化量。
            //   圆化/切线跟踪这类目标每帧只变 0.002°，absDelta 永远 < 0.05，
            //   结果飞机被永久锁在原地（只做死区微调，2 秒漂 0.1°），
            //   而目标已经漂走几十度，表现为“怎么等都转不到位”。
            float curErr = NormalizeAngle(degrees - AutoPilot_GetCurrentRotation());
            if (absDelta > 0.05f || fabsf(curErr) > 3.0f) {
                s_locked.store(false);
                s_settle_count = 0;
            }
        }
        return;
    }

    // 首次启动或大幅改变目标：完整重置控制器
    s_arrived.store(false);
    s_enabled.store(true);
    s_locked.store(false);
    s_active_elapsed = 0.0;
    s_last_tick_time = 0.0;
    s_err_integral = 0.0f;
    s_filtered_angAccel = 0.0f;
    s_prev_accel_time = 0.0;
    s_settle_count = 0;
    s_target_rate = 0.0f;
    s_target_rate_time = 0.0;
}

// 清除目标：解除启用与锁定，同时复位全部控制器状态。
// 下一次 SetTargetRotation 会从“干净状态”重新开始，避免上一次的积分残留造成抖动。
void AutoPilot_ClearTarget() {
    s_enabled.store(false);
    s_arrived.store(true);
    s_locked.store(false);
    s_rate_mode.store(false);
    s_rate_integral = 0.0f;
    s_target_angvel.store(0.0f);
    s_active_elapsed = 0.0;
    s_last_tick_time = 0.0;
    s_err_integral = 0.0f;
    s_filtered_angAccel = 0.0f;
    s_prev_accel_time = 0.0;
    s_target_rate = 0.0f;
    s_target_rate_time = 0.0;
    s_settle_count = 0;
    s_prev_valid = false;
    s_filtered_angVel = 0.0f;
}

bool  AutoPilot_IsActive()          { return s_enabled.load() || s_locked.load(); }
bool  AutoPilot_IsRateMode()        { return s_rate_mode.load(); }

// 角速度模式：给一个目标 dθ/dt，控制器只跟踪速度，不做“角度到位”判断。
// referenceAngle 仅用于 HUD 显示和误差统计，不参与控制。
// 第一次进入该模式时清空积分/角加速度状态，避免从角度模式切换过来时带着旧积分。
void AutoPilot_SetRateTarget(float degPerSec, float referenceAngle) {
    if (!s_inited) return;

    // 首次进入角速度模式时清空积分/微分状态
    if (!s_rate_mode.load()) {
        s_rate_integral = 0.0f;
        s_filtered_angAccel = 0.0f;
        s_prev_accel_time = 0.0;
        s_settle_count = 0;
        s_err_integral = 0.0f;
    }

    s_rate_mode.store(true);
    s_target_angvel.store(degPerSec);
    s_target_rotation.store(NormalizeAngle(referenceAngle));  // 仅用于显示/误差
    s_enabled.store(true);
    s_arrived.store(false);
    s_locked.store(false);
    s_active_elapsed = 0.0;   // 角速度模式不做转向超时
}

bool  AutoPilot_HasArrived()        { return s_arrived.load(); }
bool  AutoPilot_IsLocked()          { return s_locked.load(); }
float AutoPilot_GetTargetRotation() { return s_target_rotation.load(); }
float AutoPilot_GetCurrentRotation(){ return s_current_rotation.load(); }
float AutoPilot_GetAngularVelocity(){ return s_angular_velocity.load(); }
float AutoPilot_GetAccelPerUnit()   { return 0.0f; }

// 实时姿态误差（用 Rocket.GetRotation，不用 g_flightData）
//   返回 target - current 归一化到 -180~180
//   0 附近 = 已对齐；正值 = 需要往负方向转；负值 = 需要往正方向转
float AutoPilot_GetCurrentError() {
    if (!s_inited) return 0.0f;
    if (!s_last_self || !IsUnityObjAlive((Il2CppObject*)s_last_self)) return 0.0f;
    float cur = ReadSFSRotation(s_last_self);
    float target = s_target_rotation.load();
    float err = target - cur;
    while (err > 180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;
    return err;
}

void AutoPilot_SetGains(float kp, float kd) {
    (void)kp;
    (void)kd;
}