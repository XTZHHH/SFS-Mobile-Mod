// =============================================================================
// AutoLaunch.cpp —— 自动入轨状态机
//
// 作用：从点火发射开始，全自动把火箭送到目标圆轨道，完整流程是
//       IDLE → 垂直上升 → 重力转弯 → 维持远地点（滑行）→ 准备点火
//            → 圆化点火 → COMPLETE / ABORT。
//
// 在整体流程中的位置：
//   · 入口：MenuAutoControl.cpp 的“开始自动入轨”按钮调用 AutoLaunch_Start()；
//   · 每帧：主循环调用 AutoLaunch_Tick() 推进状态机；
//   · 出口：本文件不直接改游戏内存，而是设置三个“意图”变量/接口——
//       g_auto_throttle_target / g_auto_enabled   → AutoControl.cpp 写游戏油门与分级
//       AutoPilot_SetTargetRotation / SetRateTarget → AutoPilot.cpp 写游戏转向
//       Timewarp_SetRailsSpeedEx                  → TimewarpControl.cpp 写游戏时间倍率
//   因此本文件可以理解为“任务规划层”，真正的执行由下面三个模块完成。
//
// 状态转移与判定：
//   VERTICAL_ASCENT  高度 >= s_startTurnAlt
//   GRAVITY_TURN     远地点 >= 目标×微调比例 且 高度 >= 目标×0.8，或俯仰程序走完
//   ORBIT_INSERTION  距远地点 <= ComputeIgniteLeadNow() 时点火
//   PRE_ALIGN        距远地点 <= 15 s 时进入，专门等姿态对准后点火
//   CIRCULARIZATION  速度闭环（当前半径圆轨道速度）或轨道接近正圆时熄火
//
// 常见坑（改代码前务必先看）：
//   1) dvStageValues[8] 的索引 0 是“当前/最底级”，分级后整个数组前移；
//      任何缓存了级号的逻辑都必须在分级后重新读取（见 TickCircularization）。
//   2) RAILS 时间加速会停掉物理模拟，必须在点火前先退出加速，否则会整段
//      “跳过”点火窗口（见 TickMaintainApo 里的 warpStopTApo）。
//   3) 圆化熄火必须用速度闭环而不是固定时长，否则越过远地点后会提前熄火、
//      造成近地点偏低。
//   4) 所有“中止”都必须经过 SetError()，日志里搜 ABORT 才能还原失败原因。
// =============================================================================
#include "AutoLaunch.h"
#include "Common.h"
#include "Log.h"
#include "AutoPilot.h"
#include "AutoControl.h"
#include "BurnPlanning.h"
#include "AutoTransfer.h"
#include "TimewarpControl.h"
#include "ObfuscatedNames.h"
#include <cmath>
#include <atomic>
#include <cstdio>
#include <cstring>
#include <algorithm>

extern std::atomic<bool>  g_auto_enabled;
extern std::atomic<bool>  g_auto_staging_enabled;
extern std::atomic<float> g_auto_throttle_target;
extern bool IsUnityObjAlive(Il2CppObject* obj);

// ────── 全局参数与运行时状态 ──────
// 本模块是单实例的：下面这些 static 变量就是同一发火箭的“任务状态”。
// 约定单位：长度 m、速度 m/s、角度 °、时间 s、加速度 m/s²。
// 写入方是 UI（同一线程的 AutoLaunch_SetXxx），读取方是 AutoLaunch_Tick，
// 因此不需要原子操作。
static const double kPi = 3.14159265358979323846;

static AutoLaunchPhase s_phase = AutoLaunchPhase::IDLE;
static char s_lastError[128] = "";

// 目标轨道高度：圆化后要稳定停留的圆轨道半径所对应的高度。
static float s_targetAltitude = 50000.0f;
// 开始重力转弯的高度：太低会在大气里大攻角，太高浪费垂直段燃料。
static float s_startTurnAlt   = 1000.0f;
// 俯仰程序曲率指数 k：pitch = 90°·t^k。k<1 前段转得快、k>1 前段更竖直。
static float s_turnCurveK     = 0.5f;
static float s_maxTurnRate    = 8.0f;   // 重力转弯最大角速度（°/s，真空）
// 主推进段期望的推重比：油门按 目标TWR/当前最大TWR 反算，略大于 1 才可持续爬升。
static float s_targetTWR      = 1.4f;
// 发射方向：+1 向东（顺地球自转，节省 Δv），-1 向西。只影响俯仰角符号。
static int   s_launchDir      = 1;
static float s_burnLeadTime   = 15.0f;
static float s_maxLeadTime    = 25.0f;   // 最大提前点火/加速时间（玩家可调）
static bool  s_autoWarp       = true;

// ★ 新增微调参数
static float s_micro_apo_ratio = 0.90f;  // 对应 90%
static float s_micro_twr       = 0.50f;  // 微调推重比

static double s_startTime      = 0.0;
static double s_phaseStartTime = 0.0;
static float  s_maxApoapsis    = 0.0f;
static int    s_lastWarpSpeed  = 1;

static double s_circStartTime = 0.0;
static double s_circHardDeadline = 0.0;   // 圆化绝对截止时刻（分级后动态延长）
static int    s_circStageCountAtStart = 0;

static bool   s_burnPlanReady = false;
static float  s_burnDV        = 0.0f;
static float  s_burnTime      = 0.0f;
static double s_burnVCirc     = 0.0;    // 圆化目标速度（HUD 剩余 Δv 用）
static float  s_burnRotation  = 0.0f;
static double s_apoAngleRad   = 0.0;
static double s_hSign         = 1.0;
static double s_lastPlanAttempt = 0.0;

static float  s_altTol        = 100.0f;

static float  s_circVStart      = 0.0f;

static double s_complete_timer = 0.0;
static double s_abort_timer    = 0.0;

// ────── 硬性边界与阶段阈值 ──────
// 目标高度限制在 10 km ~ 1000 km：低于 10 km 大气阻力过大，高于 1000 km
// 多数火箭 Δv 不够。全局 900 s 超时是状态机的兜底，防止任何阶段卡死后永远挂住。
// kCoastTApo=15 s：距远地点不足 15 s 就从“维持”切到“准备点火”，给姿态调整留时间。
// kWarpAlignThreshold=0.1°：时间加速要求姿态误差小于该值，否则加速期间姿态漂移
// 会让圆化点火烧偏；kAlignThresholdBurn=3° 则是真正点火瞬间允许的姿态误差。
static const float kMinTargetAlt = 10000.0f;
static const float kMaxTargetAlt = 1000000.0f;
static const double kGlobalTimeoutSec = 900.0;

static const float kAlignThresholdBurn = 3.0f;
static const float kCoastTApo          = 15.0f;
static const float kWarpAlignThreshold = 0.1f;

// ────── 通用工具（角度归一化、日志、中止出口） ──────
// 游戏里的 rotation 与速度角都以“水平向东 = 0°、逆时针为正”定义，
// 而 AutoPilot 的目标角度用“竖直向上 = 90°”的同一套世界角，所以：
//   rotation = 90° − velocityAngle
// 例如速度纯水平（velocityAngle=0°）时火箭应水平，rotation=90°。
static float VelAngleToRotation(float velAngle) {
    float r = 90.0f - velAngle;
    while (r > 180.0f) r -= 360.0f;
    while (r < -180.0f) r += 360.0f;
    return r;
}

// 所有“中止”都从这里出口：日志里搜 ABORT 就能快速定位失败原因。
static void SetError(const char* msg) {
    snprintf(s_lastError, sizeof(s_lastError), "%s", msg);
    AddDebugLog("[AutoLaunch] ABORT: %s", msg);
}

// 阶段切换是排查入轨流程的主线索：日志里按时间顺序看 -> 阶段 就能还原整个流程。
static void EnterPhase(AutoLaunchPhase p) {
    s_phase = p;
    s_phaseStartTime = GetCurrentTime();
    AddDebugLog("[AutoLaunch] -> %s", AutoLaunch_GetPhaseName(p));
}

static float Clampf(float v, float lo, float hi) {
    return v < lo ? lo : (v > hi ? hi : v);
}

static float NormalizeAngle(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

static void StopWarp() {
    if (s_lastWarpSpeed > 1) { s_lastWarpSpeed = 1; Timewarp_Stop(); }
}

// 燃烧加速度、分级质量比积分和跨级燃烧时间统一由 BurnPlanning 提供。

// ────── 油门策略 ──────
// 主推进段：希望实际推重比等于 s_targetTWR，故 油门 = 目标TWR / 当前最大TWR。
// 结果钳制在 [0,1]；TWR 数据无效或仍在地面时返回 -1，由调用方按满油门兜底。
// 为什么用 TWR 闭环而不是恒推满：超过目标 TWR 只会浪费燃料并加大气动载荷。
static float ComputeMainThrottle() {
    if (!g_flightData.twrValid || g_flightData.twrOnGround) return -1.0f;
    
    float maxTWR = g_flightData.maxTWR;
    if (maxTWR < 0.1f) return -1.0f;
    
    return Clampf(s_targetTWR / maxTWR, 0.0f, 1.0f);
}

// 微调段：远地点已接近目标，改用较小的 s_micro_twr（默认 0.5）慢慢爬，
// 避免一冲就过冲。apo 达到目标直接断油（返回 0）。
// 最低保留 5% 油门，防止发动机节流阀死区/重启导致“再也加不上推力”。
static float ComputeMicroAdjustThrottle() {
    float apo = g_flightData.apoapsisHeight;
    if (std::isfinite(apo) && apo >= s_targetAltitude) {
        return 0.0f; // 100% 达标即断油
    }
    
    float maxTWR = g_flightData.maxTWR;
    if (maxTWR > 0.1f) {
        float thr = s_micro_twr / maxTWR;
        return Clampf(thr, 0.05f, 1.0f); // 最低保留 5% 防止死锁
    }
    return 1.0f;
}

// ────── 圆化计划：从二体轨道根数求点火方向 / 所需 Δv / 燃烧时长 ──────
// 全部基于平面二体、忽略摄动与行星自转。输入来自 g_flightData：
//   GM      = planetMass（游戏该字段就是 μ = G·M，单位 m³/s²）
//   r       = planetRadius + altitude            当前半径
//   r_apo   = planetRadius + apoapsisHeight      远地点半径
// 计算步骤：
//   1) 由“距角 longitude + 速度角 velocityAngle”还原惯性系位置 (rx,ry) 与速度 (vx,vy)。
//      游戏是 2D 平面：rotation/velocityAngle 的 0° 都是水平向东、90° 竖直向上。
//   2) 角动量 h = rx·vy − ry·vx（标量，符号表示绕行方向）；
//      偏心率向量 e = ((v²−μ/r)·r − (r·v)·v)/μ，其方向指向近地点，反向即远地点方向。
//   3) 远地点速度由角动量守恒得 v_apo = |h|/r_apo；远地点圆轨道速度 v_circ = sqrt(μ/r_apo)。
//      两者之差 Δv = v_circ − v_apo 就是圆化必须补的速度（最小能量、切向点火）。
//   4) 燃烧时长交给 BurnPlanning_EstimateBurnTime() 按分级火箭方程精确积分。
//   5) 点火朝向 = 远地点方向 + 绕行方向 90°（沿速度切线）；再归一化到 -180~180。
// 返回 false 表示数据还不满足规划条件（高度太低、远地点未到目标等），调用方 2 s 后重试。
static bool ComputeBurnPlanOnce() {
    double GM = g_flightData.planetMass;
    double planetR = g_flightData.planetRadius;
    double alt = g_flightData.altitude;
    double apoAlt = g_flightData.apoapsisHeight;

    if (GM <= 0.001 || planetR <= 0.0) return false;
    if (!std::isfinite(apoAlt) || apoAlt <= 0.0) return false;
    if (alt < 5000.0) return false;
    if (apoAlt < (double)s_targetAltitude) return false;

    double r = planetR + alt;
    double r_apo = planetR + apoAlt;

    double lonDeg = g_flightData.longitude;
    if (!std::isfinite(lonDeg)) return false;
    double theta = lonDeg * kPi / 180.0;
    double rx = r * std::cos(theta);
    double ry = r * std::sin(theta);

    double speed = g_flightData.speed;
    double vAng  = g_flightData.velocityAngle;
    if (!std::isfinite(speed) || !std::isfinite(vAng) || speed < 50.0) return false;

    double worldAngleV = (90.0 - vAng) * kPi / 180.0;
    double vx = speed * std::cos(worldAngleV);
    double vy = speed * std::sin(worldAngleV);

    double v2 = vx * vx + vy * vy;
    // 角动量（2D 标量）。|h| 为 0 说明处于纯径向运动，无法定义远地点，直接放弃规划。
    double h = rx * vy - ry * vx;
    if (std::abs(h) < 1.0) return false;

    double rv_dot = rx * vx + ry * vy;

    // 偏心率向量：e_vec = ((v²−μ/r)·r_vec − (r·v)·v_vec)/μ
    // 其模长即偏心率 e；方向从焦点指向近地点，因此 e_vec 反向就是远地点方向。
    double factor = v2 - GM / r;
    double ex = (factor * rx - rv_dot * vx) / GM;
    double ey = (factor * ry - rv_dot * vy) / GM;
    double e_mag = std::sqrt(ex * ex + ey * ey);

    double theta_apo;
    if (e_mag < 0.001) {
        theta_apo = theta;
    } else {
        double theta_pe = std::atan2(ey, ex);
        theta_apo = theta_pe + kPi;
    }
    s_apoAngleRad = theta_apo;
    s_hSign = (h > 0) ? 1.0 : -1.0;

    // 远地点处：角动量守恒给出 v_apo = |h|/r_apo；圆轨道速度 v_circ = sqrt(μ/r_apo)。
    // 圆化的本质就是把切向速度从 v_apo 抬到 v_circ，所需 Δv 即两者之差。
    double v_apo      = std::abs(h) / r_apo;
    double v_circ_apo = std::sqrt(GM / r_apo);
    s_burnVCirc = v_circ_apo;
    double dv = v_circ_apo - v_apo;
    if (dv < 0.0) dv = 0.0;
    if (dv < 1.0) dv = 1.0;   // 至少给 1 m/s，避免浮点噪声导致“零时长”

    s_burnDV = (float)dv;

    float accelEst = BurnPlanning_EstimateAccel(g_flightData);

    // ★ 按分级累加真实燃烧时间（第 1 级燃料不足时会自动把剩余 Δv 算到第 2 级）
    double burnTime = (double)BurnPlanning_EstimateBurnTime(g_flightData, dv, accelEst);
    if (!std::isfinite(burnTime) || burnTime < 3.0)  burnTime = 3.0;
    if (burnTime > 900.0)                            burnTime = 900.0;
    s_burnTime = (float)burnTime;

    // 点火方向：沿远地点处的速度切线 = 远地点方向再转 90°。
    // s_hSign 是绕行方向（h>0 逆时针），决定 +90° 还是 −90°，避免顺行/逆行烧反。
    double wv_apo     = s_apoAngleRad + s_hSign * kPi / 2.0;
    double wv_apo_deg = wv_apo * 180.0 / kPi;
    double rotDeg     = wv_apo_deg;
    while (rotDeg > 180.0)  rotDeg -= 360.0;
    while (rotDeg < -180.0) rotDeg += 360.0;
    s_burnRotation = (float)rotDeg;

    return true;
}

// ★ 点火提前量：让 Δv 冲量的中点对准远地点（KSP/MechJeb 思路 + 火箭方程精确求解）
static double ComputeIgniteLeadNow() {
    double tBurn = (double)s_burnTime;
    if (tBurn <= 0.01) return 0.3;

    // 推进剂越烧越轻、后段加速度更大：同样一半时间里，后半段给出的 Δv 更多。
    // 所以“提前 tBurn/2”并不对称，正确做法是求「烧掉计划 Δv 的一半需要多久」，
    // 该时间由火箭方程积分精确给出（含跨级），记为 t_half：
    //     单级 t(x) = T·(1 − e^(−x·ln r)) / (1 − 1/r)，x = 0.5
    // 例：质量比 r=1.667 时 t_half = 0.564·T，而不是 0.5·T。
    double lead = tBurn * 0.5;   // 数据不足时的兜底
    if (s_burnDV > 1.0f) {
        double halfTime = (double)BurnPlanning_EstimateBurnTime(g_flightData, (double)s_burnDV * 0.5,
                                                       BurnPlanning_EstimateAccel(g_flightData));
        if (std::isfinite(halfTime) && halfTime > 0.05 && halfTime < tBurn * 1.5) {
            lead = halfTime;
        }
    }

    // 圆化已经发生在目标高度，提前量上限至少放宽到 60s；
    // 玩家把 s_maxLeadTime 调得更大时仍以其为准（超低推重比场景）。
    double cap = (double)s_maxLeadTime;
    if (cap < 60.0) cap = 60.0;
    if (lead > cap) lead = cap;

    // 推力建立 + 帧延迟补偿
    return lead + 0.5;
}

// ★ 统一进入圆化点火：初始化计时与动态截止时间
static void EnterCircularizationBurn() {
    s_circStartTime = GetCurrentTime();
    s_circVStart = std::fabs(g_flightData.horizontalSpeed);
    s_circStageCountAtStart = g_flightData.dvStageCount;
    // 初始按计划总时长放宽；分级后 TickCircularization 还会继续延长
    s_circHardDeadline = s_circStartTime + std::max(20.0, (double)s_burnTime * 2.0 + 15.0);
    EnterPhase(AutoLaunchPhase::CIRCULARIZATION_BURN);
}

static void ApplyBurnOrPrograde() {
    if (s_burnPlanReady) {
        AutoPilot_SetTargetRotation(s_burnRotation);
    } else {
        float velAngle = g_flightData.velocityAngle;
        AutoPilot_SetTargetRotation(VelAngleToRotation(velAngle));
    }
}

// ────── 各阶段 Tick：每个函数对应 AutoLaunchPhase 的一个状态 ──────
// 垂直上升：保持 90°（正上方）爬升，直到 s_startTurnAlt 才开始转弯。
// 先竖直穿过最稠密的大气可避免大攻角，减少气动载荷和横向阻力损失。
static void TickVerticalAscent() {
    AutoPilot_SetTargetRotation(90.0f);
    float twr = ComputeMainThrottle();
    g_auto_throttle_target.store(twr >= 0.0f ? twr : 1.0f);

    float alt = g_flightData.altitude;
    if (alt < -100.0f) { SetError("撞地"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return; }
    if (alt >= s_startTurnAlt) EnterPhase(AutoLaunchPhase::GRAVITY_TURN);
}

// 重力转弯：俯仰角按高度走程序 pitch = 90°·t^k，t = (高度−起始)/(0.9·目标−起始)。
// 这里不用“给一个角度目标让它转”的常规姿态控制，而是解析求出该程序所需角速度 wProgram
// 并交给 AutoPilot 的角速度模式，避免“转→刹→再转”的锯齿摆动。
// 低空按空气密度压低最大角速度（wCap），防止稠密大气里大攻角。
static void TickGravityTurn() {
    float alt = g_flightData.altitude;
    float apo = g_flightData.apoapsisHeight;

    float turnEndAlt = s_targetAltitude * 0.9f;
    float t = (alt - s_startTurnAlt) / (turnEndAlt - s_startTurnAlt);
    t = Clampf(t, 0.0f, 1.0f);
    float pitch = 90.0f * std::pow(t, s_turnCurveK);
    float targetAngle = NormalizeAngle(90.0f - pitch * (float)s_launchDir);

    // ── 用微积分直接求当前合适的角速度，跳过“角度目标 + 刹车”逻辑 ──
    //   俯仰程序：pitch(t) = 90 * t^k，t 由高度决定
    //   dpitch/dt = 90*k*t^(k-1) * (dAlt/dt) / (turnEndAlt - startTurnAlt)
    //   targetAngle = 90 - pitch*dir  ⇒  d(targetAngle)/dt = -dir * dpitch/dt
    float wProgram = 0.0f;
    if (alt > s_startTurnAlt && t < 0.999f) {
        float tSafe = fmaxf(t, 1e-3f);
        float dpitch_dAlt = 90.0f * s_turnCurveK
                            * std::pow(tSafe, s_turnCurveK - 1.0f)
                            / (turnEndAlt - s_startTurnAlt);
        wProgram = -dpitch_dAlt * g_flightData.verticalSpeed * (float)s_launchDir;
    }

    // 角度修正（前馈 + 比例）：只修正累积漂移，不再驱动“加速-刹车”循环
    float angleErr = NormalizeAngle(targetAngle - AutoPilot_GetCurrentRotation());
    float wDes = wProgram + 0.20f * angleErr;

    // 空气密度限制：低空稠密 → 限制偏航角速度，避免大攻角与气动载荷
    float rhoRatio = 0.0f;
    if (g_flightData.seaLevelDensity > 1e-9) {
        rhoRatio = (float)(g_flightData.currentDensity / g_flightData.seaLevelDensity);
    }
    rhoRatio = Clampf(rhoRatio, 0.0f, 1.0f);
    float wCap = s_maxTurnRate * (0.30f + 0.70f * (1.0f - rhoRatio));  // 低空自动降低
    wDes = Clampf(wDes, -wCap, wCap);

    AutoPilot_SetRateTarget(wDes, targetAngle);

    float apoRatio = std::isfinite(apo) ? (apo / s_targetAltitude) : 0.0f;
    float throttle;
    
    // 达到微调比例后，使用微调推重比
    if (apoRatio >= s_micro_apo_ratio) {
        throttle = ComputeMicroAdjustThrottle();
    } else {
        float twrThrottle = ComputeMainThrottle();
        throttle = (twrThrottle < 0.0f) ? 1.0f : twrThrottle;
    }
    g_auto_throttle_target.store(throttle);

    if (apo > s_maxApoapsis) s_maxApoapsis = apo;

    if (alt < s_startTurnAlt * 0.5f && s_phaseStartTime > 0) {
        double elapsed = GetCurrentTime() - s_phaseStartTime;
        if (elapsed > 5.0 && alt < s_startTurnAlt * 0.5f) {
            SetError("转弯中高度异常下降");
            s_phase = AutoLaunchPhase::ABORT;
            s_abort_timer = 0.0;
            return;
        }
    }


    bool apoHigh = std::isfinite(apo) && apo >= s_targetAltitude * s_micro_apo_ratio;
    bool altHigh = alt >= s_targetAltitude * 0.8f;
    bool pitchDone = (pitch >= 89.0f) && (t >= 0.98f);

    if ((apoHigh && altHigh) || pitchDone) {
        EnterPhase(AutoLaunchPhase::ORBIT_INSERTION);
    }
}

// 维持远地点（滑行段）：主发动机关机，用小油门维持远地点不掉；
// 同时在这里完成三件事：
//   1) 规划圆化点火（ComputeBurnPlanOnce），数据不足时每 2 s 重试一次；
//   2) 自动时间加速，但在距点火点仍有余量时就必须退出 RAILS；
//   3) 若滑行已到点火时刻，直接进入圆化点火。
// 注意：RAILS 加速时物理是停的，所以“退出加速”必须早于点火，而不是到点才退。
static void TickMaintainApo() {
    float alt = g_flightData.altitude;

    // 圆化计划（s_burnTime / s_burnDV）在 ComputeBurnPlanOnce 算好后即冻结，
    // 这里不再临近点火时重算，保证 HUD 上的总量从点火到熄火保持不变。

    if (!s_burnPlanReady) {
        double now = GetCurrentTime();
        if (s_lastPlanAttempt == 0.0 || now - s_lastPlanAttempt > 2.0) {
            s_lastPlanAttempt = now;
            if (ComputeBurnPlanOnce()) {
                s_burnPlanReady = true;
            }
        }
    }

    ApplyBurnOrPrograde();

    float throttle = ComputeMicroAdjustThrottle();
    g_auto_throttle_target.store(throttle);

    float tApo = g_flightData.timeToApoapsis;
    float alignErr = std::fabs(AutoPilot_GetCurrentError());
    bool attitudeOk = AutoPilot_IsLocked() || (alignErr < kWarpAlignThreshold);

    if (s_autoWarp && s_burnPlanReady && attitudeOk && std::isfinite(tApo) && throttle < 0.01f) {
        // 提前量已包含半个燃烧时长，时间加速必须在点火前 “准备时间” 停下
        double warpStopTApo = ComputeIgniteLeadNow() + (double)s_burnLeadTime;

        if (tApo > warpStopTApo + 1.0) {
            int wantSpeed;
            if (tApo > warpStopTApo * 3.0) wantSpeed = 10;
            else if (tApo > warpStopTApo * 2.0) wantSpeed = 8;
            else wantSpeed = 5;

            if (wantSpeed != s_lastWarpSpeed) {
                s_lastWarpSpeed = wantSpeed;
                Timewarp_SetRailsSpeedEx(wantSpeed, false);
            }
        } else if (s_lastWarpSpeed > 1) {
            StopWarp();
        }
    } else if (s_lastWarpSpeed > 1) {
        StopWarp();
    }

    double igniteLead = ComputeIgniteLeadNow();
    bool altOkForIgnite = (g_flightData.altitude > s_targetAltitude * 0.85f);
    if (s_burnPlanReady && std::isfinite(tApo) && (double)tApo <= igniteLead && altOkForIgnite) {
        StopWarp();
        EnterCircularizationBurn();
        return;
    }

    if (std::isfinite(tApo) && tApo >= 0.0f && tApo <= kCoastTApo) {
        StopWarp();
        g_auto_throttle_target.store(0.0f);
        EnterPhase(AutoLaunchPhase::PRE_ALIGN);
        return;
    }

    if (alt < 0.0f) {
        SetError("维持中撞地"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return;
    }
}

// 准备点火：已经滑行到远地点附近（<=15 s），关油门专门对准点火方向。
// 与“维持”不同，这里不再加速，并且把“姿态误差 < 3° 且时间差不多”作为放行条件；
// tApo < −10 s 时即使没对准也强制点火，避免错过远地点后越拖越糟。
static void TickPreAlign() {
    g_auto_throttle_target.store(0.0f);

    float tApo = g_flightData.timeToApoapsis;

    ApplyBurnOrPrograde();

    float alignErr = std::fabs(AutoPilot_GetCurrentError());
    bool aligned = (alignErr < kAlignThresholdBurn);


    double igniteLead = ComputeIgniteLeadNow();
    bool altOkForIgnite = (g_flightData.altitude > s_targetAltitude * 0.85f);
    if (s_burnPlanReady && std::isfinite(tApo) && (double)tApo <= igniteLead && altOkForIgnite) {
        EnterCircularizationBurn();
        return;
    }

    bool timeReady = std::isfinite(tApo) && tApo <= 3.0f;
    bool forceIgnite = std::isfinite(tApo) && tApo < -10.0f;

    if ((timeReady && aligned && altOkForIgnite) || forceIgnite) {
        EnterCircularizationBurn();
        return;
    }

    if (g_flightData.altitude < s_targetAltitude * 0.4f) {
        SetError("准备点火中高度过低"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return;
    }
}

// 圆化点火：沿速度切线加速，把远地点速度抬到圆轨道速度（见 ComputeBurnPlanOnce 的 Δv）。
// 熄火必须用速度闭环，而不是“烧完计划时长”：
//   · 目标速度取 sqrt(μ/r)：目标高度 ±5 km 内用当前半径，避免越过后提前熄火；
//   · 轨道已形成且 apo≈peri（差 <1 m）时也直接判成功；
//   · 分级后加速度会变，按剩余 Δv 动态延长硬截止时间，避免被固定超时误切；
//   · 过冲判据（peri 高于目标、apo 超 5%、双曲轨道）一旦命中立即 ABORT。
static void TickCircularization() {
    float alt  = g_flightData.altitude;
    float apo  = g_flightData.apoapsisHeight;
    float peri = g_flightData.periapsisHeight;

    ApplyBurnOrPrograde();

    double now = GetCurrentTime();
    double elapsed = now - s_circStartTime;

    double GM = g_flightData.planetMass;
    double r_target = g_flightData.planetRadius + (double)s_targetAltitude;
    double v_circ_target = (GM > 0.001 && r_target > 0.001) ? std::sqrt(GM / r_target) : 0.0;
    float vh = std::fabs(g_flightData.horizontalSpeed);

    bool orbitCircular = false;
    if (g_flightData.hasOrbit && std::isfinite(apo) && std::isfinite(peri)) {
        if (peri >= apo || std::fabs(apo - peri) < 1.0f) {
            orbitCircular = true;
        }
    }

    bool speedReached = (v_circ_target > 10.0) && (vh >= v_circ_target);

    // ★ 熄火判据改用“当前高度的圆轨道速度”：
    //   点火提前到燃烧中点对准远地点后，燃烧结束时会略微越过远地点、
    //   半径下降到目标高度以下，此时若仍用 r_target 的速度判据会提前熄火，
    //   造成近地点偏低。仅在目标高度 ±5km 内启用，避免异常状态误判。
    if (GM > 0.001 && std::fabs((double)alt - (double)s_targetAltitude) < 5000.0) {
        double r_now = g_flightData.planetRadius + (double)alt;
        if (r_now > 1.0) {
            double v_circ_local = std::sqrt(GM / r_now);
            speedReached = (v_circ_local > 10.0) && (vh >= v_circ_local);
        }
    }

    // ★ 分级感知：燃烧中途分离后加速度会变，重新估算剩余时间并放宽截止时间
    int stageCnt = g_flightData.dvStageCount;
    if (stageCnt > 0 && s_circStageCountAtStart > 0 && stageCnt < s_circStageCountAtStart) {
        s_circStageCountAtStart = stageCnt;
        // 换级后“本次点火已用 Δv”重新计数（新一级从满燃料开始）
        s_circVStart = vh;
    }

    float accelNow = BurnPlanning_EstimateAccel(g_flightData);
    bool accelValid = (g_flightData.maxTWR > 0.1f || g_flightData.maxThrust > 1.0f);
    double dvRemain = v_circ_target - (double)vh;
    if (dvRemain < 0.0) dvRemain = 0.0;

    bool overshoot = false;
    if (g_flightData.hasOrbit && std::isfinite(apo) && std::isfinite(peri)) {
        if (peri > (double)s_targetAltitude + 1000.0 
            || apo > (double)s_targetAltitude * 1.05 
            || g_flightData.eccentricity >= 1.0) {
            overshoot = true;
        }
    }


    if (overshoot) {
        SetError("圆化严重过冲");
        g_auto_throttle_target.store(0.0f);
        EnterPhase(AutoLaunchPhase::ABORT);
        s_abort_timer = 0.0;
        return;
    }

    if (orbitCircular || speedReached) {
        g_auto_throttle_target.store(0.0f);
        EnterPhase(AutoLaunchPhase::COMPLETE);
        s_complete_timer = 0.0;
        return;
    }

    // ★ 超时只作为安全保护：截止时间已按“剩余 Δv / 当前级加速度”动态计算
    bool hardTimeout = (s_circHardDeadline > 0.0 && now > s_circHardDeadline) || (elapsed > 600.0);
    if (hardTimeout) {
        AddDebugLog("[AutoLaunch] 圆化超时");
        g_auto_throttle_target.store(0.0f);
        EnterPhase(AutoLaunchPhase::COMPLETE);
        s_complete_timer = 0.0;
        return;
    }

    float throttle = 1.0f;

    float maxAccel = g_flightData.maxTWR * g_flightData.localGravity;
    if (maxAccel > 25.0f) {
        throttle = 25.0f / maxAccel; 
        if (throttle < 0.3f) throttle = 0.3f;
    }

    if (g_flightData.hasOrbit && std::isfinite(apo) && std::isfinite(peri) && apo > 1000.0f) {
        float ratio = peri / apo;
        if (ratio >= s_micro_apo_ratio) {
            float targetTWR = s_micro_twr; // 使用面板设置的微调推重比
            float microThrottle = 1.0f;
            if (g_flightData.maxTWR > 0.1f) {
                microThrottle = targetTWR / g_flightData.maxTWR;
            }
            if (microThrottle < 0.05f) microThrottle = 0.05f;
            if (microThrottle < throttle) {
                throttle = microThrottle;
            }
        }
    }
    g_auto_throttle_target.store(throttle);

    // ★ 用“有效加速度”（推力能力 × 实际油门）估算剩余时间，
    //   分级后推力能力下降会自动把截止时间往后放，不再被固定超时误切。
    //   若剩余 Δv 已超过当前级剩余量（即将/已经跨级），改用火箭方程精确积分，
    //   这样“1 级只剩一点燃料、2 级加速度更小”的情况依然能算准。
    float accelEff = accelNow * throttle;
    if (accelEff < 2.0f) accelEff = 2.0f;   // 防止微调油门极小导致时间爆炸
    if (dvRemain > 0.5 && accelNow > 0.1f && accelValid) {
        double dvBurned = (double)vh - (double)s_circVStart;   // 本次点火已用 Δv
        if (dvBurned < 0.0) dvBurned = 0.0;

        bool crossStage = g_flightData.dvValid && g_flightData.dvStageCount > 0
                          && dvRemain >
                             (double)g_flightData.dvStageValues[0] - dvBurned + 1.0;

        double estRemain;
        if (crossStage) {
            estRemain = (double)BurnPlanning_EstimateBurnTime(g_flightData, dvRemain, accelNow, dvBurned);
        } else {
            estRemain = dvRemain / (double)accelEff;
        }

        // ★ 计划冻结：s_burnTime / s_burnDV 一旦在 ComputeBurnPlanOnce 里算好
        //   就不再改写，HUD 上的“总燃烧时间 / 所需 Δv”才不会越烧越小。
        //   截止时间仍按实时剩余 Δv 估算并只延长不缩短，保证不被超时误切。
        double neededDeadline = now + estRemain + 15.0;
        if (neededDeadline > s_circHardDeadline) {
            s_circHardDeadline = neededDeadline;
        }
    }

    if (alt < s_targetAltitude * 0.3f) {
        SetError("圆化中高度过低"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return;
    }
    if (alt < 0.0f) { SetError("圆化中撞地"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return; }
}

// 结束态：只做一次收尾（关油门、关自动分级、释放转向锁定），之后 Tick 空转。
// 用 timer==0 判断“第一次进入”，确保收尾动作不会被每帧重复执行。
static void TickComplete() {
    g_auto_throttle_target.store(0.0f);
    double now = GetCurrentTime();
    if (s_complete_timer == 0.0) {
        s_complete_timer = now;
        g_auto_staging_enabled.store(false);
        AutoPilot_ClearTarget();
    }
}

// 中止态：与完成态相同的收尾，额外停止时间加速，避免中止后还在 RAILS 里越跑越远。
static void TickAbort() {
    g_auto_throttle_target.store(0.0f);
    double now = GetCurrentTime();
    if (s_abort_timer == 0.0) {
        s_abort_timer = now;
        g_auto_staging_enabled.store(false);
        AutoPilot_ClearTarget();
        StopWarp();
    }
}

// ────── 对外接口（生命周期 / 状态查询 / 参数存取） ──────
// Init 保留公开接口；真正的 il2cpp 字段查找在 AutoControl/AutoPilot 的 Init 里。
void AutoLaunch_Init() {}

// 每帧入口：先处理两个终止态，再检查遥测和全局超时，最后按阶段分发。
void AutoLaunch_Tick() {
    if (s_phase == AutoLaunchPhase::IDLE) return;
    
    if (s_phase == AutoLaunchPhase::COMPLETE) { TickComplete(); return; }
    if (s_phase == AutoLaunchPhase::ABORT)    { TickAbort(); return; }

    // 遥测尚未就绪时等待下一帧。
    if (g_flightData.mass <= 0.01f || g_flightData.planetRadius <= 0.0) return;

    double elapsed = GetCurrentTime() - s_startTime;
    if (elapsed > kGlobalTimeoutSec) {
        SetError("全局超时"); s_phase = AutoLaunchPhase::ABORT; s_abort_timer = 0.0; return;
    }

    switch (s_phase) {
        case AutoLaunchPhase::VERTICAL_ASCENT:      TickVerticalAscent();  break;
        case AutoLaunchPhase::GRAVITY_TURN:         TickGravityTurn();     break;
        case AutoLaunchPhase::ORBIT_INSERTION:      TickMaintainApo();     break;
        case AutoLaunchPhase::COAST_TO_APO:         TickMaintainApo();     break;
        case AutoLaunchPhase::PRE_ALIGN:            TickPreAlign();        break;
        case AutoLaunchPhase::CIRCULARIZATION_BURN: TickCircularization(); break;
        default: break;
    }
}

// 启动前先做参数合法性检查，任何一项不合法都直接返回 false 并写入 s_lastError，
// UI 会把这条错误显示给玩家。检查通过后才把上一发的所有运行时状态清零，
// 并打开“自动油门 + 自动分级”，进入垂直上升。
bool AutoLaunch_Start() {
    if (s_phase != AutoLaunchPhase::IDLE &&
        s_phase != AutoLaunchPhase::COMPLETE &&
        s_phase != AutoLaunchPhase::ABORT) {
        return false;
    }
    if (AutoTransfer_IsActive()) { SetError("自动转移正在运行"); return false; }
    if (s_targetAltitude < kMinTargetAlt || s_targetAltitude > kMaxTargetAlt) { SetError("目标高度超出范围"); return false; }
    if (s_startTurnAlt < 100.0f || s_startTurnAlt >= s_targetAltitude * 0.5f) { SetError("开始转弯高度无效"); return false; }
    if (s_targetTWR < 1.05f || s_targetTWR > 3.0f) { SetError("目标 TWR 无效"); return false; }
    if (s_burnLeadTime < 1.0f || s_burnLeadTime > 60.0f) { SetError("准备时间无效"); return false; }
    if (g_flightData.mass <= 0.01f) { SetError("飞行数据未就绪"); return false; }

    s_lastError[0] = '\0';
    s_startTime = GetCurrentTime();
    s_phaseStartTime = s_startTime;
    s_maxApoapsis = 0.0f;
    s_lastWarpSpeed = 1;
    s_circStartTime = 0.0;
    s_circHardDeadline = 0.0;
    s_circStageCountAtStart = 0;

    s_burnPlanReady = false;
    s_burnDV = 0.0f;
    s_burnTime = 0.0f;
    s_burnVCirc = 0.0;
    s_burnRotation = 0.0f;
    s_apoAngleRad = 0.0;
    s_hSign = 1.0;
    s_lastPlanAttempt = 0.0;

    s_circVStart = 0.0f;

    s_complete_timer = 0.0;
    s_abort_timer = 0.0;

    g_auto_enabled.store(true);
    g_auto_staging_enabled.store(true);

    EnterPhase(AutoLaunchPhase::VERTICAL_ASCENT);
    AddDebugLog("[AutoLaunch] 开始入轨: 目标 %.0fkm, 转弯 %.0fkm, TWR=%.2f, 方向=%s",
                s_targetAltitude / 1000.0f, s_startTurnAlt / 1000.0f,
                s_targetTWR, s_launchDir > 0 ? "东" : "西");
    return true;
}

// 手动停止：交还控制权——关油门、关自动分级、取消转向、退出加速，回到 IDLE。
// 不会恢复玩家原来的油门/分级设置，因为本模组从不保存这些“原值”。
void AutoLaunch_Stop() {
    s_phase = AutoLaunchPhase::IDLE;
    s_lastError[0] = '\0';
    g_auto_throttle_target.store(0.0f);
    g_auto_enabled.store(false); 
    g_auto_staging_enabled.store(false);
    AutoPilot_ClearTarget();
    StopWarp();
}

bool AutoLaunch_IsActive() {
    return s_phase == AutoLaunchPhase::VERTICAL_ASCENT ||
           s_phase == AutoLaunchPhase::GRAVITY_TURN ||
           s_phase == AutoLaunchPhase::ORBIT_INSERTION ||
           s_phase == AutoLaunchPhase::PRE_ALIGN ||
           s_phase == AutoLaunchPhase::CIRCULARIZATION_BURN;
}

AutoLaunchPhase AutoLaunch_GetPhase() { return s_phase; }

const char* AutoLaunch_GetPhaseName(AutoLaunchPhase p) {
    switch (p) {
        case AutoLaunchPhase::IDLE:                  return "空闲";
        case AutoLaunchPhase::VERTICAL_ASCENT:       return "垂直上升";
        case AutoLaunchPhase::GRAVITY_TURN:          return "重力转弯";
        case AutoLaunchPhase::ORBIT_INSERTION:       return "维持远地点";
        case AutoLaunchPhase::COAST_TO_APO:          return "维持远地点";
        case AutoLaunchPhase::PRE_ALIGN:             return "准备点火";
        case AutoLaunchPhase::CIRCULARIZATION_BURN:  return "圆化点火";
        case AutoLaunchPhase::COMPLETE:              return "入轨完成";
        case AutoLaunchPhase::ABORT:                 return "中止";
        default: return "?";
    }
}

const char* AutoLaunch_GetLastError() { return s_lastError; }

// 面板参数存取：这里只负责保存，单位换算在 UI 侧完成（km→m、%→0~1）。
// SetMicroApoPct 是例外，它把百分数直接折成 0~1 的比例。
void  AutoLaunch_SetTargetAltitude(float alt)    { s_targetAltitude = alt; }
void  AutoLaunch_SetStartTurnAltitude(float alt) { s_startTurnAlt = alt; }
void  AutoLaunch_SetTurnCurve(float k)           { s_turnCurveK = k; }
void  AutoLaunch_SetMaxTurnRate(float dps)       { s_maxTurnRate = dps; }
void  AutoLaunch_SetTargetTWR(float twr)         { s_targetTWR = twr; }
void  AutoLaunch_SetLaunchDirection(int dir)     { s_launchDir = (dir >= 0) ? 1 : -1; }
void  AutoLaunch_SetTolerance(float altTol)      { s_altTol = altTol; }
void  AutoLaunch_SetBurnLeadTime(float seconds)  { s_burnLeadTime = seconds; }
void  AutoLaunch_SetMaxLeadTime(float seconds)   {
    if (seconds < 1.0f)   seconds = 1.0f;
    if (seconds > 120.0f) seconds = 120.0f;
    s_maxLeadTime = seconds;
}
void  AutoLaunch_SetAutoWarpEnabled(bool enabled){ s_autoWarp = enabled; }

// ★ 补全这两个缺失的实现
void  AutoLaunch_SetMicroApoPct(float pct)       { s_micro_apo_ratio = pct / 100.0f; }
void  AutoLaunch_SetMicroTWR(float twr)          { s_micro_twr = twr; }

float AutoLaunch_GetTargetAltitude()    { return s_targetAltitude; }
float AutoLaunch_GetStartTurnAltitude() { return s_startTurnAlt; }
float AutoLaunch_GetTurnCurve()         { return s_turnCurveK; }
float AutoLaunch_GetMaxTurnRate()       { return s_maxTurnRate; }
float AutoLaunch_GetTargetTWR()         { return s_targetTWR; }
int   AutoLaunch_GetLaunchDirection()   { return s_launchDir; }
float AutoLaunch_GetTolerance()         { return s_altTol; }
float AutoLaunch_GetBurnLeadTime()      { return s_burnLeadTime; }
float AutoLaunch_GetMaxLeadTime()       { return s_maxLeadTime; }
bool  AutoLaunch_GetAutoWarpEnabled()   { return s_autoWarp; }
float AutoLaunch_GetCircBurnDV()        { return s_burnDV; }
float AutoLaunch_GetCircBurnTime()      { return s_burnTime; }

bool  AutoLaunch_IsPlanReady()           { return s_burnPlanReady; }
float AutoLaunch_GetPlannedBurnDV()      { return s_burnDV; }
float AutoLaunch_GetPlannedBurnTime()    { return s_burnTime; }
float AutoLaunch_GetPlannedBurnRotation(){ return s_burnRotation; }

float AutoLaunch_GetRemainingBurnTime() {
    if (s_phase != AutoLaunchPhase::CIRCULARIZATION_BURN) {
        return s_burnTime;
    }
    double elapsed = GetCurrentTime() - s_circStartTime;
    double remaining = (double)s_burnTime - elapsed;
    if (remaining < 0.0) remaining = 0.0;
    return (float)remaining;
}

// ────── 入轨 HUD 数据接口 ──────
// 以下都是只读查询，供 MenuAutoControl.cpp 的屏幕顶部 HUD 使用。
// 约定：读不到数据时返回 -1，由 UI 显示 “--”，避免把 0 当成真实值。
// ★ HUD：当前俯仰角（0=竖直，90=水平；按发射方向换算）
float AutoLaunch_GetPitchAngle() {
    float p = (90.0f - g_flightData.rotation) * (float)s_launchDir;
    return NormalizeAngle(p);
}

// ★ HUD：当前级剩余 Δv
//   用火箭方程反推：remain = dv0 · ln(m_now/m1) / ln(r)，m1 = 计算时的 m0 / r。
//   与 Δv 计算器同源，分级后 dvStageValues[0] 会自动更新为新的当前级。
float AutoLaunch_GetStageDvRemaining() {
    if (!g_flightData.dvValid || g_flightData.dvStageCount <= 0) return -1.0f;

    double dv0 = (double)g_flightData.dvStageValues[0];
    if (!(dv0 > 0.5)) return -1.0f;

    double r  = (double)g_flightData.dvStageMassRatio[0];
    double m0 = (double)g_flightData.dvInitialMass;
    double m  = (double)g_flightData.mass;

    if (!(r > 1.000001) || !(m0 > 0.01) || !(m > 0.01)) return (float)dv0;

    double m1 = m0 / r;             // 当前级烧完后的质量
    if (m <= m1) return 0.0f;

    double L = std::log(r);
    if (!(L > 1e-6)) return (float)dv0;

    double remain = dv0 * std::log(m / m1) / L;
    if (remain < 0.0)  remain = 0.0;
    if (remain > dv0)  remain = dv0;
    return (float)remain;
}

// ★ HUD：圆化剩余燃烧时间（不在圆化点火阶段返回 -1）
float AutoLaunch_GetBurnRemainingTime() {
    if (s_phase != AutoLaunchPhase::CIRCULARIZATION_BURN) return -1.0f;
    double remain = (double)s_burnTime - (GetCurrentTime() - s_circStartTime);
    return (float)(remain > 0.0 ? remain : 0.0);
}

// ★ HUD：圆化剩余 Δv（优先用计划中的目标圆轨道速度，实时减去当前水平速度）
float AutoLaunch_GetCircDvRemaining() {
    double vh = std::fabs(g_flightData.horizontalSpeed);

    if (s_burnVCirc > 0.1) {
        double remain = s_burnVCirc - vh;
        return (float)(remain > 0.0 ? remain : 0.0);
    }

    double GM = g_flightData.planetMass;
    double rr = g_flightData.planetRadius + (double)s_targetAltitude;
    if (GM > 0.001 && rr > 0.001) {
        double vTar = std::sqrt(GM / rr);
        double remain = vTar - vh;
        return (float)(remain > 0.0 ? remain : 0.0);
    }
    return s_burnDV;
}