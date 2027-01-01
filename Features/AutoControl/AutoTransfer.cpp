// =============================================================================
// AutoTransfer.cpp —— 自动行星-卫星霍曼转移（地球→月球是默认场景）
// -----------------------------------------------------------------------------
// 数据基础（全部来自 1.7 手机版 dump 确认过的字段）：
//   · 飞船位置/速度/所在天体：Rocket.location -> Location
//   · 目标卫星绕当前行星的轨道根数：Planet.orbit (Orbit)
//   · 任意时刻卫星位置：本地开普勒求解，不依赖地图窗口刷新
//
// 转移流程：
//   PLAN       用霍曼公式求 Δv / 转移时间，用月球轨道根数解相位，得到点火时刻
//   WAIT_WINDOW 轨道加速到点火前，按剩余时间选倍率
//   PRE_ALIGN  停车、姿态对准顺行，等待点火时刻
//   BURN_MAIN  顺行加速，优先用游戏地图预测的月心近点/方向闭环熄火
//   CRUISE     加速滑行，实际 Location.planet 变成月球才算成功
//   SUCCESS/ABORT/CLEANUP 全部做“先归零油门、下一拍再关自动”的两拍收尾
//
// 安全约束：
//   · 接受任意“主行星 → 其卫星”的近圆顺行停车轨道（目标取地图选中，选不中取最大卫星）；
//   · 预测数据只用于提示，不用于熄火；熄火用远地点闭环；
//   · 成功判定必须看到实际天体切换，不信任预测图标。
// =============================================================================
#include "Common.h"
#include "Log.h"
#include "AutoTransfer.h"
#include "OrbitDataAccess.h"
#include "BurnPlanning.h"
#include "AutoPilot.h"
#include "AutoControl.h"
#include "AutoLaunch.h"
#include "TimewarpControl.h"
#include "ObfuscatedNames.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <mutex>

namespace {
constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

struct TransferPlan {
    bool valid = false;
    double startRadius = 0.0;
    double targetRadius = 0.0;
    double deltaV = 0.0;
    double transferTime = 0.0;
    double burnTime = 0.0;
    double halfBurnTime = 0.0;
    double departureTime = 0.0;
    double ignitionTime = 0.0;
    double targetApoapsisHeight = 0.0;
    double phaseErrorDeg = 0.0;
    char targetBody[64]{};
    char startBody[64]{};     // 出发天体（当前所在行星），用于巡航段判定“跑错天体”
};

std::atomic<AutoTransferPhase> s_phase{AutoTransferPhase::IDLE};
// 点火前停车转向的提前量（秒）。默认 20s，可在面板调整并持久化。
std::atomic<float> s_alignLeadSeconds{20.0f};
std::mutex s_mutex;
TransferPlan s_plan;
AutoTransferPreview s_preview;
char s_lastError[192]{};
bool s_warpStopped = false;
int s_lastWarpSpeed = 1;
// 燃烧起点信息：原子化，渲染线程的 HUD 也会读。
std::atomic<double> s_burnStartTime{0.0};
std::atomic<double> s_burnStartSpeed{0.0};
std::atomic<double> s_lastWorldTime{0.0};
double s_arrivalDeadline = 0.0;
double s_expectedArrival = 0.0;
double s_zeroThrottleAt = 0.0;
bool s_zeroThrottleSent = false;
bool s_cleanupDone = false;
bool s_seenGameCapture = false;
// 精修段见过的最小游戏近月点：单次顺向燃烧中近月点通常先降后升，
// 若回升说明已越过最佳瞄准点，继续烧只会更差。
double s_burnMinPeriapsis = 0.0;
bool s_burnPeriapsisRose = false;
int  s_burnPathIndex = -1;      // 上次用的游戏轨迹段号
int  s_burnRiseCount = 0;       // 连续“近月点回升”的确认次数
// 熄火判据选择：只在燃烧开始时判一次方向是否与设定一致，中途不再切换判据。
bool s_burnJudgeInited = false;      // 本次燃烧是否已判定过判据
bool s_burnStartDirMatched = true;   // 燃烧开始时预测方向是否已与设定一致（判据1）
bool s_burnPeriBelowLatched = false; // 判据2：近月点已降到目标以下，等回升后熄火
int  s_burnLatchPathIndex = -1;      // 判据2 咬住时所在的游戏轨迹段号（换段要重置）
// 地图预测是否还在刷新：地图关闭后 MapPlayer 可能不再重算，此时数据会冻结。
double s_lastPredictedPeri = 0.0;
double s_lastPredictedChangeAt = 0.0;
bool s_predictionStaleLogged = false;
bool s_burnPrecisionLatched = false; // 主燃烧已进入“限推重比精修”，直到熄火不再退出

// ── 月球圆化（参考 AutoLaunch 的圆化逻辑）──
// 进入月球 SOI 后，在近月点附近逆速点火，把远月点压到接近处，得到圆轨道。
// 点火时刻按“近月点 − 半燃烧时间”提前，保证冲量中点落在近月点。
bool   s_circValid = false;
double s_circIgnitionTime = 0.0;
double s_circBurnTime = 0.0;
double s_circDv = 0.0;
double s_circStartTime = 0.0;
double s_circStartSpeed = 0.0;
double s_circHardDeadline = 0.0;
double s_circLastRadius = 0.0;
double s_circLastRadiusTime = 0.0;
bool   s_circRadiusIncreasing = false;
double s_circEnterTime = 0.0;      // 进入 CIRC_MOON 的世界时刻
char   s_circBody[64]{};           // 已在哪个天体上采过半径样本
double s_circPlanWaitStart = 0.0;  // 圆化等待轨道数据的起始时刻（跨次运行要复位）
bool   s_circRescueActive = false; // 正在执行“抬高近月点”的撞击轨道救援

double NormPi(double a) {
    a = std::fmod(a + kPi, kTwoPi);
    if (a < 0.0) a += kTwoPi;
    return a - kPi;
}

double Norm2Pi(double a) {
    a = std::fmod(a, kTwoPi);
    if (a < 0.0) a += kTwoPi;
    return a;
}

float ProgradeRotation(float velocityAngle) {
    float r = 90.0f - velocityAngle;
    while (r > 180.0f) r -= 360.0f;
    while (r < -180.0f) r += 360.0f;
    return r;
}

// 逆速姿态 = 顺行姿态转 180°，用于圆化减速。
float RetrogradeRotation(float velocityAngle) {
    float r = ProgradeRotation(velocityAngle) + 180.0f;
    while (r > 180.0f) r -= 360.0f;
    while (r < -180.0f) r += 360.0f;
    return r;
}

// 飞船到目标卫星的实时距离（m）。<0 表示目标根数不可用。
double TargetDistance(const OrbitDataSnapshot& orbit, double now) {
    if (!orbit.targetOrbitValid || !orbit.locationValid) return -1.0;
    OrbitVec2View tp{};
    if (!OrbitData_EvalTargetPosition(now, tp)) return -1.0;
    return std::hypot((double)orbit.position.x - tp.x, (double)orbit.position.y - tp.y);
}

// 几何解 |r_rel + v_rel·t| = SOI，得到进入目标 SOI 的剩余时间（秒）。
// 不依赖地图预测：木星系里地图给的相遇时间会每帧往后滑，
// 照着它加速会一直“还差 2 秒”，永远进不了 SOI。
// <0 = 算不出来或不会进入；0 = 已经在 SOI 内。
double TimeToTargetSOI(const OrbitDataSnapshot& orbit, double now) {
    if (!orbit.targetOrbitValid || !orbit.locationValid) return -1.0;
    if (!(orbit.targetSOI > 0.0)) return -1.0;
    OrbitVec2View tp{}, tp2{};
    if (!OrbitData_EvalTargetPosition(now, tp)) return -1.0;
    const double h = 1.0;
    if (!OrbitData_EvalTargetPosition(now + h, tp2)) return -1.0;
    double tvx = (tp2.x - tp.x) / h;
    double tvy = (tp2.y - tp.y) / h;
    double rx = (double)orbit.position.x - tp.x;
    double ry = (double)orbit.position.y - tp.y;
    double vx = (double)orbit.velocity.x - tvx;
    double vy = (double)orbit.velocity.y - tvy;
    double r2 = rx * rx + ry * ry;
    double soi2 = orbit.targetSOI * orbit.targetSOI;
    if (r2 <= soi2) return 0.0;
    double a = vx * vx + vy * vy;
    if (a < 1e-9) return -1.0;
    double b = 2.0 * (rx * vx + ry * vy);
    double disc = b * b - 4.0 * a * (r2 - soi2);
    if (disc < 0.0) return -1.0;
    double t = (-b - std::sqrt(disc)) / (2.0 * a);
    return t > 0.0 ? t : 0.0;
}

void SetError(const char* text) {
    std::lock_guard<std::mutex> lock(s_mutex);
    snprintf(s_lastError, sizeof(s_lastError), "%s", text ? text : "");
}

void SetPhase(AutoTransferPhase p) {
    s_phase.store(p);
}

double WorldNow(const OrbitDataSnapshot& orbit) {
    double wt = 0.0;
    if (Timewarp_GetWorldTime(wt) && wt > 0.0) return wt;
    return orbit.time;
}

void StopWarpIfNeeded() {
    // 转移流程里，凡是进入“应当停车”的阶段，就每帧无条件强制把物理时间设为 1，
    // 不再用 s_lastWarpSpeed/s_warpStopped 这种缓存判断要不要停——
    // 缓存一旦在“单次 Stop 未生效”时被置为已停，之后就再也不会重试，导致一直加速。
    Timewarp_ForceNormalSpeed();
    s_lastWarpSpeed = 1;
    s_warpStopped = true;
}

// 按剩余时间选 rails 倍率（参数是「倍率」，不是档位下标）。
void WarpTowardRemaining(double remaining, bool cruise) {
    int want = 1;
    if (cruise) {
        if (remaining > 3600.0) want = 10000;
        else if (remaining > 600.0) want = 2500;
        else if (remaining > 120.0) want = 500;
        else if (remaining > 30.0) want = 100;
        else want = 25;
    } else {
        if (remaining > 1800.0) want = 500;
        else if (remaining > 300.0) want = 100;
        else if (remaining > 40.0) want = 25;
        else want = 5;
    }

    // 用游戏当前真实倍率比较，而不是自己缓存的 s_lastWarpSpeed。
    double current = Timewarp_GetCurrentSpeed();

    // 可升可降：原来只写 `want > current + 0.5`，升到 10000x 后永远降不下来，
    // 一帧会跨 100+ 游戏秒，直接冲过停车点。
    if (want > 1 && std::fabs((double)want - current) > 0.5) {
        if (Timewarp_SetRailsSpeedEx(want, false)) {
            s_lastWarpSpeed = want;
            s_warpStopped = false;
        }
    }
}

// 解相位：让飞船在 t 时刻位于角度 θm(t+T) − π（顺行转移半周）。
// 飞船角速度远大于月球公转角速度，固定点迭代几次即可收敛。
// sgn 是飞船真实转向符号：这游戏里顺行轨道的角速度可能是负的。
// 把所有角度乘以 sgn 做镜像后，飞船永远按正方向运动，公式无需区分手性。
bool SolveDeparture(const OrbitDataSnapshot& orbit, double now, double transferTime,
                    double n1, double sgn, double& tDep, double& phaseErrDeg) {
    double thetaNow = sgn * std::atan2(orbit.position.y, orbit.position.x);
    double period = kTwoPi / n1;

    auto eval = [&](double t, double& errOut) -> bool {
        OrbitVec2View moon{};
        if (!OrbitData_EvalTargetPosition(t + transferTime, moon)) return false;
        double thetaDepart = sgn * std::atan2(moon.y, moon.x) - kPi;
        double thetaShip = thetaNow + n1 * (t - now);
        errOut = NormPi(thetaDepart - thetaShip);
        return true;
    };

    double bestT = now, bestErr = 0.0, bestAbs = 1.0e30;
    double omega = 0.0, D = n1;

    // ── 解析候选：目标近圆时相位方程是线性的，直接解，不受“要等多少周期”限制 ──
    {
        OrbitVec2View m0{}, m1{};
        if (OrbitData_EvalTargetPosition(now, m0) &&
            OrbitData_EvalTargetPosition(now + 1000.0, m1)) {
            double a0 = sgn * std::atan2(m0.y, m0.x);
            double a1 = sgn * std::atan2(m1.y, m1.x);
            omega = NormPi(a1 - a0) / 1000.0;   // 目标在镜像系里的角速度
            D = n1 - omega;                     // 相对角速度
            if (D > 1e-12) {
                OrbitVec2View mm{};
                if (OrbitData_EvalTargetPosition(now + transferTime, mm)) {
                    double thetaDepartNow = sgn * std::atan2(mm.y, mm.x) - kPi;
                    double F0 = NormPi(thetaDepartNow - thetaNow);
                    double tCand = now + Norm2Pi(F0) / D;
                    double eCand = 0.0;
                    if (eval(tCand, eCand)) {
                        bestT = tCand; bestErr = eCand; bestAbs = std::fabs(eCand);
                    }
                }
            }
        }
    }

    // ── 粗扫：按相对相位扫完一整圈需要的周期数算 K（r1 越接近 r2，K 越大）──
    const int N = 720;
    int K = 1;
    if (D > 1e-12) K = (int)std::ceil(kTwoPi / (D * period)) + 1;
    if (K < 1) K = 1;
    if (K > 2000) K = 2000;
    for (int i = 0; i < N * K; i++) {
        double t = now + period * (double)i / N;
        double e = 0.0;
        if (!eval(t, e)) return false;
        if (std::fabs(e) < bestAbs) { bestAbs = std::fabs(e); bestT = t; bestErr = e; }
    }

    // ── 在最小点两侧找变号区间，二分细化 ──
    double t0 = bestT - period / N, t1 = bestT + period / N;
    if (t0 < now) t0 = now;
    double e0 = 0.0, e1 = 0.0;
    if (eval(t0, e0) && eval(t1, e1) && e0 * e1 <= 0.0) {
        for (int i = 0; i < 60; i++) {
            double m = 0.5 * (t0 + t1), em = 0.0;
            if (!eval(m, em)) break;
            if (e0 * em <= 0.0) { t1 = m; e1 = em; } else { t0 = m; e0 = em; }
        }
        bestT = 0.5 * (t0 + t1);
        eval(bestT, bestErr);
    }

    tDep = bestT;
    phaseErrDeg = bestErr * 180.0 / kPi;

    // 解太近（<60s）就顺延一个周期再算（别放迭代里，会破坏收敛）
    if (tDep - now < 60.0) {
        tDep += period;
        double e = 0.0;
        if (eval(tDep, e)) phaseErrDeg = e * 180.0 / kPi;
    }
    return true;
}

bool BuildPlan(const OrbitDataSnapshot& orbit, double now, TransferPlan& plan, const char*& reason) {
    static char s_planReason[192];
    auto Fail = [&](const char* fmt, ...) -> bool {
        va_list ap;
        va_start(ap, fmt);
        vsnprintf(s_planReason, sizeof(s_planReason), fmt, ap);
        va_end(ap);
        reason = s_planReason;
        return false;
    };
    reason = "";
    if (!orbit.locationValid) return Fail("等待同步位置/速度/游戏时间");
    if (!orbit.currentBody[0]) return Fail("未识别到当前所在天体");
    if (!orbit.targetValid) return Fail("未识别到当前天体的卫星");
    if (!orbit.targetOrbitValid || !(orbit.targetElements.sma > 0.0))
        return Fail("读不到卫星绕行星的轨道根数(%s.orbit)", orbit.targetBody);

    if (!g_flightData.hasOrbit || g_flightData.eccentricity > 0.02)
        return Fail("需要近圆轨道(e=%.3f，需≤0.02)", g_flightData.eccentricity);
    if (g_flightData.periapsisHeight <= 0.0)
        return Fail("近地点过低(h=%.1fkm)", g_flightData.periapsisHeight / 1000.0);
    if (!(orbit.currentMu > 0.0) || !(orbit.currentRadius > 0.0))
        return Fail("%s 的 μ 或半径无效(mu=%.3g r=%.0fkm)",
                    orbit.currentBody, orbit.currentMu, orbit.currentRadius / 1000.0);
    double rate = orbit.currentAngularRate;
    if (!std::isfinite(rate) || std::fabs(rate) < 1e-12)
        return Fail("角速度无效(h=%.3g)", rate);
    // 游戏坐标手性可能使顺行轨道 h<0；按实际符号镜像，n1 始终取正。
    double sgn = (rate >= 0.0) ? 1.0 : -1.0;
    double n1 = std::fabs(rate);

    double mu = orbit.currentMu;
    double r1 = orbit.currentRadius;
    double r2 = orbit.targetElements.sma;
    if (!(r2 > r1 * 1.05))
        return Fail("目标半径未高于当前轨道(r1=%.0f r2=%.0fkm)", r1 / 1000.0, r2 / 1000.0);

    if (!(orbit.targetMu > 0.0) || !(orbit.targetRadius > 0.0))
        return Fail("读不到目标卫星质量或半径，无法瞄准捕获轨道");
    double captureDir = g_transfer_capture_direction >= 0 ? 1.0 : -1.0;
    double captureRp = orbit.targetRadius + (double)g_transfer_capture_periapsis_km * 1000.0;

    // 在主转移燃烧时就瞄准月球双曲线，而不是进入 SOI 后再补机动。
    // 到达转移椭圆远地点时，飞船与月球的相对径向距离 Δr 决定月心角动量：
    // |h_moon| = |Δr|·v∞；Δr 的符号决定绕月顺/逆向。由期望近月点反算
    // h = rp·sqrt(v∞² + 2μmoon/rp)，迭代修正目标远地点半径即可。
    double arrivalRadius = r2;
    double aT = 0.0, dv = 0.0, transferTime = 0.0;
    for (int i = 0; i < 8; i++) {
        aT = (r1 + arrivalRadius) * 0.5;
        double vArrival = std::sqrt(mu * (2.0 / arrivalRadius - 1.0 / aT));
        double vMoon = std::sqrt(mu / r2);
        double vInf = std::fabs(vArrival - vMoon);
        if (!(vInf > 1.0) || !std::isfinite(vInf)) return Fail("卫星相遇速度无效");
        double hMoon = captureRp * std::sqrt(vInf * vInf + 2.0 * orbit.targetMu / captureRp);
        double radialOffset = -captureDir * hMoon / vInf;
        double nextRadius = r2 + radialOffset;
        if (!(nextRadius > r1 * 1.05)) return Fail("捕获轨道参数使转移远地点过低");
        if (std::fabs(nextRadius - arrivalRadius) < 0.01) {
            arrivalRadius = nextRadius;
            break;
        }
        arrivalRadius = nextRadius;
    }
    aT = (r1 + arrivalRadius) * 0.5;
    double vCircular = std::sqrt(mu / r1);
    double vTransfer = std::sqrt(mu * (2.0 / r1 - 1.0 / aT));
    dv = vTransfer - vCircular;
    transferTime = kPi * std::sqrt(aT * aT * aT / mu);
    if (!(dv > 0.0) || !std::isfinite(transferTime)) return Fail("霍曼初值无效");

    if (g_flightData.dvValid && !g_flightData.dvInfinite &&
        (double)g_flightData.dvTotal < dv + 20.0) {
        return Fail("Δv不足：剩余%.0f < 需求%.0fm/s", (double)g_flightData.dvTotal, dv + 20.0);
    }

    float accel = BurnPlanning_EstimateAccel(g_flightData);
    double burnTime = (double)BurnPlanning_EstimateBurnTime(g_flightData, dv, accel);
    double halfBurn = (double)BurnPlanning_EstimateBurnTime(g_flightData, dv * 0.5, accel);
    if (!std::isfinite(burnTime) || burnTime < 1.0) return Fail("无法估算燃烧时间");

    double tDep = 0.0, phaseErr = 0.0;

    // ★ 控制窗口始终用本地开普勒求解：基于月球轨道根数，精确、稳定，且「月球在动」
    //   已通过 EvalTargetPosition(t+transferTime) 把到达时月球位置精确计入，解出的
    //   tDep 是固定的正确点火时刻，冻结它不会错。
    //   不再用游戏原生 MapNavigation.window 做控制——它只在「地图打开+加速中」刷新，
    //   会动也可能过期，冻结它会与真实窗口脱节（玩家反馈的"窗口会动"正是这个隐患）；
    //   而且原生分支原先还不做相位校验就采用。本地解则强制 err<8°，更可靠。
    if (!SolveDeparture(orbit, now, transferTime, n1, sgn, tDep, phaseErr)) {
        return Fail("月球位置求解失败");
    }
    // 相位误差超过月球 SOI 的角半径就必然错过；留 8° 上限。
    if (std::fabs(phaseErr) > 8.0) return Fail("相位未收敛(err=%.1f°)", phaseErr);

    // 点火太近会导致来不及对准：顺延一个飞船轨道周期。
    // 月球在一个低轨周期内只走约 0.8°，顺延后的相位误差仍在 SOI 角半径内。
    if (tDep - halfBurn < now + 20.0) {
        double period = kTwoPi / n1;
        tDep += period;
        OrbitVec2View moon2{};
        if (OrbitData_EvalTargetPosition(tDep + transferTime, moon2)) {
            double thetaNow = sgn * std::atan2(orbit.position.y, orbit.position.x);
            double thetaShip = thetaNow + n1 * (tDep - now);
            phaseErr = NormPi((sgn * std::atan2(moon2.y, moon2.x) - kPi) - thetaShip) * 180.0 / kPi;
        }
    }
    if (std::fabs(phaseErr) > 8.0) return Fail("顺延后相位误差%.1f°", phaseErr);

    plan.startRadius = r1;
    plan.targetRadius = r2;
    plan.deltaV = dv;
    plan.transferTime = transferTime;
    plan.burnTime = burnTime;
    plan.halfBurnTime = std::min(halfBurn, burnTime * 0.9);
    plan.departureTime = tDep;
    plan.ignitionTime = tDep - plan.halfBurnTime;
    plan.targetApoapsisHeight = arrivalRadius - g_flightData.planetRadius;
    plan.phaseErrorDeg = phaseErr;
    snprintf(plan.targetBody, sizeof(plan.targetBody), "%s", orbit.targetBody);
    snprintf(plan.startBody, sizeof(plan.startBody), "%s", orbit.currentBody);
    plan.valid = plan.targetApoapsisHeight > 0.0;
    if (!plan.valid) return Fail("目标远地点高度无效");
    return true;
}

void FillPreview(AutoTransferPreview& p, const TransferPlan& plan, bool planValid, const char* reason) {
    p.valid = planValid;
    p.automationEnabled = AutoTransfer_IsAutomationEnabled();
    p.departureTime = plan.departureTime;
    p.ignitionTime = plan.ignitionTime;
    p.flightTime = plan.transferTime;
    p.deltaV = plan.deltaV;
    p.burnTime = plan.burnTime;
    p.halfBurnTime = plan.halfBurnTime;
    p.startRadius = plan.startRadius;
    p.targetRadius = plan.targetRadius;
    p.dvSufficient = g_flightData.dvInfinite ||
                     (g_flightData.dvValid && (double)g_flightData.dvTotal >= plan.deltaV + 20.0);
    std::lock_guard<std::mutex> lock(s_mutex);
    snprintf(p.reason, sizeof(p.reason), "%s", reason ? reason : "");
}

void PublishPreview(const AutoTransferPreview& p) {
    std::lock_guard<std::mutex> lock(s_mutex);
    s_preview = p;
}

// ★ 点火提前量（与自动入轨的 ComputeIgniteLeadNow 同思路，直接照抄）：
//   求「烧掉计划 Δv 的一半需要多久」，由火箭方程积分给出（BurnPlanning 已考虑
//   推重比/质量比、跨级），让冲量中点对准出发窗口 tDep，而不是简单地把燃烧
//   时间砍半。每帧用当前 g_flightData 重算，玩家中途分级/丢级时提前量自适应。
//   与入轨的区别：转移不设 60s 上限——低推重比火箭本就该更早点火才能让冲量
//   中点落在窗口上；仅加一个宽松上限防异常，再加推力建立/帧延迟补偿。
static double ComputeTransferIgniteLead(const TransferPlan& plan) {
    double tBurn = plan.burnTime;
    if (tBurn <= 0.01) return 0.3;
    double lead = tBurn * 0.5;   // 数据不足时兜底
    if (plan.deltaV > 1.0) {
        double halfTime = (double)BurnPlanning_EstimateBurnTime(
            g_flightData, plan.deltaV * 0.5, BurnPlanning_EstimateAccel(g_flightData));
        if (std::isfinite(halfTime) && halfTime > 0.05 && halfTime < tBurn * 1.5) {
            lead = halfTime;
        }
    }
    if (lead > 600.0) lead = 600.0;   // 宽松上限，避免异常数据给出离谱提前量
    return lead + 0.5;                // 推力建立 + 帧延迟
}

// 两拍收尾：本拍仍保持 auto 开启并把油门写 0，下一拍才关闭自动控制，
// 避免“刚关开关、游戏还保留上一帧满油门”的窗口。
void TickSafetyShutdown(double now) {
    if (!s_zeroThrottleSent) {
        g_auto_throttle_target.store(0.0f);
        g_auto_enabled.store(true);   // 保证本帧 AutoControl 会把 0 写进游戏
        s_zeroThrottleSent = true;
        s_zeroThrottleAt = now;
        return;
    }
    if (!s_cleanupDone) {
        g_auto_enabled.store(false);
        g_auto_staging_enabled.store(false);
        AutoPilot_ClearTarget();
        Timewarp_Stop();
        s_lastWarpSpeed = 1;
        s_warpStopped = true;
        s_cleanupDone = true;
    }
}

void ResetRuntime() {
    std::lock_guard<std::mutex> lock(s_mutex);
    s_plan = TransferPlan{};
    s_lastError[0] = 0;
    s_warpStopped = false;
    s_lastWarpSpeed = 1;
    s_burnStartTime.store(0.0);
    s_burnStartSpeed.store(0.0);
    s_arrivalDeadline = 0.0;
    s_expectedArrival = 0.0;
    s_zeroThrottleAt = 0.0;
    s_zeroThrottleSent = false;
    s_cleanupDone = false;
    s_seenGameCapture = false;
    s_burnMinPeriapsis = 0.0;
    s_burnPeriapsisRose = false;
    s_burnPathIndex = -1;
    s_burnRiseCount = 0;
    s_burnJudgeInited = false;
    s_burnStartDirMatched = true;
    s_burnPeriBelowLatched = false;
    s_burnLatchPathIndex = -1;
    s_lastPredictedPeri = 0.0;
    s_lastPredictedChangeAt = 0.0;
    s_predictionStaleLogged = false;
    s_burnPrecisionLatched = false;
    s_circValid = false;
    s_circIgnitionTime = 0.0;
    s_circStartTime = 0.0;
    s_circStartSpeed = 0.0;
    s_circHardDeadline = 0.0;
    s_circLastRadius = 0.0;
    s_circLastRadiusTime = 0.0;
    s_circRadiusIncreasing = false;
    s_circEnterTime = 0.0;
    s_circBody[0] = 0;
    s_circPlanWaitStart = 0.0;
    s_circRescueActive = false;
}

void Abort(const char* reason) {
    SetError(reason);
    AddDebugLog("[AutoTransfer] 中止: %s", reason ? reason : "");
    // 先写 0 油门；AutoControl_Tick 在同一帧稍后执行，会把 0 真正写进游戏。
    g_auto_throttle_target.store(0.0f);
    s_zeroThrottleSent = false;
    s_cleanupDone = false;
    SetPhase(AutoTransferPhase::ABORT);
}

// ────── 各阶段 ──────
void TickPlan(const OrbitDataSnapshot& orbit, double now) {
    TransferPlan plan;
    const char* reason = "";
    bool ok = BuildPlan(orbit, now, plan, reason);
    if (!ok) {
        Abort(reason && reason[0] ? reason : "规划失败");
        return;
    }
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        s_plan = plan;
    }
    s_expectedArrival = plan.departureTime + plan.transferTime;
    s_arrivalDeadline = s_expectedArrival + 12.0 * 3600.0;
    AddDebugLog("[AutoTransfer] 计划 r1=%.1fkm r2=%.1fkm dv=%.1fm/s T=%.2fh burn=%.0fs ignite=+%.0fs err=%.1f°",
                plan.startRadius / 1000.0, plan.targetRadius / 1000.0, plan.deltaV,
                plan.transferTime / 3600.0, plan.burnTime,
                plan.ignitionTime - now, plan.phaseErrorDeg);
    AddDebugLog("[AutoTransfer] 捕获目标 %s 近月点=%.0fkm 远地点偏移=%.2fkm 精修TWR=%.2f",
                g_transfer_capture_direction >= 0 ? "顺向" : "逆向",
                g_transfer_capture_periapsis_km,
                (plan.targetApoapsisHeight + g_flightData.planetRadius - plan.targetRadius) / 1000.0,
                g_transfer_capture_max_twr);
    SetPhase(AutoTransferPhase::WAIT_WINDOW);
}

void TickWaitWindow(double now) {
    // 等待期间强制油门 0，避免玩家/旧状态残留推力在加速前改变轨道。
    g_auto_enabled.store(true);
    g_auto_throttle_target.store(0.0f);
    // 等待期就持续对准顺行：非 RAILS 时段（刚启动/低倍率/退出加速后）能真正转向，
    // 尽早把误差转小；RAILS 期间物理停更转不了，姿态被冻结，误差会随轨道位置累积。
    AutoPilot_SetTargetRotation(ProgradeRotation(g_flightData.velocityAngle));

    TransferPlan plan;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        plan = s_plan;
    }
    double alignLead    = (double)s_alignLeadSeconds.load(); // 玩家设定：停车→点火之间的转向时间
    double igniteLead   = ComputeTransferIgniteLead(plan);   // 计算：点火提前量（半Δv，冲量中点对窗口）
    double timeToWindow = plan.departureTime - now;          // 到达窗口的剩余时间

    // ★ 转向提前量：完全用玩家设定值，不再用“按姿态误差估算”的较大者。
    //   之前取 max(设定, 估算) 会把停车点推到窗口前 80~90 s，实际 30 多秒就转完，
    //   剩下 20 多秒只能空等（玩家反馈“每次转完还要等 20 秒”）。
    //   现在按设定停车，转完即等点火时刻；万一设定过小没转完，点火会被推迟到
    //   对准完成那一拍，而不是提前中止。
    double alignNeed = alignLead;

    // ★ 停加速 + 开始转向的判据（与玩家描述逐字一致）：
    //   当「到达窗口剩余时间」<= 点火提前量 + 转向时间 时，退出加速进入对准。
    //   即先留出 igniteLead 给燃烧（让冲量中点落在窗口上），再在它前面的 alignNeed
    //   秒里把姿态转到顺行；绝不是简单地“窗口前固定几秒才停加速”。
    if (timeToWindow <= igniteLead + alignNeed) {
        StopWarpIfNeeded();
        AddDebugLog("[AutoTransfer] 停车转向：距窗口 %.0fs = 点火提前 %.0fs + 转向 %.0fs(设定%.0fs)",
                    timeToWindow, igniteLead, alignNeed, alignLead);
        SetPhase(AutoTransferPhase::PRE_ALIGN);
        return;
    }
    // 安全兜底：已经越过实时点火时刻 90s 还没进入对准，说明流程卡死，直接中止。
    double liveIgnition = plan.departureTime - igniteLead;
    if (now > liveIgnition + 90.0) {
        Abort("错过点火窗口");
        return;
    }
    // 朝「停车时刻」加速：用同一套实时量（不再用冻结的 plan.ignitionTime），
    // 剩余到停车点的时间越小倍率越低，临近时自动降到 5x，避免冲过停车点。
    WarpTowardRemaining(timeToWindow - igniteLead - alignNeed, true);
}

void TickPreAlign(const OrbitDataSnapshot& orbit, double now) {
    (void)orbit;
    StopWarpIfNeeded();
    g_auto_enabled.store(true);
    g_auto_throttle_target.store(0.0f);
    AutoPilot_SetTargetRotation(ProgradeRotation(g_flightData.velocityAngle));

    TransferPlan plan;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        plan = s_plan;
    }
    // 实时点火时刻 = 窗口 − 火箭方程半Δv 提前量（随当前质量自适应）。
    double igniteLead   = ComputeTransferIgniteLead(plan);
    double liveIgnition = plan.departureTime - igniteLead;
    float alignErr = std::fabs(AutoPilot_GetCurrentError());

    if (now > liveIgnition + 60.0) {
        Abort("点火时刻已过仍未对准");
        return;
    }
    if (now >= liveIgnition && alignErr < 6.0f) {
        s_burnStartTime.store(now);
        s_burnStartSpeed.store((double)g_flightData.speed);
        g_auto_enabled.store(true);
        g_auto_staging_enabled.store(true);
        SetPhase(AutoTransferPhase::BURN_MAIN);
    }
}

void TickBurnMain(const OrbitDataSnapshot& orbit, double now) {
    TransferPlan plan;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        plan = s_plan;
    }
    g_auto_enabled.store(true);
    g_auto_staging_enabled.store(true);
    AutoPilot_SetTargetRotation(ProgradeRotation(g_flightData.velocityAngle));

    double elapsed = now - s_burnStartTime.load();
    double dvUsed = (double)g_flightData.speed - s_burnStartSpeed.load();
    float apo = g_flightData.apoapsisHeight;
    int desiredDirection = g_transfer_capture_direction >= 0 ? 1 : -1;
    double targetPeri = (double)g_transfer_capture_periapsis_km * 1000.0;
    bool gameCapture = orbit.predictedCaptureValid && orbit.predictedCaptureDirection != 0;
    if (gameCapture) s_seenGameCapture = true;
    bool directionMatches = gameCapture && orbit.predictedCaptureDirection == desiredDirection;

    // 地图关闭后 MapPlayer 可能停止重算，近月点会冻结。冻结时不能继续按它闭环，
    // 否则会一直“未达标”而过度燃烧；这里暂停油门并提示玩家打开地图。
    bool predictionStale = false;
    if (gameCapture) {
        if (std::fabs(orbit.predictedPeriapsisHeight - s_lastPredictedPeri) > 50.0) {
            s_lastPredictedPeri = orbit.predictedPeriapsisHeight;
            s_lastPredictedChangeAt = now;
        } else if (s_lastPredictedChangeAt > 0.0 && now - s_lastPredictedChangeAt > 15.0) {
            predictionStale = true;
            if (!s_predictionStaleLogged) {
                s_predictionStaleLogged = true;
                AddDebugLog("[AutoTransfer] 游戏月心预测已15s未更新，暂停燃烧（请保持地图打开）");
            }
        }
    }

    // 最终熄火以游戏地图自己的月心轨道为准，而且必须真的到目标才允许熄火/开始时间加速。
    // 以前这里加了 500m 松弛，预测值 30.5km 就熄火；现在要求 ≤ 目标值本身。
    //
    // ★ 两套熄火判据，用哪套只看“第一次拿到游戏月心预测”那一刻的方向是否与设定一致：
    //   判断1（开始时就一致）：近月点 ≤ 目标 → 立刻熄火。
    //   判断2（开始时不一致）：先等近月点降到目标以下（咬住），
    //        再等它回升到目标以上 → 立刻熄火（说明已越过最佳瞄准点）。
    //   为什么不在中途切换判据：瞄准逆向时，轨道形状会在燃烧中自己翻成逆向，
    //   翻转瞬间的近月点常常刚好低于目标（甚至穿过月面，实测 -86.5km）。
    //   若此时按“方向已一致 + 近月点达标”熄火，就得到一条撞击轨道。
    if (!s_burnJudgeInited && gameCapture) {
        s_burnJudgeInited = true;
        s_burnStartDirMatched = orbit.predictedCaptureDirection == desiredDirection;
        s_burnPeriBelowLatched = false;
        AddDebugLog("[AutoTransfer] 熄火判据: 开始预测方向=%s 期望=%s 近月点=%.2fkm → 判断%d",
                    orbit.predictedCaptureDirection > 0 ? "顺向" : "逆向",
                    desiredDirection > 0 ? "顺向" : "逆向",
                    orbit.predictedPeriapsisHeight / 1000.0,
                    s_burnStartDirMatched ? 1 : 2);
    }

    bool stopBurn = false;
    if (!gameCapture) {
        // 没有游戏月心预测：交给下面的本地数学兜底。
    } else if (s_burnStartDirMatched) {
        stopBurn = orbit.predictedPeriapsisHeight <= targetPeri;
    } else {
        // 判断2 的“回升”必须发生在同一段轨迹里：游戏重算轨迹会换段，
        // 换段瞬间近月点会整体跳变（实测 path1→path3 从 294km 跳到 2382km），
        // 那不是回升，不能据此熄火，否则会停在一条完全不对的轨道上。
        if (s_burnPeriBelowLatched &&
            orbit.predictedCapturePathIndex != s_burnLatchPathIndex) {
            s_burnPeriBelowLatched = false;
            AddDebugLog("[AutoTransfer] 判断2: 轨迹换段(%d→%d)，重置等待重新下降",
                        s_burnLatchPathIndex, orbit.predictedCapturePathIndex);
        }
        if (!s_burnPeriBelowLatched &&
            orbit.predictedPeriapsisHeight <= targetPeri) {
            s_burnPeriBelowLatched = true;
            s_burnLatchPathIndex = orbit.predictedCapturePathIndex;
            AddDebugLog("[AutoTransfer] 判断2: 近月点已降到 %.2fkm ≤ 目标 %.2fkm，等回升后熄火",
                        orbit.predictedPeriapsisHeight / 1000.0, targetPeri / 1000.0);
        } else if (s_burnPeriBelowLatched &&
                   orbit.predictedPeriapsisHeight > targetPeri) {
            stopBurn = true;
        }
    }
    if (stopBurn) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 游戏轨道闭环熄火 近月点=%.2fkm 目标=%.2fkm 方向=%s(期望%s) 判据%d apo=%.1fkm 用时=%.1fs",
                    orbit.predictedPeriapsisHeight / 1000.0, targetPeri / 1000.0,
                    orbit.predictedCaptureDirection > 0 ? "顺向" : "逆向",
                    desiredDirection > 0 ? "顺向" : "逆向",
                    s_burnStartDirMatched ? 1 : 2, apo / 1000.0, elapsed);
        SetPhase(AutoTransferPhase::CRUISE);
        return;
    }

    // 近月点回升 = 已越过最佳瞄准点。继续烧只会把近月点推得更高，因此熄火。
    // ★ 但游戏在燃烧过程中会重算轨迹并切换到另一条 path（实测从 path=1 顺向
    //   跳到 path=3 逆向，近月点从 294km 瞬间变成 2382km）。这是换段，不是回升，
    //   必须按“段号变化”重置最小值，并且要求连续多次确认，否则会在 294km 就误停。
    if (gameCapture) {
        if (orbit.predictedCapturePathIndex != s_burnPathIndex) {
            s_burnPathIndex = orbit.predictedCapturePathIndex;
            s_burnMinPeriapsis = orbit.predictedPeriapsisHeight;
            s_burnRiseCount = 0;
        }
        if (s_burnMinPeriapsis <= 0.0 ||
            orbit.predictedPeriapsisHeight < s_burnMinPeriapsis) {
            s_burnMinPeriapsis = orbit.predictedPeriapsisHeight;
            s_burnRiseCount = 0;
        } else if (orbit.predictedPeriapsisHeight > s_burnMinPeriapsis + 2000.0) {
            s_burnRiseCount++;
            // 只有在“已经到过目标、现在反而回升”时才允许提前熄火；
            // 还没到目标就回升不能停，否则又会出现“没到 30km 就熄火加速”。
            // 判断2（开始时方向不一致）不走这条：它的熄火时机由上面的
            // “先降到目标以下、再回升到目标以上”专门处理。
            bool alreadyReached = s_burnMinPeriapsis <= targetPeri;
            if (!s_burnPeriapsisRose && s_burnRiseCount >= 3 && alreadyReached &&
                s_burnStartDirMatched) {
                s_burnPeriapsisRose = true;
                AddDebugLog("[AutoTransfer] 近月点已回升(最小%.2fkm 当前%.2fkm)，停止燃烧",
                            s_burnMinPeriapsis / 1000.0, orbit.predictedPeriapsisHeight / 1000.0);
                g_auto_throttle_target.store(0.0f);
                SetPhase(AutoTransferPhase::CRUISE);
                return;
            }
        } else {
            s_burnRiseCount = 0;
        }
    }

    // 本地拼接圆锥曲线只负责给出燃烧初值。游戏预测尚未出现时保留这个
    // 兜底以确保仍会进入月球；一旦出现游戏月心段，即使本地远地点到值，
    // 也必须继续按上面的真实近月点闭环精修，不能再提前熄火。
    bool localTargetReached = std::isfinite(apo) &&
                              apo >= (float)(plan.targetApoapsisHeight - 100.0);
    if (localTargetReached && !s_seenGameCapture) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 无游戏月心预测，按数学初值熄火 apo=%.1fkm 计划=%.1fkm 用时=%.1fs",
                    apo / 1000.0, plan.targetApoapsisHeight / 1000.0, elapsed);
        SetPhase(AutoTransferPhase::CRUISE);
        return;
    }

    float throttle = 1.0f;
    float maxAccel = g_flightData.maxTWR * g_flightData.localGravity;
    if (maxAccel > 25.0f) {
        throttle = 25.0f / maxAccel;
        if (throttle < 0.3f) throttle = 0.3f;
    }
    // 距本地初值最后 15km、游戏近月点最后 25km，或本地初值已到但游戏
    // 目标尚未到值时，都进入低推重比精修，等待游戏预测刷新并避免过冲。
    // 窗口不宜过大：推重比上限只有 0.025 时，过早降推会让精修段拖到一两分钟。
    // 精修触发以地图数据为准：只要游戏的月心预测有效，就只看“预测近月点距目标还差多少”。
    // 以前这里多带一个 directionMatches 条件，导致玩家选的方向与游戏预测方向不一致时
    // 永远不触发，只好退回去用本地数学远地点来判定，表现就是“地图明明已经贴近目标却还在全推”。
    // 本地数学值只在游戏预测完全拿不到时兜底。
    double captureError = gameCapture ? orbit.predictedPeriapsisHeight - targetPeri : 0.0;
    bool captureNear = gameCapture && std::fabs(captureError) <= 25000.0;
    // 地图轨迹一旦出现目标卫星的月心段（gameCapture），就说明主燃烧的远地点
    // 已经进到该卫星的引力范围，这时立刻转入“限推重比精修”。
    // ★ 旧代码这里要求 currentBody == 目标卫星才允许精修，但主燃烧发生在母星
    //   旁边，currentBody 永远是母星，这个条件永远不成立——限推精修实际上
    //   从未执行过（日志里只有“精修TWR=0.03”的计划值，一次限推都没触发）。
    //   现在改为：游戏给出真正的月心预测段 + 已烧掉一半以上计划 Δv 就开始，
    //   并锁存到熄火，避免预测短暂消失时油门又弹回满推。
    //   用 gameCapture（游戏真正画出的月心段）而不是 encountersTarget，
    //   避开木星系“还在木星轨道上就亮起交会”的误触发。
    bool encounterEntered = gameCapture &&
        (plan.deltaV <= 1.0 || dvUsed >= plan.deltaV * 0.5);
    if (encounterEntered) s_burnPrecisionLatched = true;
    encounterEntered = encounterEntered || s_burnPrecisionLatched;
    bool precision = gameCapture
        ? captureNear
        : (std::isfinite(apo) && apo >= (float)(plan.targetApoapsisHeight - 15000.0));
    if (encounterEntered) precision = true;
    static bool s_precisionLogged = false;
    bool waitingForPrediction = !gameCapture && s_seenGameCapture;
    if (waitingForPrediction) {
        throttle = 0.0f;
        s_precisionLogged = false;
        static double s_lastPredictionWaitLog = 0.0;
        if (now - s_lastPredictionWaitLog >= 2.0) {
            s_lastPredictionWaitLog = now;
            AddDebugLog("[AutoTransfer] 游戏月心预测暂时消失，暂停燃烧等待刷新");
        }
    } else if (precision && g_flightData.maxTWR > 0.001f) {
        // 以前这里写死 maxTWR > 0.1 才限推，低推重比末级（0.02~0.1）会被直接跳过，
        // 同样是“限推重比精修不执行”的原因之一。只要上限低于当前最大推重比就应限推。
        float cap = g_transfer_capture_max_twr / g_flightData.maxTWR;
        cap = std::max(0.01f, std::min(1.0f, cap));
        throttle = std::min(throttle, cap);
        if (!s_precisionLogged) {
            s_precisionLogged = true;
            AddDebugLog("[AutoTransfer] 捕获轨道精修 apo=%.1fkm 游戏近月点=%.2fkm 触发=%s TWR上限=%.3f",
                        apo / 1000.0,
                        gameCapture ? orbit.predictedPeriapsisHeight / 1000.0 : -99999.0,
                        encounterEntered ? "进入月球引力范围" : "近月点接近目标",
                        g_transfer_capture_max_twr);
        }
    } else {
        s_precisionLogged = false;
    }
    if (predictionStale) throttle = 0.0f;
    g_auto_throttle_target.store(throttle);
    // 地球大气顶约 30km：顺行燃烧中点火点高度基本不变/微升，跌破 30km
    // 说明轨道在衰减再入，直接中止。
    if (elapsed > plan.burnTime * 3.0 + 60.0) { Abort("主燃烧超时"); return; }
    if (dvUsed > plan.deltaV * 1.35 + 100.0) { Abort("主燃烧 Δv 超支"); return; }
    if (g_flightData.altitude < 30000.0f) { Abort("主燃烧进入大气层"); return; }
    if (!std::isfinite(apo) || apo < 0.0f) { Abort("远地点数据无效"); return; }
}

void TickCircMoon(const OrbitDataSnapshot& orbit, double now);

void TickCruise(const OrbitDataSnapshot& orbit, double now) {
    g_auto_throttle_target.store(0.0f);
    g_auto_enabled.store(false);

    TransferPlan plan;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        plan = s_plan;
    }
    // 实际进入目标卫星才算成功（目标名取自规划时锁定值，玩家取消选中也能判定）。
    if (plan.targetBody[0] &&
        std::strcmp(orbit.currentBody, plan.targetBody) == 0) {
        int worldDirection = orbit.currentAngularRate >= 0.0 ? 1 : -1;
        int actualDirection = worldDirection == orbit.targetElements.direction ? 1 : -1;
        AddDebugLog("[AutoTransfer] 已进入 %s 实际近月点=%.2fkm 方向=%s",
                    orbit.currentBody, g_flightData.periapsisHeight / 1000.0,
                    actualDirection > 0 ? "顺向" : "逆向");
        if (g_moon_circ_enabled) {
            s_circValid = false;
            s_circIgnitionTime = 0.0;
            s_circStartTime = 0.0;
            s_circStartSpeed = 0.0;
            s_circHardDeadline = 0.0;
            s_circLastRadius = 0.0;
            s_circLastRadiusTime = 0.0;
            s_circRadiusIncreasing = false;
            s_circEnterTime = now;
            s_circBody[0] = 0;
            SetPhase(AutoTransferPhase::CIRC_MOON);
        } else {
            SetPhase(AutoTransferPhase::SUCCESS);
        }
        return;
    }
    if (orbit.currentBody[0] && std::strcmp(orbit.currentBody, plan.targetBody) != 0 &&
        std::strcmp(orbit.currentBody, plan.startBody) != 0) {
        Abort("进入了非目标天体");
        return;
    }
    if (now > s_arrivalDeadline) {
        Abort("超出预计到达时间仍未进入目标卫星 SOI");
        return;
    }

    // ★ 用自己算的几何距离/时间判定 SOI 入口，不再用地图的 encounterTime：
    //   木星系里那个时间每帧往后滑（永远“还差 2 秒”），模组就会在 25x 和 1x
    //   之间反复横跳，游戏刚要切 SOI 又被重新加速，结果擦着卫星飞过去。
    // ★ 进入目标 SOI 的时间优先用游戏自己的轨迹段：
    //   月心段的起点就是游戏认为“进入该卫星 SOI”的时刻；交会段的终点同理。
    //   本地开普勒解月心位置有几分钟相位误差（实测与地图差 600km 量级），
    //   拿它判接近/错过会误判，只在游戏预测完全缺失时兜底。

    double toSoi = -1.0;
    if (orbit.predictedCaptureValid && orbit.predictedCaptureStartTime > now) {
        toSoi = orbit.predictedCaptureStartTime - now;
    } else if (orbit.encountersTarget && orbit.encounterTime > now) {
        toSoi = orbit.encounterTime - now;
    } else {
        toSoi = TimeToTargetSOI(orbit, now);
    }

    double remaining = s_expectedArrival - now;
    if (toSoi >= 0.0 && toSoi < remaining) remaining = toSoi;
    if (remaining <= 2.0) {
        StopWarpIfNeeded();
        return;
    }
    WarpTowardRemaining(remaining, true);
}

void TickSuccess(double now) {
    TickSafetyShutdown(now);
}

// ── 月球圆化 ──────────────────────────────────────────────────────────────
// 只用 FlightData 的高度/远近点/周期做二体估算，不额外读轨道对象：
// 由当前半径反解真近点角 → 偏近点角 → 平近点角，得到“距下次近月点还有多久”。
// outbound 表示当前正在远离近点（半径增大），用来区分近点前/后。
double TimeToPeriapsis(double r, double rPeri, double rApo, double period, bool outbound) {
    if (!(rPeri > 0.0) || !(rApo > rPeri) || !(period > 0.0)) return -1.0;
    if (r < rPeri) r = rPeri;
    if (r > rApo) r = rApo;
    double a = 0.5 * (rPeri + rApo);
    double e = (rApo - rPeri) / (rApo + rPeri);
    if (e < 1e-5) return 0.0;
    double c = (a * (1.0 - e * e) / r - 1.0) / e;
    if (c > 1.0) c = 1.0;
    if (c < -1.0) c = -1.0;
    double nu = std::acos(c);                       // 0=近点, π=远点
    double E = 2.0 * std::atan2(std::sqrt(1.0 - e) * std::sin(nu * 0.5),
                                std::sqrt(1.0 + e) * std::cos(nu * 0.5));
    double M = E - e * std::sin(E);
    double n = kTwoPi / period;
    double tSince = outbound ? (M / n) : (period - M / n);
    double t = period - tSince;
    if (t < 0.0) t += period;
    return t;
}

// 双曲线没有远点也没有周期：用双曲开普勒方程算“还要多久到近月点”。
// 返回 0 表示已经过了近点（正在飞离），只能立即点火。
double HyperbolicTimeToPeriapsis(double r, double rp, double v, double mu, bool outbound) {
    if (!(r > 0.0) || !(rp > 0.0) || !(mu > 0.0) || !(v > 0.0)) return -1.0;
    double eps = 0.5 * v * v - mu / r;          // 比能量，>0 才是双曲线
    if (!(eps > 0.0)) return -1.0;
    double aAbs = mu / (2.0 * eps);             // |a|
    if (!(aAbs > 0.0)) return -1.0;
    double e = 1.0 + rp / aAbs;                 // 双曲线：rp = |a|(e-1)
    if (!(e > 1.0)) return -1.0;
    double coshH = (r / aAbs + 1.0) / e;        // r = |a|(e·coshH − 1)
    if (!std::isfinite(coshH)) return -1.0;
    if (coshH < 1.0) coshH = 1.0;
    double H = std::acosh(coshH);
    double M = e * std::sinh(H) - H;
    double t = std::sqrt(aAbs * aAbs * aAbs / mu) * M;
    if (!std::isfinite(t)) return -1.0;
    if (outbound) return 0.0;                   // 已在飞离段，没有下一次近点
    return t;
}

// 用当前实时数据算“距下一次近月点还有多久”，算不出来返回 -1。
// 点火判定用它而不是只看计划时刻：计划是在某一帧算的，预测一变就会过时。
double LiveTimeToPeriapsis(double R, double mu, double periH, double apoH) {
    double rPeri = R + periH;
    double rNow = R + (double)g_flightData.altitude;
    double v = (double)g_flightData.speed;
    if (!(rPeri > 0.0) || !(v > 0.0) || !(mu > 0.0)) return -1.0;
    bool hyperbolic = (g_flightData.eccentricity >= 1.0) ||
                      !std::isfinite(apoH) || apoH <= 0.0;
    if (hyperbolic)
        return HyperbolicTimeToPeriapsis(rNow, rPeri, v, mu, s_circRadiusIncreasing);
    return TimeToPeriapsis(rNow, rPeri, R + apoH,
                           (double)g_flightData.orbitalPeriod, s_circRadiusIncreasing);
}

// 计算圆化计划。返回 false 表示不需要/不能圆化（已是圆轨道、数据缺失等）。
bool PlanMoonCirc(const OrbitDataSnapshot& orbit, double now, const char*& reason) {
    static char s_reason[192];
    reason = "";
    if (!g_flightData.hasOrbit) { reason = "圆化：读不到当前轨道"; return false; }
    double R  = (double)g_flightData.planetRadius;
    double mu = (double)g_flightData.planetMass;
    double v  = (double)g_flightData.speed;
    double periH = (double)g_flightData.periapsisHeight;
    double apoH  = (double)g_flightData.apoapsisHeight;
    double alt   = (double)g_flightData.altitude;
    double soi = orbit.currentSOI > 0.0 ? orbit.currentSOI : 2500000.0;

    // ★ 刚切入月球 SOI 的头几帧，FlightData 里仍是地球轨道（远点 10995km、
    //   周期 11.9h，实测算出了 30498s 的荒唐点火时刻）。
    //   地球数据残留的特征是“飞船当前半径已经超出月球 SOI”，用这一条挡掉；
    //   双曲线没有远点（远点为 NaN/负），绝不能用远点做门槛，否则会永远跳过圆化。
    double rNow0 = R + alt;
    if (!(R > 0.0) || !(mu > 0.0) || !(v > 1.0)) {
        reason = "圆化：等待月球轨道数据";
        return false;
    }
    // ★ 近月点 ≤ 0 不能当成“数据没准备好”：到达双曲线本来就可能穿到月面以下
    //   （实机日志见到 -24km），这正是最需要紧急救援的情况；以前在这里等 600s
    //   后直接“跳过圆化”，表现就是进 SOI 后完全不减速、直接撞月面。
    if (!(rNow0 > R * 0.5) || rNow0 > soi * 1.05 || periH >= soi) {
        reason = "圆化：等待月球轨道数据";
        return false;
    }
    double ecc = (double)g_flightData.eccentricity;
    // 只做数值有效性检查。不同卫星的 SOI/v∞ 差异很大：木星→木卫的到达双曲线
    // e 可以到几十甚至上百，用 e≤20 会把正常数据判成“数据缺失”而跳过圆化。
    if (!std::isfinite(ecc) || ecc < 0.0 || ecc > 1.0e6) {
        reason = "圆化：等待月球轨道数据";
        return false;
    }

    double rPeri = R + periH;
    double rNow  = R + alt;
    if (!(rPeri > R * 0.5)) { reason = "圆化：近月点无效"; return false; }
    if (!(rNow > R)) rNow = rPeri;

    // 近月点需要多少 Δv：用能量守恒把“当前位置速度”换算到近月点，
    // 对椭圆和双曲线都成立，不依赖远点是否存在。
    double vPeri2 = v * v + 2.0 * mu * (1.0 / rPeri - 1.0 / rNow);
    if (!(vPeri2 > 0.0)) { reason = "圆化：速度解算无效"; return false; }
    double vCirc = std::sqrt(mu / rPeri);
    double dv = std::sqrt(vPeri2) - vCirc;
    if (!std::isfinite(dv)) { reason = "圆化：Δv 无效"; return false; }
    if (dv <= 0.5) return false;              // 已是圆轨道，直接算完成

    float accel = BurnPlanning_EstimateAccel(g_flightData);
    double burn = (double)BurnPlanning_EstimateBurnTime(g_flightData, dv, accel);
    if (!std::isfinite(burn) || burn < 1.0) { reason = "圆化：无法估算燃烧时间"; return false; }

    // 双曲线（e≥1，或远点无效）没有周期：用双曲开普勒方程算到近点的时间。
    bool hyperbolic = (ecc >= 1.0) || !std::isfinite(apoH) || apoH <= 0.0;
    double tPeri = 0.0;
    if (hyperbolic) {
        double t = HyperbolicTimeToPeriapsis(rNow, rPeri, v, mu, s_circRadiusIncreasing);
        if (t >= 0.0 && std::isfinite(t)) tPeri = t;
    } else {
        double t = TimeToPeriapsis(rNow, rPeri, R + apoH,
                                   (double)g_flightData.orbitalPeriod, s_circRadiusIncreasing);
        if (t >= 0.0 && std::isfinite(t)) tPeri = t;
    }
    s_circDv = dv;
    s_circBurnTime = burn;
    s_circIgnitionTime = now + tPeri - burn * 0.5;     // 冲量中点落在近月点
    if (s_circIgnitionTime < now) s_circIgnitionTime = now + 1.0;
    s_circHardDeadline = now + tPeri + burn * 3.0 + 120.0;
    // 计划每帧重算，日志限流（2s 一条），否则会刷屏。
    static double s_planLogAt = 0.0;
    if (s_planLogAt <= 0.0 || now - s_planLogAt > 2.0) {
        s_planLogAt = now;
        AddDebugLog("[AutoTransfer] 圆化输入 R=%.1fkm mu=%.4g v=%.1fm/s alt=%.1fkm 近点=%.1fkm e=%.3f 到近点=%.0fs",
                    R / 1000.0, mu, v, alt / 1000.0, periH / 1000.0, ecc, tPeri);
        AddDebugLog("[AutoTransfer] 圆化计划 近点=%.1fkm 远点=%.1fkm e=%.3f%s dv=%.1fm/s 燃烧%.0fs 距近点%.0fs 点火在%.0fs后",
                    periH / 1000.0, apoH / 1000.0, ecc, hyperbolic ? "(双曲)" : "",
                    dv, burn, tPeri, s_circIgnitionTime - now);
    }
    return true;
}

// 逆轨道切线：直接由“半径矢量 + 角动量方向”几何给出，不用瞬时速度矢量。
// 近月点附近两者只差一个很小的飞行路径角，但用切线做推力方向是严格“水平”的，
// 不会带径向分量，末端精修时近月点不会被抬高，精度更高。
// ★ 用游戏自己的公式求“近月点处的逆轨道切线”，而不是当前位置的切线。
//   依据 Orbit.cs：
//     h = cross(r,v).z ;  direction = sign(h)
//     eccVec = cross(v,h)/mu − r̂ ;  arg = angle(eccVec)   ← 近点方向
//     trueAnomaly = angle(position) − arg
//   近点处的顺行切线 = arg + direction·90°，逆切线再 +180°。
//   为什么必须用近点而不是当前位置：圆化点火点就在近月点，而飞船刚进 SOI 时
//   离近月点可能还有几小时、轨迹很陡，用“当前位置的切线”会得到像“右上”的方向，
//   那是沿陡峭下降段的速度反向，不是近月点水平切线，减速会把近月点抬起来。
bool AntiTangentRotation(const OrbitDataSnapshot& orbit, float& outRotation) {
    double px = orbit.position.x, py = orbit.position.y;
    double vx = orbit.velocity.x, vy = orbit.velocity.y;
    if (!std::isfinite(px) || !std::isfinite(py) ||
        !std::isfinite(vx) || !std::isfinite(vy)) return false;
    double r2 = px * px + py * py;
    if (r2 < 1.0 || vx * vx + vy * vy < 1e-6) return false;
    double r = std::sqrt(r2);
    double mu = orbit.currentMu;
    double h = px * vy - py * vx;
    double rot = 0.0;
    if (mu > 0.0 && std::fabs(h) > 1e-9) {
        // eccVec = cross(v, h·ẑ)/mu − r̂ ；cross((vx,vy,0),(0,0,h)) = (vy·h, −vx·h, 0)
        double ex = (vy * h) / mu - px / r;
        double ey = (-vx * h) / mu - py / r;
        if (std::isfinite(ex) && std::isfinite(ey) && (ex * ex + ey * ey) > 1e-12) {
            double arg = std::atan2(ey, ex);            // 近点方向角
            double sgn = (h >= 0.0) ? 1.0 : -1.0;      // 绕行方向
            double retro = arg + sgn * kPi * 0.5 + kPi; // 近点逆切线（数学角）
            rot = retro * 180.0 / kPi;                  // rotation = 数学角 α（见 CircBurnRotation）
            while (rot > 180.0) rot -= 360.0;
            while (rot < -180.0) rot += 360.0;
            outRotation = (float)rot;
            return true;
        }
    }
    // 兜底：去掉径向分量后的瞬时切向（轨道根数不可用时）。
    double ux = px / r, uy = py / r;
    double vr = vx * ux + vy * uy;
    double tx = vx - vr * ux, ty = vy - vr * uy;
    if (tx * tx + ty * ty < 1e-3) return false;
    double angle = std::atan2(-ty, -tx);   // 逆行方向的数学角
    rot = angle * 180.0 / kPi;             // rotation = 数学角 α（见 CircBurnRotation）
    while (rot > 180.0) rot -= 360.0;
    while (rot < -180.0) rot += 360.0;
    outRotation = (float)rot;
    return true;
}

// 横向（轨道切线）顺行方向，用于撞击轨道救援“抬高近月点”。
// 近月点由角动量 h 决定：纯径向减速不改变 h，近月点不会升高（在陡峭下降段
// 反而可能更低）；只有增加横向速度才能抬高近点。手性由 h 的符号决定。
bool TransverseProgradeRotation(const OrbitDataSnapshot& orbit, float& outRotation) {
    double rx = orbit.position.x, ry = orbit.position.y;
    double vx = orbit.velocity.x, vy = orbit.velocity.y;
    if (!std::isfinite(rx) || !std::isfinite(ry) ||
        !std::isfinite(vx) || !std::isfinite(vy)) return false;
    double r = std::hypot(rx, ry);
    if (!(r > 1.0)) return false;
    double hz = rx * vy - ry * vx;
    double tx = -ry / r, ty = rx / r;              // 逆时针横向单位矢量
    if (hz < 0.0) { tx = -tx; ty = -ty; }          // 顺时针轨道取反
    double rot = std::atan2(ty, tx) * 180.0 / kPi; // rotation = 数学角 α
    while (rot > 180.0) rot -= 360.0;
    while (rot < -180.0) rot += 360.0;
    outRotation = (float)rot;
    return true;
}

// 逆“轨道切线”姿态：先求近点方向（偏心率矢量方向），沿绕行方向转 90° 得到近点切线，
// 再取反（+π）得到减速方向。切线只由轨道几何决定，不含径向速度分量，比“速度逆方向”稳定。
// ★ rotation 约定（与 ProgradeRotation / 转移段 / AutoPilot 完全一致）：
//     velocityAngle = 90° − atan2(vy,vx)
//     ProgradeRotation = 90° − velocityAngle = atan2(vy,vx) = 方向的数学极角 α
//   所以“让机头指向数学角 α 的方向”= 把 rotation 设为 α，而不是 90°−α。
//   旧代码写成 90°−α_retro 会让机头偏转约 90°（在某些相位上看起来像顺行），点火反而加速。
float CircBurnRotation(const OrbitDataSnapshot& orbit) {
    double mu = orbit.currentMu;
    double rx = orbit.position.x, ry = orbit.position.y;
    double vx = orbit.velocity.x, vy = orbit.velocity.y;
    double r = std::hypot(rx, ry);
    if (!orbit.locationValid || !(mu > 0.0) || !(r > 1.0)) {
        return RetrogradeRotation(g_flightData.velocityAngle);
    }
    double v2 = vx * vx + vy * vy;
    double rv = rx * vx + ry * vy;
    double ex = ((v2 - mu / r) * rx - rv * vx) / mu;
    double ey = ((v2 - mu / r) * ry - rv * vy) / mu;
    if (std::hypot(ex, ey) < 1e-6) return RetrogradeRotation(g_flightData.velocityAngle);
    double periAng = std::atan2(ey, ex);
    double hz = rx * vy - ry * vx;
    double tangAng = periAng + (hz >= 0.0 ? 0.5 * kPi : -0.5 * kPi);  // 近点顺行切线（数学角）
    double retroAng = tangAng + kPi;                                   // 逆行切线 = 减速方向（数学角）
    double rot = retroAng * 180.0 / kPi;                               // rotation = 数学角 α
    while (rot > 180.0) rot -= 360.0;
    while (rot < -180.0) rot += 360.0;
    return (float)rot;
}

// 直接用同一个角度源算出的目标，不再做“两个源之间的偏差校准”。
// 单一来源 = FlightData.velocityAngle，与自动入轨/地月转移/AutoPilot 反馈完全一致。
float CircAimRotation(const OrbitDataSnapshot& orbit) {
    return CircBurnRotation(orbit);
}

// 姿态诊断：把几何切线各角度与速度逆方向一次打出，核对切线方向取反是否正确。
// 判读方法（近点附近）：
//   · 几何顺切角 ≈ 速度矢量角（两者都是顺行方向）；
//   · 几何逆切角 ≈ 速度矢量角 + 180°，也应等于 目标姿态 与 速度逆姿态；
//   · 若 目标姿态 与 速度逆姿态 差约 90°/180°，说明切线符号或 rotation 换算错了。
static void LogCircAttitudeDiag(const OrbitDataSnapshot& orbit, const char* tag) {
    double rx = orbit.position.x, ry = orbit.position.y;
    double vx = orbit.velocity.x, vy = orbit.velocity.y;
    double mu = orbit.currentMu;
    double r = std::hypot(rx, ry);
    double periAng = 0.0, tangAng = 0.0, retroAng = 0.0;
    bool geomOk = orbit.locationValid && (mu > 0.0) && (r > 1.0);
    if (geomOk) {
        double v2 = vx * vx + vy * vy;
        double rv = rx * vx + ry * vy;
        double ex = ((v2 - mu / r) * rx - rv * vx) / mu;
        double ey = ((v2 - mu / r) * ry - rv * vy) / mu;
        if (std::hypot(ex, ey) >= 1e-6) {
            periAng = std::atan2(ey, ex);
            double hz = rx * vy - ry * vx;
            tangAng = periAng + (hz >= 0.0 ? 0.5 * kPi : -0.5 * kPi);
            retroAng = tangAng + kPi;
        } else geomOk = false;
    }
    double velAng = std::atan2(vy, vx);
    AddDebugLog("[AutoTransfer] 姿态诊断[%s] 近点角=%.1f 几何顺切=%.1f 几何逆切=%.1f 速度矢量=%.1f 速度字段=%.1f 目标姿态=%.1f 速度逆姿态=%.1f 当前姿态=%.1f 几何=%d",
                tag ? tag : "",
                periAng * 180.0 / kPi, tangAng * 180.0 / kPi, retroAng * 180.0 / kPi,
                velAng * 180.0 / kPi, (double)g_flightData.velocityAngle,
                (double)CircBurnRotation(orbit),
                (double)RetrogradeRotation(g_flightData.velocityAngle),
                (double)AutoPilot_GetCurrentRotation(), geomOk ? 1 : 0);
}

void TickCircMoon(const OrbitDataSnapshot& orbit, double now) {
    g_auto_enabled.store(true);
    g_auto_staging_enabled.store(true);

    double R = (double)g_flightData.planetRadius;
    double rNow = R + (double)g_flightData.altitude;
    // 换天体后上一帧的半径来自另一个 SOI（地球 500km vs 月球 2400km），
    // 拿它比大小会把“进 SOI”误判成“正在远离近点”，进而算出“距近点=0”立刻点火。
    bool bodyChanged = (std::strcmp(s_circBody, orbit.currentBody) != 0);
    if (bodyChanged) {
        snprintf(s_circBody, sizeof(s_circBody), "%s", orbit.currentBody);
        s_circLastRadiusTime = 0.0;
        s_circRadiusIncreasing = false;   // 刚进入 SOI 一定还在朝近点飞
    }
    if (s_circLastRadiusTime > 0.0 && now > s_circLastRadiusTime) {
        s_circRadiusIncreasing = rNow > s_circLastRadius;
    }
    s_circLastRadius = rNow;
    s_circLastRadiusTime = now;

    // 已经离开目标卫星（被甩出去/中止）就别再往下算。
    {
        TransferPlan plan;
        {
            std::lock_guard<std::mutex> lock(s_mutex);
            plan = s_plan;
        }
        if (plan.targetBody[0] && orbit.currentBody[0] &&
            std::strcmp(orbit.currentBody, plan.targetBody) != 0) {
            Abort("已离开目标卫星 SOI");
            return;
        }
    }

    // 姿态/减速所需的实时量先算出来：撞击救援与“边缘滑行”都要用。
    float peri = g_flightData.periapsisHeight;
    float apo  = g_flightData.apoapsisHeight;
    double mu  = (double)g_flightData.planetMass;

    double tLive = LiveTimeToPeriapsis(R, mu, (double)peri, (double)apo);

    // ★ 撞击轨道救援：近月点已低于安全高度（含负值）时，等近月点就是撞星，
    //   逆速点火也救不了——近月点由角动量 h 决定，沿轨道切线减速不改变 h，
    //   在陡峭下降段反而会把近点压得更低。唯一有效的是横向顺行加速抬高近点。
    //   抬高目标取面板配置的捕获近月点（默认 30km），抬到后再走正常近点圆化。
    double rescueRaiseTo = (double)g_transfer_capture_periapsis_km * 1000.0;
    if (!(rescueRaiseTo > 0.0)) rescueRaiseTo = 30000.0;
    if (rescueRaiseTo < 15000.0) rescueRaiseTo = 15000.0;
    if (rescueRaiseTo > 50000.0) rescueRaiseTo = 50000.0;
    double rescueTrigger = rescueRaiseTo * 0.6;
    if (rescueTrigger < 5000.0) rescueTrigger = 5000.0;
    if (s_circStartTime <= 0.0 && g_flightData.hasOrbit &&
        std::isfinite((double)peri) && (double)peri < rescueTrigger) {
        float aim = 0.0f;
        if (!TransverseProgradeRotation(orbit, aim)) aim = CircAimRotation(orbit);
        AutoPilot_SetTargetRotation(aim);
        // 姿态没转到位就先别推：推错方向会把近点毁得更彻底。
        float aimErr = std::fabs(AutoPilot_GetCurrentError());
        g_auto_throttle_target.store(aimErr <= 10.0f ? 1.0f : 0.0f);
        StopWarpIfNeeded();
        s_circRescueActive = true;
        static double s_rescueLog = 0.0;
        if (s_rescueLog <= 0.0 || now - s_rescueLog > 5.0) {
            s_rescueLog = now;
            AddDebugLog("[AutoTransfer] 撞击轨道救援：近月点=%.2fkm 高度=%.1fkm 姿态误差=%.0f°，横向顺行抬高到%.0fkm",
                        (double)peri / 1000.0, (double)g_flightData.altitude / 1000.0,
                        aimErr, rescueRaiseTo / 1000.0);
        }
        return;
    }
    if (s_circRescueActive) {
        s_circRescueActive = false;
        s_circValid = false;
        s_circPlanWaitStart = 0.0;
        AddDebugLog("[AutoTransfer] 近月点已抬到 %.2fkm，转入正常圆化", (double)peri / 1000.0);
    }

    // ★ 计划不再“一次锁死”：在进入停车转向窗口之前每帧重算。
    //   刚切 SOI 的头几帧，游戏预测还没收敛，会把“距近月点”算成 0，
    //   按旧逻辑就会在引力范围边缘直接全推力减速，轨道立刻跑偏。
    //   重算后预测一旦正常，点火时刻自然回到真实的近月点。
    // 面板“点火前准备时间”（g_transfer_align_lead_s，默认 20s）。
    // 不再有 150s 硬下限，也不再做任何“按角度/角速度估算转向时间”的换算。
    double alignLead = (double)s_alignLeadSeconds.load();
    bool needPlan = !s_circValid || (now < s_circIgnitionTime - alignLead - 2.0) ||
                    (orbit.currentSOI > 0.0 && rNow > orbit.currentSOI * 0.55);
    if (needPlan) {
        const char* reason = "";
        if (!PlanMoonCirc(orbit, now, reason)) {
            bool waiting = reason[0] && std::strstr(reason, "等待") != nullptr;
            // 进 SOI 的头几秒数据可能还是上一个天体的，不能急着判“已圆”收尾。
            bool settling = (now - s_circEnterTime) < 5.0;
            if (s_circPlanWaitStart <= 0.0) s_circPlanWaitStart = now;
            if ((waiting || settling) && now - s_circPlanWaitStart < 600.0) {
                g_auto_throttle_target.store(0.0f);
                AutoPilot_SetTargetRotation(CircAimRotation(orbit));
                // 刚进 SOI 的等待段保持 1x：这里不能再加速，否则会和游戏自己的
                // SOI 边界降速打架，船擦着卫星飞过去也不切换天体。
                StopWarpIfNeeded();
                return;
            }
            if (reason[0]) AddDebugLog("[AutoTransfer] %s，跳过圆化", reason);
            else AddDebugLog("[AutoTransfer] 轨道已接近圆形，无需圆化");
            SetPhase(AutoTransferPhase::SUCCESS);
            return;
        }
        s_circPlanWaitStart = 0.0;
        s_circValid = true;
    }

    // 只看时间：距点火时刻还有 alignLead 秒以上 → 继续 rails 加速；
    // 进入 alignLead 窗口 → 1x 等点火（转向也靠这 alignLead 秒完成）。
    // 不再看 SOI 边缘，也不看姿态误差。
    AutoPilot_SetTargetRotation(CircAimRotation(orbit));
    g_auto_throttle_target.store(0.0f);

    if (s_circStartTime <= 0.0) {
        double timeToIgn = s_circIgnitionTime - now;
        if (timeToIgn > alignLead + 2.0) {
            WarpTowardRemaining(timeToIgn - alignLead, true);
            return;
        }
        StopWarpIfNeeded();
    }

    // 原 nearPeriNow 门保持不变
    bool nearPeriNow = (s_circStartTime > 0.0) ||
        ((tLive >= 0.0) ? (tLive <= s_circBurnTime * 0.5 + 1.0)
                        : (now >= s_circIgnitionTime - 0.5));
    if (!nearPeriNow) {
        g_auto_throttle_target.store(0.0f);
        return;
    }

    if (s_circStartTime <= 0.0) {
        s_circStartTime = now;
        s_circStartSpeed = (double)g_flightData.speed;
        double rp = R + (double)g_flightData.periapsisHeight;
        double vc = rp > R ? std::sqrt(mu / rp) : 0.0;
        AddDebugLog("[AutoTransfer] 圆化点火 近点=%.1fkm 远点=%.1fkm 当前%.1fm/s 圆轨%.1fm/s 目标Δv=%.1fm/s（沿切线反向减速）",
                    peri / 1000.0, apo / 1000.0, (double)g_flightData.speed, vc, s_circDv);
        // 姿态诊断：几何切线 vs 速度逆方向，核对切线方向取反是否正确（见 LogCircAttitudeDiag）。
        LogCircAttitudeDiag(orbit, "点火");
    }

    // ★ 硬保护：近点已经降到地面以下（或船已贴地）立即停车，绝不继续减速。
    //   之前只判“远点≈近点”，近点被烧穿到地下了还在推，轨道直接撞星。
    if (s_circStartTime > 0.0 &&
        (peri <= 0.0f || (double)g_flightData.altitude <= 2000.0)) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 圆化紧急停车：近点=%.1fkm 当前高度=%.1fkm（已低于地面/贴地）",
                    peri / 1000.0, (double)g_flightData.altitude / 1000.0);
        SetPhase(AutoTransferPhase::SUCCESS);
        return;
    }

    // 熄火判据（与自动入轨圆化同一套思路，方向相反）：
    //   ① 远点与近点相差 ≤1km；② 偏心率 <0.02；
    //   ③ 在近点附近且速度已降到该高度的圆轨道速度。
    double rn = R + (double)g_flightData.altitude;
    double vCircNow = rn > R ? std::sqrt(mu / rn) : 0.0;
    bool nearPeri = std::fabs((double)g_flightData.altitude - (double)peri) <= 5000.0;
    bool circular = false;
    if (std::isfinite(apo) && std::isfinite(peri) && apo > 0.0f && (apo - peri) <= 1000.0f) {
        circular = true;
    }
    if (g_flightData.eccentricity >= 0.0 && g_flightData.eccentricity < 0.02) circular = true;
    if (nearPeri && vCircNow > 10.0 && (double)g_flightData.speed <= vCircNow * 1.002) {
        circular = true;
    }
    if (circular) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 圆化完成 近点=%.2fkm 远点=%.2fkm e=%.4f 用时=%.1fs",
                    peri / 1000.0, apo / 1000.0, (double)g_flightData.eccentricity,
                    now - s_circStartTime);
        SetPhase(AutoTransferPhase::SUCCESS);
        return;
    }

    // 远点降到“近点 × 设定百分比”（默认 110%）以内后，才把推重比限制到设定值。
    float apoPct = (g_moon_circ_apo_pct > 100.0f) ? g_moon_circ_apo_pct * 0.01f : 1.10f;
    float limitTwr = (std::isfinite(apo) && std::isfinite(peri) && peri > 0.0f &&
                      apo > 0.0f && apo <= peri * apoPct)
        ? g_moon_circ_twr : 1.0f;
    float throttle = 1.0f;
    if (g_flightData.maxTWR > 0.02f) {
        throttle = limitTwr / g_flightData.maxTWR;
        if (throttle > 1.0f) throttle = 1.0f;
        if (throttle < 0.01f) throttle = 0.01f;
    }
    // 姿态判断已按用户要求整段删除：到点火时刻就开油门，不再用姿态误差卡油门。
    g_auto_throttle_target.store(throttle);

    double dvUsed = s_circStartSpeed - (double)g_flightData.speed;
    if (now > s_circHardDeadline) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 圆化超时，停止燃烧");
        SetPhase(AutoTransferPhase::SUCCESS);
        return;
    }
    if (dvUsed > s_circDv * 1.5 + 50.0) {
        g_auto_throttle_target.store(0.0f);
        AddDebugLog("[AutoTransfer] 圆化 Δv 超支(%.0f>%.0f)，停止燃烧", dvUsed, s_circDv);
        SetPhase(AutoTransferPhase::SUCCESS);
        return;
    }
}

void TickAbort(double now) {
    TickSafetyShutdown(now);
}

void TickCleanup(double now) {
    TickSafetyShutdown(now);
    if (s_cleanupDone) {
        s_phase.store(AutoTransferPhase::IDLE);
    }
}
} // namespace

// ────── 对外接口 ──────
void AutoTransfer_Init() {
    // 把面板/配置里的提前转向量同步进状态机。每帧调用（幂等），
    // 保证玩家改完配置或重启后，不打开转移面板也能用上保存的值。
    AutoTransfer_SetAlignLeadSeconds(g_transfer_align_lead_s);
}

bool AutoTransfer_IsAutomationEnabled() {
    return SFS_AUTO_TRANSFER_ENABLE != 0;
}

void AutoTransfer_SetAlignLeadSeconds(float seconds) {
    if (!std::isfinite(seconds)) return;
    if (seconds < 0.0f) seconds = 0.0f;
    if (seconds > 300.0f) seconds = 300.0f;
    s_alignLeadSeconds.store(seconds);
}

float AutoTransfer_GetAlignLeadSeconds() {
    return s_alignLeadSeconds.load();
}

// 面板显示用：当前“点火前准备时间”（秒）。旧的“按姿态误差估算转向时间”已删除。
float AutoTransfer_GetAlignEstimateSeconds() {
    return s_alignLeadSeconds.load();
}

float AutoTransfer_GetStopAdvanceSeconds() {
    TransferPlan plan;
    {
        std::lock_guard<std::mutex> lock(s_mutex);
        plan = s_plan;
    }
    if (!plan.valid) return 0.0f;
    // 与 TickWaitWindow 同源：只用玩家设定，不再叠加估算转向。
    return (float)(ComputeTransferIgniteLead(plan) + (double)s_alignLeadSeconds.load());
}

// 月球圆化实时信息：面板直接显示“程序到底算出了什么”，不用再去翻日志。
AutoTransferCircInfo AutoTransfer_GetCircInfo() {
    AutoTransferCircInfo info;
    info.periapsisKm = g_flightData.periapsisHeight / 1000.0f;
    info.apoapsisKm = g_flightData.apoapsisHeight / 1000.0f;
    info.twrLimit = g_moon_circ_twr;
    info.dvTotal = (float)s_circDv;
    // 姿态必须用 AutoPilot 的实时角度（Rocket.GetRotation），和“自动控制→自动转向”
    // 面板同一个源。g_flightData.rotation 来自 Rigidbody2D.get_rotation 取负，
    // 与转向控制用的世界角差一个固定偏置，拿来显示姿态/算误差全是错的。
    info.currentRotation = AutoPilot_GetCurrentRotation();
    OrbitDataSnapshot snap = OrbitData_GetSnapshot();
    float tgt = CircBurnRotation(snap);
    // 撞击轨道救援期间姿态目标是“横向顺行”，不是逆速；HUD 必须显示同一方向，
    // 否则玩家会看到误差 0° 但实际船头指向完全不同。
    if (s_circRescueActive) {
        float raise = 0.0f;
        if (TransverseProgradeRotation(snap, raise)) tgt = raise;
    }
    info.targetRotation = tgt;
    double err = std::fmod((double)info.currentRotation - (double)tgt + 540.0, 360.0) - 180.0;
    info.errorDeg = (float)err;
    info.aligned = std::fabs(err) <= 5.0;
    info.valid = s_circValid;
    info.burning = s_circStartTime > 0.0;
    if (s_circValid && s_circIgnitionTime > 0.0) {
        double now = 0.0;
        if (Timewarp_GetWorldTime(now)) {
            info.timeToIgnition = (float)(s_circIgnitionTime - now);
        }
    }
    if (s_circStartTime > 0.0) {
        info.dvUsed = (float)(s_circStartSpeed - (double)g_flightData.speed);
    }
    return info;
}

bool AutoTransfer_Start() {
    if (!AutoTransfer_IsAutomationEnabled()) {
        SetError("自动转移未编译启用");
        return false;
    }
    if (AutoLaunch_IsActive()) {
        SetError("自动入轨正在运行");
        return false;
    }
    AutoTransferPhase p = s_phase.load();
    if (p != AutoTransferPhase::IDLE && p != AutoTransferPhase::SUCCESS &&
        p != AutoTransferPhase::ABORT) {
        return false;
    }
    ResetRuntime();
    SetPhase(AutoTransferPhase::PLAN);
    AddDebugLog("[AutoTransfer] 启动 e=%.3f peri=%.1fkm alt=%.1fkm dv=%.0f(valid=%d)",
                g_flightData.eccentricity, g_flightData.periapsisHeight / 1000.0,
                g_flightData.altitude / 1000.0, (double)g_flightData.dvTotal,
                g_flightData.dvValid ? 1 : 0);
    return true;
}

void AutoTransfer_Stop() {
    AutoTransferPhase p = s_phase.load();
    if (p == AutoTransferPhase::IDLE) return;
    if (p == AutoTransferPhase::CLEANUP) return;
    s_zeroThrottleSent = false;
    s_cleanupDone = false;
    SetPhase(AutoTransferPhase::CLEANUP);
    AddDebugLog("[AutoTransfer] 请求中止");
}

bool AutoTransfer_IsActive() {
    AutoTransferPhase p = s_phase.load();
    return p == AutoTransferPhase::PLAN || p == AutoTransferPhase::WAIT_WINDOW ||
           p == AutoTransferPhase::PRE_ALIGN || p == AutoTransferPhase::BURN_MAIN ||
           p == AutoTransferPhase::CRUISE || p == AutoTransferPhase::CIRC_MOON ||
           p == AutoTransferPhase::CLEANUP;
}

AutoTransferPhase AutoTransfer_GetPhase() {
    return s_phase.load();
}

const char* AutoTransfer_GetPhaseName(AutoTransferPhase phase) {
    switch (phase) {
        case AutoTransferPhase::IDLE: return "空闲";
        case AutoTransferPhase::PLAN: return "规划转移";
        case AutoTransferPhase::WAIT_WINDOW: return "等待窗口";
        case AutoTransferPhase::PRE_ALIGN: return "对准点火";
        case AutoTransferPhase::BURN_MAIN: return "转移燃烧";
        case AutoTransferPhase::CRUISE: return "滑行巡航";
        case AutoTransferPhase::SUCCESS: return "已进入目标卫星";
        case AutoTransferPhase::CIRC_MOON: return "目标卫星圆化";
        case AutoTransferPhase::ABORT: return "已中止";
        case AutoTransferPhase::CLEANUP: return "交还控制";
    }
    return "未知";
}

AutoTransferPreview AutoTransfer_GetPreview() {
    std::lock_guard<std::mutex> lock(s_mutex);
    return s_preview;
}

const char* AutoTransfer_GetLastError() {
    std::lock_guard<std::mutex> lock(s_mutex);
    return s_lastError;
}

// ────── 燃烧 HUD 数据（渲染线程只读） ──────
// 计划一旦生成就冻结：总燃烧时间 / 总 Δv 取自 s_plan，燃烧中不再改写，
// 这样 HUD 上的“总量”不会越烧越小；剩余量按实时世界时/速度推算。
// 不适用（无计划 / 非对准燃烧阶段）返回 -1，由 UI 显示 “--”。
static bool TransferHudPhaseActive() {
    AutoTransferPhase ph = s_phase.load();
    return ph == AutoTransferPhase::PRE_ALIGN || ph == AutoTransferPhase::BURN_MAIN;
}

float AutoTransfer_GetBurnTotalTime() {
    if (!TransferHudPhaseActive()) return -1.0f;
    std::lock_guard<std::mutex> lock(s_mutex);
    return s_plan.valid ? (float)s_plan.burnTime : -1.0f;
}

float AutoTransfer_GetBurnRemainingTime() {
    AutoTransferPhase ph = s_phase.load();
    double now = s_lastWorldTime.load();
    double start = s_burnStartTime.load();
    std::lock_guard<std::mutex> lock(s_mutex);
    if (!s_plan.valid) return -1.0f;
    double total = s_plan.burnTime;
    if (ph == AutoTransferPhase::BURN_MAIN && start > 0.0) {
        double remain = total - (now - start);
        return (float)(remain > 0.0 ? remain : 0.0);
    }
    if (ph == AutoTransferPhase::PRE_ALIGN) return (float)total;
    return -1.0f;
}

float AutoTransfer_GetBurnTotalDV() {
    if (!TransferHudPhaseActive()) return -1.0f;
    std::lock_guard<std::mutex> lock(s_mutex);
    return s_plan.valid ? (float)s_plan.deltaV : -1.0f;
}

float AutoTransfer_GetBurnRemainingDV() {
    AutoTransferPhase ph = s_phase.load();
    double startSpeed = s_burnStartSpeed.load();
    std::lock_guard<std::mutex> lock(s_mutex);
    if (!s_plan.valid) return -1.0f;
    double total = s_plan.deltaV;
    if (ph == AutoTransferPhase::BURN_MAIN && startSpeed > 0.0) {
        double used = (double)g_flightData.speed - startSpeed;
        if (used < 0.0) used = 0.0;
        double remain = total - used;
        return (float)(remain > 0.0 ? remain : 0.0);
    }
    if (ph == AutoTransferPhase::PRE_ALIGN) return (float)total;
    return -1.0f;
}

float AutoTransfer_GetBurnCurrentAngle() {
    return AutoPilot_GetCurrentRotation();
}

// ────── 每帧入口 ──────
void AutoTransfer_Tick(void* rocket) {
    OrbitData_Init();
    OrbitData_Tick(rocket);
    OrbitDataSnapshot orbit = OrbitData_GetSnapshot();
    double now = WorldNow(orbit);
    s_lastWorldTime.store(now);

    // 预览始终刷新（只读，不触碰控制）。转移激活后，窗口字段必须来自冻结的
    // s_plan：每帧重新 SolveDeparture 会在“本周期太近→顺延一周期”的边界上跳动，
    // 让预计点火从几十秒突然变成上千秒；控制本身早已使用冻结计划，预览也应一致。
    {
        TransferPlan frozenPlan;
        bool freezeWindow = false;
        if (AutoTransfer_IsActive()) {
            std::lock_guard<std::mutex> lock(s_mutex);
            if (s_plan.valid) {
                frozenPlan = s_plan;
                freezeWindow = true;
            }
        }

        TransferPlan previewPlan;
        const char* reason = "";
        bool ok = BuildPlan(orbit, now, previewPlan, reason);
        AutoTransferPreview p;
        FillPreview(p, previewPlan, ok, ok ? "可以开始自动行星-卫星转移" : reason);
        if (freezeWindow) {
            p.departureTime = frozenPlan.departureTime;
            p.ignitionTime = frozenPlan.ignitionTime;
        }
        PublishPreview(p);
    }

    switch (s_phase.load()) {
        case AutoTransferPhase::IDLE:        return;
        case AutoTransferPhase::PLAN:        TickPlan(orbit, now); break;
        case AutoTransferPhase::WAIT_WINDOW: TickWaitWindow(now); break;
        case AutoTransferPhase::PRE_ALIGN:   TickPreAlign(orbit, now); break;
        case AutoTransferPhase::BURN_MAIN:   TickBurnMain(orbit, now); break;
        case AutoTransferPhase::CRUISE:      TickCruise(orbit, now); break;
        case AutoTransferPhase::CIRC_MOON:   TickCircMoon(orbit, now); break;
        case AutoTransferPhase::SUCCESS:     TickSuccess(now); break;
        case AutoTransferPhase::ABORT:       TickAbort(now); break;
        case AutoTransferPhase::CLEANUP:     TickCleanup(now); break;
        default: break;
    }
}
