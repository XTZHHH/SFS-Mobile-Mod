// =============================================================================
// AutoLaunch.h —— 自动入轨状态机对外接口
//
// AutoLaunchPhase 是状态机的全部合法状态，实际推进在 AutoLaunch.cpp 的
// AutoLaunch_Tick() 里按阶段分发。UI 只通过本头文件的接口启动/停止/调参/读状态。
//
// 单位约定：高度/距离 m，速度 m/s，角度 °，时间 s，TWR 为无量纲比值。
// 面板上的 km、百分数在 MenuAutoControl.cpp 里换算后再传给下面的 setter。
//
// 使用顺序：
//   AutoLaunch_Init()（幂等）→ 若干 SetXxx() 调参 → AutoLaunch_Start()
//   → 主循环每帧 AutoLaunch_Tick() → 用 IsActive/GetPhase/GetLastError 观察
//   → AutoLaunch_Stop() 或进入 COMPLETE/ABORT。
//
// 查询接口约定：GetStageDvRemaining / GetBurnRemainingTime 在“无数据/不适用”时
// 返回 -1，UI 应显示 “--”，不要把 -1 当成真实数值。
// =============================================================================
#pragma once

enum class AutoLaunchPhase {
    IDLE = 0,
    VERTICAL_ASCENT,
    GRAVITY_TURN,
    ORBIT_INSERTION,
    COAST_TO_APO,
    PRE_ALIGN,
    CIRCULARIZATION_BURN,
    COMPLETE,
    ABORT
};

void AutoLaunch_Init();
void AutoLaunch_Tick();

bool AutoLaunch_Start();
void AutoLaunch_Stop();

bool AutoLaunch_IsActive();
AutoLaunchPhase AutoLaunch_GetPhase();
const char* AutoLaunch_GetPhaseName(AutoLaunchPhase p);
const char* AutoLaunch_GetLastError();

void  AutoLaunch_SetTargetAltitude(float alt);
void  AutoLaunch_SetStartTurnAltitude(float alt);
void  AutoLaunch_SetTurnCurve(float k);
void  AutoLaunch_SetMaxTurnRate(float degPerSec);
void  AutoLaunch_SetTargetTWR(float twr);
void  AutoLaunch_SetLaunchDirection(int dir);
void  AutoLaunch_SetTolerance(float altTol);
void  AutoLaunch_SetBurnLeadTime(float seconds);
void  AutoLaunch_SetMaxLeadTime(float seconds);
void  AutoLaunch_SetAutoWarpEnabled(bool enabled);

float AutoLaunch_GetTargetAltitude();
float AutoLaunch_GetStartTurnAltitude();
float AutoLaunch_GetTurnCurve();
float AutoLaunch_GetMaxTurnRate();
float AutoLaunch_GetTargetTWR();
int   AutoLaunch_GetLaunchDirection();
float AutoLaunch_GetTolerance();
float AutoLaunch_GetBurnLeadTime();
float AutoLaunch_GetMaxLeadTime();
bool  AutoLaunch_GetAutoWarpEnabled();
float AutoLaunch_GetCircBurnDV();
float AutoLaunch_GetCircBurnTime();

bool  AutoLaunch_IsPlanReady();
float AutoLaunch_GetPlannedBurnDV();
float AutoLaunch_GetPlannedBurnTime();
float AutoLaunch_GetPlannedBurnRotation();
float AutoLaunch_GetRemainingBurnTime();
void AutoLaunch_SetMicroApoPct(float pct);
void AutoLaunch_SetMicroTWR(float twr);

// ★ 入轨 HUD 数据
float AutoLaunch_GetPitchAngle();        // 当前俯仰角（0=竖直，90=水平）
float AutoLaunch_GetStageDvRemaining();  // 当前级剩余 Δv（读不到返回 -1）
float AutoLaunch_GetBurnRemainingTime(); // 圆化剩余燃烧时间（非燃烧阶段返回 -1）
float AutoLaunch_GetCircDvRemaining();   // 圆化剩余 Δv（实时）