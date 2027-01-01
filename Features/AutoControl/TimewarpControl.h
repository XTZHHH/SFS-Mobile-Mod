// =============================================================================
// TimewarpControl.h —— 时间控制接口（加速 / 慢放 / 暂停 / 跳转转移窗口）
//
// TimewarpMode 是模组自己记录的模式，不是游戏的 timewarpIndex 编码：
//   PHYSICS 物理加速（1/2/3/5x）；RAILS 轨道加速（物理停更，倍率可到 2.5e7）；
//   SLOWMO 慢放（0.05~0.50x）；PAUSED 暂停；OFF 正常。
// 接口内部会把目标倍率映射到游戏的合法档位，调用者不需要关心 index。
//
// 重要：RAILS 下物理停止，自动入轨/自动分级在进入 RAILS 前必须先退出或关闭；
// 本模块的 SetRailsSpeedEx(speed, disableAuto) 用 disableAuto 区分“手动”与
// “AutoLaunch 内部调用”。
//
// 除 Timewarp_IsInitialized/GetMode/GetCurrentSpeed 外，所有操作都要求
// il2cpp 已就绪且当前线程已 attach，失败时返回 false。
// =============================================================================
#pragma once

enum class TimewarpMode {
    OFF = 0,
    PHYSICS = 1,
    RAILS = 2,
    SLOWMO = 3,
    PAUSED = 4
};

void Timewarp_Init();
void Timewarp_Tick();
bool Timewarp_IsInitialized();

bool Timewarp_SetPhysicsSpeed(int speed);
bool Timewarp_SetRailsSpeed(int speed);
bool Timewarp_SetRailsSpeedEx(int speed, bool disableAuto);   // ★ 新增：AutoLaunch 调用时传 false
bool Timewarp_SetSlowMotion(float speed);
bool Timewarp_Pause();
bool Timewarp_JumpToTransferWindow();
void Timewarp_Stop();
// ★ 强制把物理时间设为 1：不依赖任何缓存状态，直接写 timewarpIndex=0 并
//   SetState(speed=1, physics=true)，然后读回 timewarpSpeed 验证。
//   用于自动转移在“到达窗口前 igniteLead + alignLead 秒”必须确实退出加速的场景——
//   普通 Stop() 若当帧未生效且被标记为已停，就会一直处于加速状态。
void Timewarp_ForceNormalSpeed();

TimewarpMode Timewarp_GetMode();
double Timewarp_GetCurrentSpeed();
double Timewarp_GetMaxSpeed();
bool Timewarp_IsPhysics();
bool Timewarp_GetWorldTime(double& outTime);
bool Timewarp_IsTransferWarpActive();
bool Timewarp_CanWarp(bool showMsg);

bool Timewarp_SetSpeed(double speed, bool physics);
void Timewarp_Accelerate();
void Timewarp_Decelerate();