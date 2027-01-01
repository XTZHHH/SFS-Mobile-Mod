// =============================================================================
// AutoPilot.h —— 姿态控制接口
//
// 两种工作模式：
//   1) 角度模式：AutoPilot_SetTargetRotation(deg)，转到并锁定在指定角度；
//   2) 角速度模式：AutoPilot_SetRateTarget(dps, ref)，直接跟踪目标角速度，
//      供重力转弯这种“目标一直在动”的场景使用。
// 任意模式都会在 AutoPilot_ClearTarget() 后完全释放，把转向还给游戏。
//
// 角度约定：世界角，0° = 水平向东，90° = 竖直向上，范围 −180~180。
// 所有角度单位都是度，角速度 °/s，角加速度 °/s²。
//
// 实现上通过 hook 游戏的转向方法接管舵量；本头文件不暴露任何 il2cpp 细节。
// =============================================================================
#pragma once

// 初始化（找字段 + hook Rocket.GetTurnAxis）
void AutoPilot_Init();

// 接口：设置目标角度（-180~180），启动转向
void AutoPilot_SetTargetRotation(float degrees);

// 接口：角速度模式（重力转弯用）——直接跟踪目标角速度，跳过角度制动逻辑
//   degPerSec      : 目标角速度（°/s，正 = 当前角度增大方向）
//   referenceAngle : 仅用于界面显示/误差统计的参考角度
void AutoPilot_SetRateTarget(float degPerSec, float referenceAngle);
bool AutoPilot_IsRateMode();

// 接口：停止转向并解除锁定
void AutoPilot_ClearTarget();

// 查询状态
bool  AutoPilot_IsActive();          // 转向中或锁定中
bool  AutoPilot_HasArrived();        // 已进入锁定
bool  AutoPilot_IsLocked();          // ★ 新增：锁定模式（持续保持精度）
float AutoPilot_GetTargetRotation();
float AutoPilot_GetCurrentRotation();
float AutoPilot_GetAngularVelocity();
float AutoPilot_GetAccelPerUnit();   // 保留接口，返回 0

// 参数调节（已弃用，保留兼容）
void AutoPilot_SetGains(float kp, float kd);
// 当前实时姿态误差（用 Rocket.GetRotation()，不依赖 g_flightData）
float AutoPilot_GetCurrentError();