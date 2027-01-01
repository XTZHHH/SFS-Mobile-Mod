// =============================================================================
// AutoControl.h —— 自动油门/自动分级的全局开关与每帧入口
//
// 这四个 atomic 变量是“意图层”：
//   g_auto_enabled          是否让本模块接管油门（写入 g_auto_throttle_target）；
//   g_auto_staging_enabled  是否在检测到引擎断油后自动分级；
//   g_manual_stage_request  一次性手动分级请求，处理完自动清零；
//   g_auto_throttle_target  目标油门 0~1，由 AutoLaunch 或菜单滑块写入。
// 真正的写入发生在 AutoControl_Tick(rocket)，每帧调用一次。
//
// 用 atomic 是因为 UI 线程与游戏线程都会访问这些值。
// =============================================================================
#pragma once
#include "Common.h"
#include <atomic>

extern std::atomic<bool>  g_auto_enabled;
extern std::atomic<bool>  g_auto_staging_enabled;
extern std::atomic<bool>  g_manual_stage_request;
extern std::atomic<float> g_auto_throttle_target;

void AutoControl_Init();
void AutoControl_Tick(void* rocket);