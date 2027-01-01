#pragma once
#include "Common.h"

// ==============================================================================
// FlightTelemetry.h —— 飞行遥测模块的对外接口
// ------------------------------------------------------------------------------
// 职责：定义“从游戏 il2cpp 对象采集飞行数据并写入全局 g_flightData”这一模块的
//       入口函数。真正的采集逻辑在 FlightTelemetry.cpp。
// 在整体流程中的位置：
//   FlightHooks 拦截到玩家火箭的 Update -> 调用 FlightTelemetry_Tick(rocket)
//   -> 刷新 g_flightData -> MenuFlightTelemetry 读取 g_flightData 绘制面板。
// 关键约定：
//   * 所有 Tick/Init 都设计为可重复调用（幂等），Hook 每帧都会调一次。
//   * 数据单位：质量用吨(t)，推力在 g_flightData 中已换算为 kN，
//     速度 m/s，高度 m，角度为度(°)，Δv 为 m/s。
// ==============================================================================

// 初始化：缓存 il2cpp 类/字段/方法指针，并顺带安装飞行 Hook。首次调用后才真正工作。
void FlightTelemetry_Init();
// 主采集入口：由 Hook 在玩家火箭 Update 中每帧调用，externalRocket 即火箭实例指针。
// 内部做了降频（每 6 帧一次）与异常保护（SIGSEGV/SIGBUS 兜底）。
void FlightTelemetry_Tick(void* externalRocket);
// 强制下一次 Tick 立即刷新（跳过降频），供 UI 的“刷新数据”按钮使用。
void FlightTelemetry_ForceUpdate();
// 重置所有缓存与 g_flightData（切场景/火箭消失/重新进入飞行时调用）。
// 注意：只允许在已附着 il2cpp 的线程（游戏线程 / 后台轮询线程）调用，
// 渲染线程不要调——内部会释放 GCHandle。
void FlightTelemetry_ResetCache();
// 后台线程的心跳看护：游戏暂停时 Rocket.Update 不再执行，心跳会断，
// UI 就会把“暂停”误判成“不在飞行”而清空面板。这里在暂停期间代刷心跳，
// 让面板保持暂停前最后一帧的数据。由 BuildPoller 的常驻线程定期调用。
void FlightTelemetry_SafeUpdate();
// 记录“玩家火箭仍然存活”的时间戳，供 UI 判断当前是否处于飞行中。
void FlightTelemetry_NotifyRocketAlive();
// 查询距上次存活通知是否在 timeoutSec 秒内；用于区分“在飞行”与“已回菜单”。
bool FlightTelemetry_IsRocketRecentlyAlive(double timeoutSec);