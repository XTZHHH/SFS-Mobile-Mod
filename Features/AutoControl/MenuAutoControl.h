// =============================================================================
// MenuAutoControl.h —— 自动控制界面的三个绘制入口
//
//   DrawAutoControl()    主窗口：油门/分级/转向/时间控制；
//   DrawAutoLaunchMenu() 独立“入轨控制面板”：轨道参数、状态、启动/停止；
//   DrawAutoLaunchHUD()   屏幕顶部 HUD（仅自动入轨运行中显示）；
//   DrawAutoTransferHUD() 屏幕顶部 HUD（仅转移对准/主燃烧中显示）。
// 都由 UI 主循环每帧调用；内部会根据 g_show_xxx 标志决定是否绘制，
// 并在绘制后把窗口矩形登记到 TouchManager，保证触摸不被游戏吃掉。
// =============================================================================
#pragma once
void DrawAutoControl();
void DrawAutoLaunchMenu();   // ★ 独立的“入轨控制面板”
void DrawAutoTransferMenu(); // 地月转移只读探针与霍曼预览
void DrawAutoLaunchHUD();    // ★ 入轨 HUD（屏幕顶部）
void DrawAutoTransferHUD();  // ★ 转移燃烧 HUD（屏幕顶部）