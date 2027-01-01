#pragma once

// ==============================================================================
// Menu.h —— 各窗口绘制入口的汇总声明
// ------------------------------------------------------------------------------
// DrawMenu 由 UIRenderer 每帧调用；其余函数由 Menu.cpp 在 DrawMenu 内依次调用。
// 每个 DrawXxx 都必须遵守同一条约定：窗口可见时用 g_show_xxx 登记命中区。
// ==============================================================================

void DrawMenu();
void DrawESP();
void DrawBuildSettings();
void DrawTexturePicker();   // ★ 声明
void DrawAutoControl();
void DrawAutoLaunchMenu();   // ★ 独立的入轨控制面板
void DrawAutoTransferMenu(); // 地月转移只读验证面板
void DrawAutoLaunchHUD();    // ★ 入轨 HUD
void DrawAutoTransferHUD();  // ★ 转移燃烧 HUD