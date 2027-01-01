#pragma once

// ==============================================================================
// FloatButton.h —— 悬浮球（可拖动、点击呼出对应窗口）
// ------------------------------------------------------------------------------
// InitFloatButton 需要有效的 GL 上下文（由 UIRenderer 在首帧调用）；
// DrawFloatButton 每帧绘制；IsTouchInFloatButton 供 TouchManager 做命中判断。
// 仅当 g_use_float_button 为 true 时生效，且窗口已打开时对应球不显示。
// ==============================================================================

// 初始化所有悬浮球纹理
void InitFloatButton();

// 绘制所有悬浮球
void DrawFloatButton();

// 判断触摸点是否在任意悬浮球内
bool IsTouchInFloatButton(float x, float y);