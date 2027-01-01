#pragma once
#include <atomic>
#include "imgui.h"

// ==============================================================================
// MenuCommon.h —— UI 公共组件接口
// ------------------------------------------------------------------------------
// 只在 UI 层使用；这些函数都必须在 ImGui 帧内（NewFrame 之后）调用，
// 因为它们会直接操作当前窗口/当前 ImGui 上下文。
// ==============================================================================

// Toast：单槽位提示。普通版在屏幕下方，顶部版用于多行信息。
void ShowToast(const char* text, double seconds);
void ShowToastTop(const char* text, double seconds);   // 屏幕顶部（多行信息）
void DrawToast();
// 立即清除“顶部”Toast（仅顶部槽位，即 HUD）。底部普通提示不受影响。
// HUD 隐藏时调用，保证它立即消失而不是等超时淡出。
void ClearTopToast();

// 数字键盘弹窗。每帧调用；内部自己处理开关与命中区。
// 注意：弹窗可见期间会置 g_modal_popup_active，触摸会被整屏拦截。
void DrawNumberPadPopup();

// 步长编辑按钮 / 快捷按钮行
// key 为写入目标：'#' 开头写模组配置，否则写零件变量（入队）。
void OpenStepEditor(const char* key, float curVal);
void StepEditButton(const char* label, const char* key, float curVal);
void AxisRowWithButtons(const char* id, const char* key, const char* label,
                        float curVal, float step, bool skipZero,
                        std::atomic<float>* localPtr);

// 可折叠区域组件
bool CollapsingSection(const char* label, bool* collapsed, ImVec4 color);

// 统一登记菜单窗口的触摸命中区。
// ★ 必须传入 g_show_xxx 这类“窗口可见标志”，而不是 ImGui::Begin 的返回值。
//   窗口被折叠/裁剪时 Begin 可能返回 false，若据此撤销命中区，触摸会整片漏给游戏，
//   表现为“点着点着突然点不了”。调用时机：窗口仍是当前窗口时（Begin 之后、End 之前）。
void RegisterMenuHitbox(bool visible, bool* active, float* x, float* y, float* w, float* h);