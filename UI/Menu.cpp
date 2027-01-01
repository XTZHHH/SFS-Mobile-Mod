#include "Menu.h"
#include "Common.h"
#include "MenuMain.h"
#include "MenuPartEditor.h"
#include "MenuBuildSettings.h"
#include "MenuOverlay.h"
#include "MenuFlightTelemetry.h"
#include "MenuResourceMonitor.h"
#include "MenuLog.h"
#include "MenuCommon.h"
#include "imgui.h"

// ==============================================================================
// Menu.cpp —— 每帧按固定顺序绘制所有模组窗口
// ------------------------------------------------------------------------------
// 调用位置：UIRenderer.cpp 的 eglSwapBuffers 钩子内，ImGui::NewFrame 之后、
// Render 之前。必须处于一帧之内，否则 Begin/End 会断言失败。
//
// 关键修复：
//   每帧开头统一把全部窗口 hitbox 的 active 置 false，再由各 DrawXxx 在窗口
//   实际绘制时重新注册。这样即使某个 DrawXxx 在窗口隐藏时直接 return 而没
//   清 hitbox，也不会出现"窗口关闭后看不见的矩形仍然吞触摸"的幽灵问题。
// ==============================================================================

void DrawMenu() {
    // 字体缩放必须在 NewFrame 之后、任何 Text 之前设置，才能影响本帧所有文字。
    ImGui::GetIO().FontGlobalScale = g_font_scale;

    // 先假定“本帧没有弹窗”，由真正的弹窗绘制函数去置 true。
    g_popupOpenNow.store(false);

    // ★ 预清空：所有窗口 hitbox 先置 false，再由各自 DrawXxx 在可见时重写。
    //   解决窗口隐藏后 hitbox 残留导致"看不见的矩形仍然吃触摸"的问题。
    g_hit_main_active      = false;
    g_hit_part_active      = false;
    g_hit_buildset_active  = false;
    g_hit_overlay_active   = false;
    g_hit_flight_active    = false;
    g_hit_resource_active  = false;
    g_hit_log_active       = false;
    g_hit_pad_active       = false;
    g_hit_auto_active      = false;
    g_hit_launch_active    = false;
    g_hit_transfer_active  = false;

    DrawMainMenu();
    DrawPartEditor();
    DrawTexturePicker();
    DrawBuildSettings();
    DrawOverlayMenu();
    DrawFlightTelemetry();
    DrawAutoControl();
    DrawAutoLaunchMenu();
    DrawAutoTransferMenu();
    DrawAutoLaunchHUD();
    DrawAutoTransferHUD();
    DrawResourceMonitor();
    DrawLogWindow();
    DrawNumberPadPopup();
    DrawToast();

    // 把“本帧是否有模态弹窗”同步给 TouchManager。
    g_modal_popup_active.store(g_popupOpenNow.load());
}

// 预留的 ESP/透视绘制入口（当前版本没有实现）。
void DrawESP() {}