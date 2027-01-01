// =============================================================================
// MenuAutoControl.cpp —— 自动控制相关的 ImGui 界面
//
// 三个绘制入口，都由 UI 主循环调用：
//   DrawAutoControl()     “自动控制”主窗口：油门接管 / 自动分级 / 自动转向 / 时间控制；
//   DrawAutoLaunchMenu()  “入轨控制面板”独立窗口：目标轨道、重力转弯参数、HUD 开关、
//                         开始/停止自动入轨、实时阶段与圆化计划；
//   DrawAutoLaunchHUD()   屏幕顶部 Toast，显示俯仰角、本级剩余 Δv、圆化燃烧进度。
//
// 本文件只做“界面 + 参数下发”，不直接碰游戏内存：
//   开关 → g_auto_* 原子变量（AutoControl.cpp 消费）；
//   按钮 → AutoPilot_* / Timewarp_* / AutoLaunch_* 的公开接口。
//
// 参数同步（SyncAutoLaunchParams）：
//   界面里改的是 g_autolaunch_* 全局量，每帧统一转成 AutoLaunch 的单一来源，
//   避免“主窗口”和“独立面板”各写一份、改漏一处导致设置不生效。
//
// 最关键的一条坑：
//   所有菜单窗口在绘制结束时都必须调用 RegisterMenuHitbox() 把窗口矩形登记到
//   TouchManager。否则触摸事件会被游戏自己消费，表现就是“按钮看得见但点不动”。
//   还要注意用 g_show_xxx 可见标志判断，而不是 Begin() 的返回值：窗口折叠/裁剪时
//   Begin 返回 false，但窗口仍然占着屏幕区域。
// =============================================================================
#include "MenuAutoControl.h"
#include "AutoControl.h"
#include "AutoPilot.h"
#include "TimewarpControl.h"
#include "AutoLaunch.h"
#include "AutoTransfer.h"
#include "OrbitDataAccess.h"
#include "Common.h"
#include "MenuCommon.h"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdarg>
#include <cstring>

// 地月转移面板的显示标志/位置/命中区现在都在 Common.h + Global.cpp，
// 这样 TouchManager 才能登记它的触摸拦截（否则窗口能看见但拖不动/关不掉）。

// 角度归一化到 -180~180，仅用于界面显示（例如姿态误差），不参与控制。
static float NormalizeAngleUI(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

// 通用的一行参数控件：[-] [编辑] [+]，三等分宽度。
// “编辑”走全局的 g_edit_* 弹窗：把参数名和当前值写进去，由 MenuCommon 的
// 统一输入弹窗处理，这样所有菜单共用一套输入法/校验逻辑，不用各自写一遍。
// 返回值表示 -/+ 是否改动过，调用方一般直接忽略（参数每帧都会 sync）。
static bool EditRow(const char* id, float* value, float step, float minV, float maxV,
                    const char* editKey, const char* fmt) {
    ImGui::PushID(id);
    float sp = ImGui::GetStyle().ItemSpacing.x;
    float w = (ImGui::GetContentRegionAvail().x - sp * 2.0f) / 3.0f;

    bool changed = false;

    if (ImGui::Button("-", ImVec2(w, 0))) {
        *value -= step;
        if (*value < minV) *value = minV;
        changed = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("编辑", ImVec2(w, 0))) {
        g_edit_idx = -1;
        g_edit_var_name = editKey;
        snprintf(g_edit_buf, sizeof(g_edit_buf), fmt, *value);
        g_edit_popup_open = true;
    }
    ImGui::SameLine();
    if (ImGui::Button("+", ImVec2(w, 0))) {
        *value += step;
        if (*value > maxV) *value = maxV;
        changed = true;
    }

    ImGui::PopID();
    return changed;
}

// 自动控制窗口与独立入轨面板共用同一份参数同步。
// 以前两处各写一遍，改漏一处就会出现“面板里改了但实际不生效”。
// 注意单位：界面用 km / 百分数 / 秒，AutoLaunch 内部统一用 m / 0~1 / 秒，
// 所以这里负责 km→m、%→比例 的换算（setter 内还会再做一次防御性钳制）。
static void SyncAutoLaunchParams() {
    AutoLaunch_SetTargetAltitude(g_autolaunch_target_alt_km * 1000.0f);
    AutoLaunch_SetTolerance(g_autolaunch_alt_tol_km * 1000.0f);
    AutoLaunch_SetBurnLeadTime(g_autolaunch_burn_lead_s);
    AutoLaunch_SetMaxLeadTime(g_autolaunch_max_lead_s);
    AutoLaunch_SetStartTurnAltitude(g_autolaunch_start_turn_km * 1000.0f);
    AutoLaunch_SetTurnCurve(g_autolaunch_turn_curve);
    AutoLaunch_SetMaxTurnRate(g_autolaunch_turn_rate_max);
    AutoLaunch_SetTargetTWR(g_autolaunch_target_twr);
    AutoLaunch_SetLaunchDirection(g_autolaunch_launch_dir);
    AutoLaunch_SetMicroApoPct(g_autolaunch_micro_apo_pct);
    AutoLaunch_SetMicroTWR(g_autolaunch_micro_twr);
}

// ────── 主窗口“自动控制” ──────
// 打开时先确保时间控制/自动入轨模块已初始化（这两个 Init 都是幂等的）。
// 窗口初次显示时按屏幕大小居中；之后位置/大小用 ImGuiCond_FirstUseEver，
// 玩家拖动后不会被重置。
void DrawAutoControl() {
    Timewarp_Init();
    AutoLaunch_Init();

    if (!g_show_auto_control) {
        g_hit_auto_active = false;
        return;
    }

    SyncAutoLaunchParams();

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    if (!g_auto_control_inited && displaySize.x > 0 && displaySize.y > 0) {
        float h = 1240.0f;
        if (h > displaySize.y * 0.95f) h = displaySize.y * 0.95f;
        g_auto_control_size = ImVec2(340, h);
        g_auto_control_pos = ImVec2((displaySize.x - 340) / 2.0f, (displaySize.y - h) / 2.0f);
        g_auto_control_inited = true;
    }

    ImGui::SetNextWindowSize(g_auto_control_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_auto_control_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.9f);

    bool open = ImGui::Begin("自动控制", &g_show_auto_control);
    if (open) {
        g_auto_control_pos = ImGui::GetWindowPos();
        g_auto_control_size = ImGui::GetWindowSize();

        // ★ 快捷入口：入轨控制面板（置顶）
        if (ImGui::Button("打开入轨控制面板", ImVec2(-1.0f, 0))) {
            g_show_launch_menu = true;
        }
        if (ImGui::Button("打开行星-卫星转移", ImVec2(-1.0f, 0))) {
            g_show_transfer_menu = true;
        }
        ImGui::Separator();
        if (CollapsingSection("=== 油门接管 ===", &g_acollapse_throttle,
                              ImVec4(0.4f, 1.0f, 0.4f, 1.0f))) {
            bool en = g_auto_enabled.load();
            if (ImGui::Checkbox("启用自动驾驶油门", &en)) {
                g_auto_enabled.store(en);
            }
            ImGui::Spacing();
            float target = g_auto_throttle_target.load() * 100.0f;
            ImGui::Text("目标油门: %.0f%%", target);
            ImGui::SetNextItemWidth(-1.0f);
            if (ImGui::SliderFloat("##throttle", &target, 0.0f, 100.0f, "%.0f%%")) {
                g_auto_throttle_target.store(target / 100.0f);
            }
        }

        // ═══════════════ 自动分级 ═══════════════
        if (CollapsingSection("=== 自动分级 ===", &g_acollapse_staging,
                              ImVec4(0.4f, 1.0f, 0.4f, 1.0f))) {
            bool staging = g_auto_staging_enabled.load();
            if (ImGui::Checkbox("引擎熄火后自动分离", &staging)) {
                g_auto_staging_enabled.store(staging);
            }
            if (ImGui::Button("手动触发一次分级 (测试用)", ImVec2(-1.0f, 0.0f))) {
                g_manual_stage_request.store(true);
                ShowToast("已发送分级请求", 1.0f);
            }
        }

        // ═══════════════ 自动转向 ═══════════════
        if (CollapsingSection("=== 自动转向 ===", &g_acollapse_turning,
                              ImVec4(0.4f, 0.7f, 1.0f, 1.0f))) {
            float* v = &g_autopilot_target_angle;
            float step = g_step_rot;
            ImGui::Text("目标角度 = %.2f°  (步进 %.1f°)", *v, step);

            float sp = ImGui::GetStyle().ItemSpacing.x;
            float w = (ImGui::GetContentRegionAvail().x - sp * 2.0f) / 3.0f;

            if (ImGui::Button("-##aim_minus", ImVec2(w, 0))) {
                *v -= step;
                if (*v < -180.0f) *v += 360.0f;
            }
            ImGui::SameLine();
            if (ImGui::Button("编辑##aim_edit", ImVec2(w, 0))) {
                g_edit_idx = -1;
                g_edit_var_name = "#autopilot_angle";
                snprintf(g_edit_buf, sizeof(g_edit_buf), "%.2f", *v);
                g_edit_popup_open = true;
            }
            ImGui::SameLine();
            if (ImGui::Button("+##aim_plus", ImVec2(w, 0))) {
                *v += step;
                if (*v > 180.0f) *v -= 360.0f;
            }

            if (ImGui::Button("开始转向", ImVec2(-1.0f, 0.0f))) {
                AutoPilot_SetTargetRotation(g_autopilot_target_angle);
                ShowToast("开始转向", 1.0f);
            }

            if (AutoPilot_IsLocked()) {
                float err = AutoPilot_GetCurrentRotation() - AutoPilot_GetTargetRotation();
                ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                    "已锁定: %.3f° / 目标 %.2f°",
                    AutoPilot_GetCurrentRotation(), AutoPilot_GetTargetRotation());
                ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                    "误差: %+.4f°", err);
                if (ImGui::Button("解除锁定", ImVec2(-1.0f, 0.0f))) {
                    AutoPilot_ClearTarget();
                }
            } else if (AutoPilot_IsActive()) {
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f),
                    "转向中: 当前 %.2f° / 目标 %.2f°",
                    AutoPilot_GetCurrentRotation(), AutoPilot_GetTargetRotation());
                ImGui::Text("角速度: %.2f °/s", AutoPilot_GetAngularVelocity());
                if (ImGui::Button("停止转向", ImVec2(-1.0f, 0.0f))) {
                    AutoPilot_ClearTarget();
                }
            } else {
                ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "未启动");
            }
        }

        // ═══════════════ 时间控制 ═══════════════
        if (CollapsingSection("=== 时间控制 ===", &g_acollapse_time,
                              ImVec4(1.0f, 0.6f, 0.8f, 1.0f))) {
            if (!Timewarp_IsInitialized()) {
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "时间控制未初始化");
            } else {
                TimewarpMode mode = Timewarp_GetMode();
                double curSpeed = Timewarp_GetCurrentSpeed();

                const char* modeName = "正常";
                ImVec4 modeColor(0.5f, 0.5f, 0.5f, 1.0f);
                if (mode == TimewarpMode::PHYSICS)      { modeName = "物理加速"; modeColor = ImVec4(0.4f, 0.8f, 1.0f, 1.0f); }
                else if (mode == TimewarpMode::RAILS)   { modeName = "时间加速"; modeColor = ImVec4(1.0f, 0.8f, 0.4f, 1.0f); }
                else if (mode == TimewarpMode::SLOWMO)  { modeName = "慢放";     modeColor = ImVec4(0.6f, 1.0f, 0.8f, 1.0f); }
                else if (mode == TimewarpMode::PAUSED)  { modeName = "暂停";     modeColor = ImVec4(1.0f, 0.4f, 0.4f, 1.0f); }

                ImGui::TextColored(modeColor, "当前: %.2fx [%s]", curSpeed, modeName);
                ImGui::Spacing();

                static int s_physSlider = 3;
                ImGui::Text("物理加速（1/2/3/5x）:");
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderInt("##phys_slider", &s_physSlider, 1, 5, "%dx");
                if (ImGui::IsItemDeactivatedAfterEdit()) {
                    if (Timewarp_SetPhysicsSpeed(s_physSlider)) {
                        char buf[64];
                        snprintf(buf, sizeof(buf), "物理加速 -> %.0fx", Timewarp_GetCurrentSpeed());
                        ShowToast(buf, 1.0f);
                    } else {
                        ShowToast("物理加速条件不满足", 1.5f);
                    }
                }

                static int s_railsSlider = 10;
                ImGui::Text("时间加速（1-100x）:");
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderInt("##rails_slider", &s_railsSlider, 1, 100, "%dx");
                if (ImGui::IsItemDeactivatedAfterEdit()) {
                    if (Timewarp_SetRailsSpeed(s_railsSlider)) {
                        char buf[64];
                        snprintf(buf, sizeof(buf), "时间加速 -> %.0fx", Timewarp_GetCurrentSpeed());
                        ShowToast(buf, 1.0f);
                    }
                }

                static float s_slowSlider = 0.25f;
                ImGui::Text("慢放（0.05x - 0.50x）:");
                ImGui::SetNextItemWidth(-1);
                ImGui::SliderFloat("##slow_slider", &s_slowSlider, 0.05f, 0.50f, "%.2fx");
                if (ImGui::IsItemDeactivatedAfterEdit()) {
                    if (Timewarp_SetSlowMotion(s_slowSlider)) {
                        char buf[64];
                        snprintf(buf, sizeof(buf), "慢放 %.2fx", s_slowSlider);
                        ShowToast(buf, 1.0f);
                    }
                }

                ImGui::Spacing();
                if (ImGui::Button("跳到转移窗口", ImVec2(-1.0f, 0))) {
                    if (Timewarp_JumpToTransferWindow()) {
                        ShowToast("正在跳转到转移窗口", 1.0f);
                    } else {
                        ShowToast("当前无转移窗口", 1.5f);
                    }
                }

                ImGui::Spacing();
                if (mode == TimewarpMode::PAUSED) {
                    if (ImGui::Button("恢复", ImVec2(-1.0f, 0))) {
                        Timewarp_Stop();
                        ShowToast("已恢复", 1.0f);
                    }
                } else {
                    if (ImGui::Button("暂停", ImVec2(-1.0f, 0))) {
                        if (Timewarp_Pause()) ShowToast("已暂停", 1.0f);
                    }
                }

                if (mode != TimewarpMode::OFF) {
                    if (ImGui::Button("恢复正常 1x", ImVec2(-1.0f, 0))) {
                        Timewarp_Stop();
                        ShowToast("已恢复正常", 1.0f);
                    }
                }
            }
        }

        // ═══════════════ 状态汇总 ═══════════════
        ImGui::Separator();
        bool anyActive = g_auto_enabled.load()
                      || g_auto_staging_enabled.load()
                      || AutoPilot_IsActive()
                      || (Timewarp_IsInitialized() && Timewarp_GetMode() != TimewarpMode::OFF);
        if (anyActive) {
            if (g_auto_enabled.load())
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "油门: 正在接管");
            if (g_auto_staging_enabled.load())
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "分级: 已启用");
            if (AutoPilot_IsActive())
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "转向: 运行中");
            if (Timewarp_IsInitialized() && Timewarp_GetMode() != TimewarpMode::OFF)
                ImGui::TextColored(ImVec4(1.0f, 0.8f, 0.2f, 1.0f), "时间: %.2fx",
                    Timewarp_GetCurrentSpeed());
        } else {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "状态: 全部未接管");
        }
    }

    // 窗口可见时把矩形登记给 TouchManager：触摸落在窗口内就会被拦截，
    // 不再透传给游戏。窗口关闭时 RegisterMenuHitbox 会把 active 置 false。
    RegisterMenuHitbox(g_show_auto_control, &g_hit_auto_active,
                       &g_hit_auto_x, &g_hit_auto_y, &g_hit_auto_w, &g_hit_auto_h);
    ImGui::End();
}

// ============================================================
// ★ 独立的“入轨控制面板”（从自动控制的“自动入轨”里点开）
// 与主窗口解耦：主窗口关掉后本面板仍然可用，所以这里自己再做一次参数同步。
// ============================================================
void DrawAutoLaunchMenu() {
    if (!g_show_launch_menu) {
        g_hit_launch_active = false;
        return;
    }

    AutoLaunch_Init();

    // 参数同步（主菜单关闭时也不影响独立面板）
    SyncAutoLaunchParams();

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    if (!g_launch_menu_inited && displaySize.x > 0 && displaySize.y > 0) {
        float w = 340.0f;
        float h = 620.0f;
        if (w > displaySize.x * 0.95f) w = displaySize.x * 0.95f;
        if (h > displaySize.y * 0.95f) h = displaySize.y * 0.95f;
        g_launch_menu_size = ImVec2(w, h);
        g_launch_menu_pos = ImVec2((displaySize.x - w) / 2.0f, (displaySize.y - h) / 2.0f);
        g_launch_menu_inited = true;
    }

    ImGui::SetNextWindowSize(g_launch_menu_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_launch_menu_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.92f);

    bool open = ImGui::Begin("入轨控制面板", &g_show_launch_menu);
    if (open) {
        g_launch_menu_pos = ImGui::GetWindowPos();
        g_launch_menu_size = ImGui::GetWindowSize();

        // ── 轨道与时间参数 ──
        static bool s_col_launch_params = false;
        if (CollapsingSection("=== 轨道参数 ===", &s_col_launch_params,
                              ImVec4(0.6f, 1.0f, 0.6f, 1.0f))) {
            ImGui::Text("目标轨道高度 = %.1f km", g_autolaunch_target_alt_km);
            EditRow("target_alt", &g_autolaunch_target_alt_km,
                    1.0f, 20.0f, 1000.0f,
                    "#launch_target_alt", "%.1f");

            ImGui::Text("完成容差 = %.2f km", g_autolaunch_alt_tol_km);
            EditRow("alt_tol", &g_autolaunch_alt_tol_km,
                    0.1f, 0.05f, 5.0f,
                    "#launch_alt_tol", "%.2f");

            ImGui::Text("准备时间 = %.1f s", g_autolaunch_burn_lead_s);
            EditRow("burn_lead", &g_autolaunch_burn_lead_s,
                    1.0f, 1.0f, 60.0f,
                    "#launch_burn_lead", "%.1f");

            ImGui::Text("最大提前点火时间 = %.1f s", g_autolaunch_max_lead_s);
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f),
                "圆化会自动提前半个燃烧时长（至少按 60s 上限放宽）");
            EditRow("max_lead", &g_autolaunch_max_lead_s,
                    1.0f, 1.0f, 120.0f,
                    "#launch_max_lead", "%.1f");

            ImGui::Text("微调开始高度比例 = %.1f%%", g_autolaunch_micro_apo_pct);
            EditRow("micro_apo_pct", &g_autolaunch_micro_apo_pct, 1.0f, 50.0f, 99.0f,
                    "#launch_micro_apo_pct", "%.1f");

            ImGui::Text("微调推重比 (0.1~1.0):");
            ImGui::SetNextItemWidth(-1);
            ImGui::SliderFloat("##micro_twr", &g_autolaunch_micro_twr, 0.1f, 1.0f, "%.2f");
        }

        // ── 重力转弯参数 ──
        static bool s_col_turn_params = false;
        if (CollapsingSection("=== 重力转弯 ===", &s_col_turn_params,
                              ImVec4(0.4f, 0.7f, 1.0f, 1.0f))) {
            ImGui::Text("开始转弯高度 = %.2f km", g_autolaunch_start_turn_km);
            EditRow("start_turn", &g_autolaunch_start_turn_km, 0.1f, 0.2f, 10.0f,
                    "#launch_start_turn", "%.2f");

            ImGui::Text("转弯曲线 k（0.5=sqrt 1=线性 2=平方）:");
            ImGui::SetNextItemWidth(-1);
            ImGui::SliderFloat("##turn_k", &g_autolaunch_turn_curve, 0.3f, 2.0f, "%.2f");

            ImGui::Text("最大转弯角速度 = %.1f °/s（低空按空气密度自动降低）",
                        g_autolaunch_turn_rate_max);
            EditRow("turn_rate", &g_autolaunch_turn_rate_max, 0.5f, 1.0f, 20.0f,
                    "#launch_turn_rate", "%.1f");

            ImGui::Text("目标 TWR (1.2~2.0):");
            ImGui::SetNextItemWidth(-1);
            ImGui::SliderFloat("##target_twr", &g_autolaunch_target_twr, 1.2f, 2.0f, "%.2f");

            ImGui::Text("发射方向:");
            if (ImGui::RadioButton("东##dir_e", g_autolaunch_launch_dir == 1)) {
                g_autolaunch_launch_dir = 1;
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("西##dir_w", g_autolaunch_launch_dir == -1)) {
                g_autolaunch_launch_dir = -1;
            }
        }

        // ── 屏幕 HUD ──
        // 这些勾选只决定 DrawAutoLaunchHUD 里拼接哪些字段，不影响状态机本身。
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.6f, 1.0f, 1.0f, 1.0f), "=== 屏幕 HUD ===");
        ImGui::Checkbox("启用入轨 HUD（屏幕顶部）", &g_launch_hud_enabled);
        if (g_launch_hud_enabled) {
            ImGui::Checkbox("俯仰角度", &g_launch_hud_show_pitch);
            ImGui::Checkbox("当前级剩余 Δv", &g_launch_hud_show_stage_dv);
            ImGui::Checkbox("圆化剩余/总燃烧时间", &g_launch_hud_show_burn_time);
            ImGui::Checkbox("剩余/入轨所需 Δv", &g_launch_hud_show_burn_dv);
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                "提示: 自动发射运行时以屏幕顶部 Toast 显示");
        }

        // ── 运行控制 ──
        // AutoLaunch_Start() 内部会校验目标高度/转弯高度/TWR/准备时间/遥测是否就绪，
        // 失败时通过 GetLastError() 把具体原因显示给玩家，而不是只弹“启动失败”。
        ImGui::Separator();
        if (!AutoLaunch_IsActive()) {
            if (ImGui::Button("开始自动入轨", ImVec2(-1.0f, 0))) {
                if (AutoLaunch_Start()) {
                    ShowToast("自动入轨已启动", 1.5f);
                } else {
                    char buf[128];
                    snprintf(buf, sizeof(buf), "启动失败: %s", AutoLaunch_GetLastError());
                    ShowToast(buf, 2.0f);
                }
            }
        } else {
            if (ImGui::Button("停止自动入轨", ImVec2(-1.0f, 0))) {
                AutoLaunch_Stop();
                ShowToast("已停止", 1.0f);
            }
        }

        AutoLaunchPhase ph = AutoLaunch_GetPhase();
        ImVec4 phColor(0.5f, 0.5f, 0.5f, 1.0f);
        if (ph == AutoLaunchPhase::VERTICAL_ASCENT ||
            ph == AutoLaunchPhase::GRAVITY_TURN ||
            ph == AutoLaunchPhase::ORBIT_INSERTION ||
            ph == AutoLaunchPhase::COAST_TO_APO ||
            ph == AutoLaunchPhase::PRE_ALIGN ||
            ph == AutoLaunchPhase::CIRCULARIZATION_BURN) {
            phColor = ImVec4(1.0f, 0.8f, 0.2f, 1.0f);
        } else if (ph == AutoLaunchPhase::COMPLETE) {
            phColor = ImVec4(0.4f, 1.0f, 0.4f, 1.0f);
        } else if (ph == AutoLaunchPhase::ABORT) {
            phColor = ImVec4(1.0f, 0.4f, 0.4f, 1.0f);
        }
        ImGui::TextColored(phColor, "阶段: %s", AutoLaunch_GetPhaseName(ph));

        if (ph != AutoLaunchPhase::IDLE) {
            ImGui::Text("高度: %.2f km  速度: %.1f m/s",
                g_flightData.altitude / 1000.0f, g_flightData.speed);
            if (g_flightData.hasOrbit) {
                ImGui::Text("Apo: %.2f km  Peri: %.2f km",
                    g_flightData.apoapsisHeight / 1000.0f,
                    g_flightData.periapsisHeight / 1000.0f);
            }
            if (std::isfinite(g_flightData.timeToApoapsis)) {
                ImGui::Text("到远地点: %.1f s", g_flightData.timeToApoapsis);
            }
            if (ph == AutoLaunchPhase::PRE_ALIGN) {
                float rotErr = std::fabs(NormalizeAngleUI(
                    AutoPilot_GetCurrentRotation() - AutoPilot_GetTargetRotation()));
                ImGui::TextColored(ImVec4(1.0f, 0.9f, 0.4f, 1.0f),
                    "姿态误差: %.2f°", rotErr);
            }
            if (ph == AutoLaunchPhase::CIRCULARIZATION_BURN) {
                ImGui::TextColored(ImVec4(0.4f, 0.8f, 1.0f, 1.0f),
                    "圆化 Δv: %.0f m/s  燃烧: %.1f s",
                    AutoLaunch_GetCircBurnDV(), AutoLaunch_GetCircBurnTime());
            }
            if (ph == AutoLaunchPhase::ABORT) {
                ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f),
                    "错误: %s", AutoLaunch_GetLastError());
            }
        }

        if (AutoLaunch_IsPlanReady()) {
            ImGui::Separator();
            ImGui::TextColored(ImVec4(0.6f, 1.0f, 1.0f, 1.0f), "=== 圆化计划 ===");
            ImGui::Text("点火方向: %+.1f°", AutoLaunch_GetPlannedBurnRotation());
            ImGui::Text("圆化 Δv:  %.1f m/s", AutoLaunch_GetPlannedBurnDV());
            ImGui::Text("点火时长: %.1f s", AutoLaunch_GetPlannedBurnTime());
            ImGui::Text("当前姿态: %+.1f°  偏差: %+.1f°",
                        AutoPilot_GetCurrentRotation(),
                        AutoPilot_GetCurrentError());
        }
    }

    // ★ 与其他菜单一致：按窗口可见标志登记命中区（不能用 Begin 的返回值，
    //   否则窗口被折叠/裁剪时命中区消失，触摸全部漏给游戏，表现为“突然点不动”）
    RegisterMenuHitbox(g_show_launch_menu, &g_hit_launch_active,
                       &g_hit_launch_x, &g_hit_launch_y,
                       &g_hit_launch_w, &g_hit_launch_h);
    ImGui::End();
}

// ============================================================
// 自动地月转移：第一阶段只读探针与霍曼预览，不提供点火按钮。
// ============================================================
void DrawAutoTransferMenu() {
    if (!g_show_transfer_menu) {
        g_hit_transfer_active = false;
        return;
    }
    AutoTransfer_Init();

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    if (!g_transfer_menu_inited && displaySize.x > 0 && displaySize.y > 0) {
        float w = std::min(370.0f, displaySize.x * 0.95f);
        float h = std::min(570.0f, displaySize.y * 0.95f);
        g_transfer_menu_size = ImVec2(w, h);
        g_transfer_menu_pos = ImVec2((displaySize.x - w) / 2.0f, (displaySize.y - h) / 2.0f);
        g_transfer_menu_inited = true;
    }
    ImGui::SetNextWindowSize(g_transfer_menu_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_transfer_menu_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.93f);

    bool open = ImGui::Begin("自动行星-卫星转移", &g_show_transfer_menu);
    if (open) {
        g_transfer_menu_pos = ImGui::GetWindowPos();
        g_transfer_menu_size = ImGui::GetWindowSize();
        OrbitDataSnapshot data = OrbitData_GetSnapshot();
        AutoTransferPreview plan = AutoTransfer_GetPreview();
        AutoTransferPhase phase = AutoTransfer_GetPhase();
        bool active = AutoTransfer_IsActive();

        ImGui::Text("阶段: %s", AutoTransfer_GetPhaseName(phase));
        ImGui::Text("当前天体: %s   目标: %s",
                    data.currentBody[0] ? data.currentBody : "未读取",
                    data.targetBody[0] ? data.targetBody : "未选择");
        if (!active) {
            // 目标卫星手动选择：游戏地图的 target 字段有时会停在旧目标上，
            // 点了别的卫星也不更新；这里可以明确指定当前天体的哪颗卫星。
            char satNames[16][64]{};
            int satCount = OrbitData_GetSatelliteNames(satNames, 16);
            bool hasPick = (g_transfer_target_name[0] != 0);
            bool pickHere = false;
            for (int i = 0; i < satCount; i++) {
                if (std::strcmp(g_transfer_target_name, satNames[i]) == 0) { pickHere = true; break; }
            }
            ImGui::TextColored(ImVec4(0.7f, 0.9f, 1.0f, 1.0f),
                "目标卫星（共 %d 颗，菜单里直接选，不用地图）", satCount);
            ImGui::PushID("sat_pick");
            if (ImGui::RadioButton("自动（最大卫星）", !hasPick)) {
                g_transfer_target_name[0] = 0;
            }
            for (int i = 0; i < satCount; i++) {
                bool sel = (std::strcmp(g_transfer_target_name, satNames[i]) == 0);
                if (ImGui::RadioButton(satNames[i], sel)) {
                    snprintf(g_transfer_target_name, sizeof(g_transfer_target_name), "%s", satNames[i]);
                }
            }
            ImGui::PopID();
            if (hasPick && !pickHere) {
                ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.3f, 1.0f),
                    "已选 %s（不是当前天体的卫星，暂用最大卫星）", g_transfer_target_name);
            } else if (hasPick) {
                ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f),
                    "已选: %s", g_transfer_target_name);
            }
            // 即使预览无效也允许点：点了会进入规划并在日志里写明失败原因，便于实机定位。
            if (AutoTransfer_IsAutomationEnabled()) {
                if (ImGui::Button("开始自动霍曼转移", ImVec2(-1.0f, 0.0f))) {
                    AutoTransfer_Start();
                }
            } else {
                ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "自动转移未编译启用");
            }
        } else {
            if (ImGui::Button("中止并交还控制", ImVec2(-1.0f, 0.0f))) {
                AutoTransfer_Stop();
            }
        }
        const char* err = AutoTransfer_GetLastError();
        if (err && err[0]) {
            ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.35f, 1.0f), "错误: %s", err);
        }

        // 转移燃烧 HUD 开关放在最外层：这是显示开关，各段折叠时也要能一键切换。
        ImGui::Checkbox("启用转移燃烧 HUD（屏幕顶部）", &g_transfer_hud_enabled);
        ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
            "对准/主燃烧/卫星圆化时显示：燃烧 剩余/总、Δv 剩余/总、姿态角；离开该阶段自动关闭");

        // 倒计时是实时状态，放在折叠区外面，折叠参数时仍然看得见。
        if (plan.valid && plan.departureTime > 0.0 && data.time > 0.0) {
            double toWindow = plan.departureTime - data.time;
            ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f),
                "距窗口 %.0f s   预计停加速在距窗口 %.0f s",
                toWindow, (double)AutoTransfer_GetStopAdvanceSeconds());
            ImGui::Text("距点火 %.0f s", plan.ignitionTime - data.time);
        }

        // 独立于入轨面板的提前点火时间：霍曼转移前先停车、把姿态转到顺行。
        // setter 每帧都下发（折叠时也要保持同步），只把控件本身放进可折叠区。
        AutoTransfer_SetAlignLeadSeconds(g_transfer_align_lead_s);
        static bool s_col_transfer_align = false;
        if (CollapsingSection("=== 转向与点火提前 ===", &s_col_transfer_align,
                              ImVec4(0.6f, 1.0f, 0.6f, 1.0f))) {
            ImGui::Text("点火前转向提前 = %.0f s", g_transfer_align_lead_s);
            EditRow("transfer_align_lead", &g_transfer_align_lead_s, 5.0f, 0.0f, 300.0f,
                    "#transfer_align_lead", "%.0f");
            // 停车点只用玩家设定值（不再叠加估算转向），所以这里直接显示设定，
            // 估算值仅作为“够不够转完”的提示。
            float est = AutoTransfer_GetAlignEstimateSeconds();
            ImGui::TextColored(ImVec4(0.7f, 0.8f, 1.0f, 1.0f),
                "停车后按设定转向 %.0f s 开始对准", g_transfer_align_lead_s);
            if (est > g_transfer_align_lead_s + 2.0f) {
                ImGui::TextColored(ImVec4(1.0f, 0.7f, 0.3f, 1.0f),
                    "提示：当前姿态误差约需 %.0f s 才能转完，可能点火被推迟", est);
            }
        }

        // 捕获轨道参数：一次设定后基本不动，默认折叠，避免挤占屏幕。
        // 标题里直接带当前方向/近月点，折叠状态也能一眼看到关键设置。
        static bool s_col_transfer_capture = false;
        char capHeader[96];
        snprintf(capHeader, sizeof(capHeader), "=== 卫星捕获轨道 (%s 近月点 %.0fkm) ===",
                 g_transfer_capture_direction == 1 ? "顺向" : "逆向",
                 g_transfer_capture_periapsis_km);
        if (CollapsingSection(capHeader, &s_col_transfer_capture,
                              ImVec4(0.5f, 0.85f, 1.0f, 1.0f))) {
            ImGui::Text("进入目标卫星后的绕行方向:");
            if (ImGui::RadioButton("顺向##capture_prograde", g_transfer_capture_direction == 1)) {
                g_transfer_capture_direction = 1;
            }
            ImGui::SameLine();
            if (ImGui::RadioButton("逆向##capture_retrograde", g_transfer_capture_direction == -1)) {
                g_transfer_capture_direction = -1;
            }
            ImGui::Text("近月点高度 = %.0f km", g_transfer_capture_periapsis_km);
            EditRow("transfer_capture_periapsis", &g_transfer_capture_periapsis_km,
                    10.0f, 10.0f, 2000.0f, "#transfer_capture_periapsis", "%.0f");
            ImGui::Text("末段精修推重比上限 = %.3f", g_transfer_capture_max_twr);
            EditRow("transfer_capture_twr", &g_transfer_capture_max_twr,
                    0.005f, 0.01f, 0.5f, "#transfer_capture_twr", "%.3f");
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                "主转移燃烧直接瞄准上述捕获轨道；接近熄火目标时自动限推重比精修");
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                "方向与当前预测不一致时不会因近月点达标而熄火：改为等近月点先降到目标以下、"
                "再回升到目标以上才熄火（防止方向翻转瞬间误停成撞击轨道）");
        }

        // 圆化参数：默认折叠；标题里带开关状态和推重比，折叠时也能确认关键设置。
        static bool s_col_moon_circ = false;
        char circHeader[128];
        snprintf(circHeader, sizeof(circHeader), "=== 卫星圆化 (%s 推重比 %.3f) ===",
                 g_moon_circ_enabled ? "开" : "关", g_moon_circ_twr);
        if (CollapsingSection(circHeader, &s_col_moon_circ,
                              ImVec4(1.0f, 0.8f, 0.4f, 1.0f))) {
            ImGui::Checkbox("进入目标卫星后自动圆化（逆轨道切线减速）", &g_moon_circ_enabled);
            ImGui::Text("圆化末端推重比上限 = %.3f", g_moon_circ_twr);
            EditRow("moon_circ_twr", &g_moon_circ_twr, 0.01f, 0.02f, 1.0f,
                    "#moon_circ_twr", "%.3f");
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                "沿轨道切线反向减速；近月点前半个燃烧时间点火");
            ImGui::Text("圆化限推阈值 = 近点 × %.0f%%", g_moon_circ_apo_pct);
            EditRow("moon_circ_apo_pct", &g_moon_circ_apo_pct, 10.0f, 100.0f, 300.0f,
                    "#moon_circ_apo_pct", "%.0f");
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                "仅当远月点 ≤ 近月点×该百分比 时才限推重比，远点≈近点即熄火");
        }
        // ═══ 轨道对照小地图 ═══
        // 用模组自己读到的 position/velocity 画轨道，并把“游戏预测的近月点半径”
        // 画成参考圆。两个图对不上，就说明是模组读取/换算的问题，不是控制算法。
        {
            static bool s_mini_open = true;
            if (CollapsingSection("=== 轨道对照小地图 ===", &s_mini_open,
                                  ImVec4(0.5f, 0.9f, 1.0f, 1.0f))) {
                const double kPiM = 3.14159265358979323846;
                OrbitDataSnapshot s = OrbitData_GetSnapshot();
                float side = ImGui::GetContentRegionAvail().x;
                if (side > 360.0f) side = 360.0f;
                if (side < 120.0f) side = 120.0f;
                ImVec2 p0 = ImGui::GetCursorScreenPos();
                ImGui::Dummy(ImVec2(side, side));
                ImDrawList* dl = ImGui::GetWindowDrawList();
                dl->AddRectFilled(p0, ImVec2(p0.x + side, p0.y + side),
                                  IM_COL32(10, 14, 20, 255));
                double planetR = (double)g_flightData.planetRadius;
                double soi = s.currentSOI > 0.0 ? s.currentSOI : planetR * 20.0;
                double fit = soi;
                if (s.currentRadius > fit) fit = s.currentRadius;
                if (!(fit > 1.0)) fit = 1.0;
                float sc = (float)((side * 0.5 - 6.0) / fit);
                float cx = p0.x + side * 0.5f, cy = p0.y + side * 0.5f;
                auto P = [&](double x, double y) {
                    return ImVec2(cx + (float)(x * sc), cy - (float)(y * sc));
                };
                // 引力范围边界
                dl->AddCircle(ImVec2(cx, cy), (float)(soi * sc),
                              IM_COL32(70, 110, 150, 200), 72, 1.0f);
                if (planetR > 0.0) {
                    dl->AddCircleFilled(ImVec2(cx, cy), (float)(planetR * sc),
                                        IM_COL32(70, 70, 95, 255), 64);
                }
                double px = s.position.x, py = s.position.y;
                double vx = s.velocity.x, vy = s.velocity.y;
                double mu = s.currentMu;
                double rr = std::sqrt(px * px + py * py);
                if (mu > 0.0 && rr > 1.0 && std::isfinite(px) && std::isfinite(py)) {
                    double h = px * vy - py * vx;
                    double ex = (vy * h) / mu - px / rr;
                    double ey = (-vx * h) / mu - py / rr;
                    double ecc = std::sqrt(ex * ex + ey * ey);
                    double arg = std::atan2(ey, ex);
                    double p = h * h / mu;
                    double nuMax = (ecc < 1.0) ? kPiM : std::acos(std::max(-1.0, -1.0 / ecc)) * 0.999;
                    const int N = 240;
                    ImVec2 prev{};
                    bool have = false;
                    for (int i = 0; i <= N; ++i) {
                        double nu = -nuMax + (2.0 * nuMax) * (double)i / (double)N;
                        double rn = p / (1.0 + ecc * std::cos(nu));
                        if (!(rn > 0.0) || !std::isfinite(rn)) { have = false; continue; }
                        double a = arg + nu;
                        ImVec2 cur = P(rn * std::cos(a), rn * std::sin(a));
                        if (have) dl->AddLine(prev, cur, IM_COL32(90, 220, 130, 220), 1.5f);
                        prev = cur;
                        have = true;
                    }
                    // 模组算出的近点（黄点）
                    double rp = p / (1.0 + ecc);
                    ImVec2 peri = P(rp * std::cos(arg), rp * std::sin(arg));
                    dl->AddCircle(peri, 5.0f, IM_COL32(255, 200, 60, 255), 12, 2.0f);
                    // 飞船当前位置 + 速度方向
                    ImVec2 ship = P(px, py);
                    dl->AddCircleFilled(ship, 4.0f, IM_COL32(90, 255, 130, 255), 12);
                    double vm = std::sqrt(vx * vx + vy * vy);
                    if (vm > 1e-6) {
                        ImVec2 tip = P(px + vx / vm * fit * 0.12, py + vy / vm * fit * 0.12);
                        dl->AddLine(ship, tip, IM_COL32(255, 120, 120, 255), 2.0f);
                    }
                    ImGui::Text("模组: r=%.1fkm 近点=%.1fkm e=%.3f arg=%.1f°",
                                rr / 1000.0, (rp - planetR) / 1000.0, ecc,
                                arg * 180.0 / kPiM);
                } else {
                    ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.4f, 1.0f), "模组: 无有效轨道数据");
                }
                // 游戏预测的近月点半径（青色参考圆）
                if (s.predictedCaptureValid && planetR > 0.0) {
                    double gr = planetR + s.predictedPeriapsisHeight;
                    dl->AddCircle(ImVec2(cx, cy), (float)(gr * sc),
                                  IM_COL32(60, 220, 255, 220), 64, 1.5f);
                    ImGui::TextColored(ImVec4(0.4f, 0.9f, 1.0f, 1.0f),
                        "游戏: 近月点=%.1fkm", s.predictedPeriapsisHeight / 1000.0);
                } else {
                    ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "游戏: 无月心预测");
                }
                ImGui::Text("SOI=%.0fkm 半径=%.1fkm 比例=%.0fm/px",
                            soi / 1000.0, planetR > 0 ? planetR / 1000.0 : 0.0,
                            fit / (side * 0.5));
            }
        }
        {
            AutoTransferCircInfo ci = AutoTransfer_GetCircInfo();
            bool inCirc = AutoTransfer_GetPhase() == AutoTransferPhase::CIRC_MOON || ci.valid;
            if (inCirc) {
                ImGui::Separator();
                ImGui::TextColored(ImVec4(1.0f, 0.85f, 0.35f, 1.0f),
                    "圆化状态: %s", ci.burning ? "减速燃烧中" : "等待点火");
                ImGui::Text("近点 %.2f km   远点 %.2f km", ci.periapsisKm, ci.apoapsisKm);
                ImGui::TextColored(ci.aligned ? ImVec4(0.4f, 1.0f, 0.4f, 1.0f)
                                              : ImVec4(1.0f, 0.55f, 0.3f, 1.0f),
                    "姿态 目标 %.1f / 当前 %.1f  误差 %+.1f°",
                    ci.targetRotation, ci.currentRotation, ci.errorDeg);
                ImGui::Text("Δv 已用 %.1f / 目标 %.1f m/s", ci.dvUsed, ci.dvTotal);
                ImGui::Text("推重比上限 %.3f", ci.twrLimit);
                if (!ci.burning) {
                    ImGui::Text("距点火 %.0f s", ci.timeToIgnition);
                }
            }
        }
        if (data.predictedCaptureValid) {
            ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.5f, 1.0f),
                "游戏预测: %s  近月点 %.2f km",
                data.predictedCaptureDirection > 0 ? "顺向" : "逆向",
                data.predictedPeriapsisHeight / 1000.0);
            ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "数据源: %s",
                data.predictionFromMapPlayer ? "地图UI (MapPlayer.Trajectory)" : "火箭轨迹");
        } else {
            ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f),
                "游戏预测月心轨道: 尚未生成");
        }

        // 只读诊断数据：平时用不到，默认折叠，排查问题时再展开。
        static bool s_col_transfer_data = false;
        if (CollapsingSection("=== 轨道数据 ===", &s_col_transfer_data,
                              ImVec4(0.7f, 0.7f, 0.7f, 1.0f))) {
            ImGui::Text("出发半径: %.1f km", std::hypot(data.position.x, data.position.y) / 1000.0);
            ImGui::Text("当前天体: %s   目标卫星: %s",
                        data.currentBody[0] ? data.currentBody : "未知",
                        data.targetValid ? data.targetBody : "未识别");
            if (data.targetOrbitValid) {
                ImGui::Text("卫星轨道半径: %.1f km  (e=%.4f)",
                            data.targetOrbitRadius / 1000.0, data.targetElements.ecc);
            } else {
                ImGui::Text("卫星轨道半径: 未读取");
            }
            ImGui::Text("轨迹段 火箭/目标: %d / %d", data.currentPathCount, data.targetPathCount);
            ImGui::Text("目标 Encounter 预测: %s", data.encountersTarget ? "是" : "否");
            if (data.encountersTarget && data.encounterTime > 0.0) {
                ImGui::Text("预测进入目标卫星 SOI: %.3f h 后", (data.encounterTime - data.time) / 3600.0);
            }
        }

        static bool s_col_transfer_plan = false;
        if (CollapsingSection("=== 霍曼转移预览 ===", &s_col_transfer_plan,
                              ImVec4(0.5f, 0.85f, 1.0f, 1.0f))) {
            if (plan.valid) {
                ImGui::Text("转移 Δv: %.1f m/s", plan.deltaV);
                ImGui::Text("预计燃烧: %.1f s  提前点火: %.1f s", plan.burnTime, plan.halfBurnTime);
                ImGui::Text("预计飞行: %.3f h", plan.flightTime / 3600.0);
                ImGui::Text("预计点火: %.0f s 后", plan.ignitionTime - data.time);
                ImGui::Text("剩余 Δv 校验: %s", plan.dvSufficient ? "通过（含余量）" : "不足");
            } else {
                ImGui::Text("尚未形成有效预览");
            }
            ImGui::TextWrapped("%s", plan.reason);
        }
    }
    RegisterMenuHitbox(g_show_transfer_menu, &g_hit_transfer_active,
                       &g_hit_transfer_x, &g_hit_transfer_y,
                       &g_hit_transfer_w, &g_hit_transfer_h);
    ImGui::End();
}

// ============================================================
// ★ 入轨 HUD：用屏幕顶部 Toast 显示（仅在自动发射运行时）
// ============================================================
// 把 printf 风格的一段文本追加到缓冲区末尾（带边界检查），
// HUD 是多段可选信息拼起来的，用这个避免到处手写 strncat 的越界问题。
static void AppendFmt(char* buf, size_t cap, size_t& len, const char* fmt, ...) {
    if (len + 1 >= cap) return;
    va_list ap;
    va_start(ap, fmt);
    int w = vsnprintf(buf + len, cap - len, fmt, ap);
    va_end(ap);
    if (w > 0) {
        size_t add = (size_t)w;
        if (add > cap - len - 1) add = cap - len - 1;
        len += add;
    }
}

// 去掉末尾的空格：可选信息段之间用两个空格分隔，若最后一段被跳过，
// 行尾会留下多余空格，居中显示时会看起来偏左。
static void TrimTrailingSpaces(char* buf, size_t& len) {
    while (len > 0 && buf[len - 1] == ' ') buf[--len] = '\0';
}

// 入轨 HUD：仅在自动入轨运行中显示，每帧用 0.6 s 的短 Toast 反复刷新，
// 视觉上等效于“常驻顶部一行”，又不需要新开窗口/登记命中区（HUD 不接收触摸）。
// 第一行放姿态与动力信息（俯仰角、本级剩余 Δv），第二行放圆化进度（时间、Δv），
// 所有项都可在面板里单独开关；全关或没有有效项时直接不绘制。
void DrawAutoLaunchHUD() {
    // 用一个静态标志记录“上一帧是否在显示”：由显示转隐藏的那一帧立即
    // 清掉顶部 Toast，保证入轨完成/中止后 HUD 马上消失，而不是等超时淡出。
    static bool s_launchHudShowing = false;
    bool shouldShow = g_launch_hud_enabled && AutoLaunch_IsActive();
    if (!shouldShow) {
        if (s_launchHudShowing) {
            s_launchHudShowing = false;
            ClearTopToast();
        }
        return;
    }
    s_launchHudShowing = true;

    char line1[192] = "";
    char line2[192] = "";
    size_t n1 = 0, n2 = 0;

    // 第一行：俯仰角 + 当前级剩余 Δv
    if (g_launch_hud_show_pitch) {
        AppendFmt(line1, sizeof(line1), n1, "俯仰 %+.1f°  ", AutoLaunch_GetPitchAngle());
    }
    if (g_launch_hud_show_stage_dv) {
        float dv = AutoLaunch_GetStageDvRemaining();
        if (dv >= 0.0f) AppendFmt(line1, sizeof(line1), n1, "本级Δv %.0f m/s  ", dv);
        else            AppendFmt(line1, sizeof(line1), n1, "本级Δv --  ");
    }
    TrimTrailingSpaces(line1, n1);

    // 第二行：圆化燃烧时间 + 剩余/所需 Δv
    if (g_launch_hud_show_burn_time) {
        float total  = AutoLaunch_GetCircBurnTime();
        float remain = AutoLaunch_GetBurnRemainingTime();
        if (remain >= 0.0f) {
            AppendFmt(line2, sizeof(line2), n2, "燃烧 %.1fs / %.1fs  ", remain, total);
        } else if (total > 0.5f) {
            AppendFmt(line2, sizeof(line2), n2, "燃烧 -- / %.1fs  ", total);
        }
    }
    if (g_launch_hud_show_burn_dv) {
        float total = AutoLaunch_GetPlannedBurnDV();
        if (total > 0.5f) {
            AppendFmt(line2, sizeof(line2), n2, "Δv %.0f / %.0f m/s  ",
                      AutoLaunch_GetCircDvRemaining(), total);
        }
    }
    TrimTrailingSpaces(line2, n2);

    char text[384];
    if (n1 > 0 && n2 > 0) {
        snprintf(text, sizeof(text), "%s\n%s", line1, line2);
    } else if (n1 > 0) {
        snprintf(text, sizeof(text), "%s", line1);
    } else if (n2 > 0) {
        snprintf(text, sizeof(text), "%s", line2);
    } else {
        return;
    }
    ShowToastTop(text, 0.6);
}

// ============================================================
// ★ 地月转移 HUD：对准/主燃烧阶段在屏幕顶部显示燃烧进度
// ============================================================
// 显示内容：
//   第一行：燃烧 剩余/总（s）  Δv 剩余/总（m/s）
//   第二行：当前角度（世界角 °）  姿态误差
// 总量取自已冻结的计划（不会越烧越小），剩余量实时推算。
// 进入霍曼转移轨道（BURN_MAIN 结束 → CRUISE）后 shouldShow 变 false，
// 立即清掉顶部 Toast，实现“进入转移轨道后自动关闭 HUD”。
void DrawAutoTransferHUD() {
    static bool s_transferHudShowing = false;

    AutoTransferPhase ph = AutoTransfer_GetPhase();
    bool burnPhase = (ph == AutoTransferPhase::PRE_ALIGN ||
                      ph == AutoTransferPhase::BURN_MAIN);
    // 月球圆化阶段也走 HUD：玩家反馈“HUD 只显示霍曼转移信息”，
    // 进入月球后就没有任何进度提示了。
    bool circPhase = (ph == AutoTransferPhase::CIRC_MOON);
    bool shouldShow = g_transfer_hud_enabled && AutoTransfer_IsActive() &&
                      (burnPhase || circPhase);
    if (!shouldShow) {
        if (s_transferHudShowing) {
            s_transferHudShowing = false;
            ClearTopToast();
        }
        return;
    }
    s_transferHudShowing = true;

    char line1[192] = "";
    char line2[192] = "";
    size_t n1 = 0, n2 = 0;

    if (circPhase) {
        // 月球圆化 HUD：近点/远点/Δv/姿态，和面板同一份数据。
        AutoTransferCircInfo ci = AutoTransfer_GetCircInfo();
        AppendFmt(line1, sizeof(line1), n1, "圆化 近点 %.1fkm  远点 %.1fkm  ",
                  ci.periapsisKm, ci.apoapsisKm);
        AppendFmt(line1, sizeof(line1), n1, "Δv %.0f/%.0f m/s  ", ci.dvUsed, ci.dvTotal);
        TrimTrailingSpaces(line1, n1);
        AppendFmt(line2, sizeof(line2), n2, "%s  姿态 %.1f° 误差 %+.1f°",
                  ci.burning ? "减速中" : "等待点火", ci.currentRotation, ci.errorDeg);
        TrimTrailingSpaces(line2, n2);
        char ctext[384];
        if (n1 > 0 && n2 > 0) snprintf(ctext, sizeof(ctext), "%s\n%s", line1, line2);
        else snprintf(ctext, sizeof(ctext), "%s", n1 > 0 ? line1 : line2);
        ShowToastTop(ctext, 0.6);
        return;
    }

    float tTotal  = AutoTransfer_GetBurnTotalTime();
    float tRemain = AutoTransfer_GetBurnRemainingTime();
    if (tTotal > 0.0f) {
        AppendFmt(line1, sizeof(line1), n1, "燃烧 %.1fs / %.1fs  ",
                  (tRemain >= 0.0f ? tRemain : tTotal), tTotal);
    }

    float dvTotal  = AutoTransfer_GetBurnTotalDV();
    float dvRemain = AutoTransfer_GetBurnRemainingDV();
    if (dvTotal > 0.0f) {
        AppendFmt(line1, sizeof(line1), n1, "Δv %.0f / %.0f m/s  ",
                  (dvRemain >= 0.0f ? dvRemain : dvTotal), dvTotal);
    }
    TrimTrailingSpaces(line1, n1);

    // 误差统一按“当前 − 目标”显示，与“自动控制→自动转向”面板一致
    // （AutoPilot_GetCurrentError 是“目标 − 当前”，符号相反，直接用会看不出对不上）。
    float attErr = NormalizeAngleUI(AutoPilot_GetCurrentRotation() - AutoPilot_GetTargetRotation());
    AppendFmt(line2, sizeof(line2), n2, "角度 %+.1f°  误差 %+.1f°",
              AutoTransfer_GetBurnCurrentAngle(), attErr);
    TrimTrailingSpaces(line2, n2);

    char text[384];
    if (n1 > 0 && n2 > 0) {
        snprintf(text, sizeof(text), "%s\n%s", line1, line2);
    } else if (n1 > 0) {
        snprintf(text, sizeof(text), "%s", line1);
    } else if (n2 > 0) {
        snprintf(text, sizeof(text), "%s", line2);
    } else {
        // 没有任何可显示项（计划还没出来）：当作未显示，下一帧继续判断。
        s_transferHudShowing = false;
        ClearTopToast();
        return;
    }
    ShowToastTop(text, 0.6);
}