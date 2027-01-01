#include "MenuMain.h"
#include "Common.h"
#include "MenuSettings.h"
#include "MenuCommon.h"
#include "imgui.h"
#include <cstring>

// ==============================================================================
// MenuMain.cpp —— 主菜单窗口
// ------------------------------------------------------------------------------
// 主菜单是所有功能的入口，本身不实现业务逻辑，只做三件事：
//   1) 切换各子窗口的 g_show_xxx 开关；
//   2) 提供呼出方式（音量键 / 悬浮球）与字体、主题等外观设置；
//   3) 手动保存 / 恢复默认。
//
// 注意“呼出方式”切换时必须同时做三件事：
//   - 改 g_use_float_button（模组内部判断）；
//   - SaveMenuSettings（保证重启后仍生效）；
//   - SetJavaFloatMode（通知 Java 层，决定音量键是否拦截）。
// 少做最后一步会导致 Java 侧仍按旧模式拦截按键。
//
// 位置/尺寸采用“首次自动居中，之后跟随用户拖动”的模式：
// g_main_menu_inited 为 false 时才按屏幕比例裁剪并居中，随后置 true。
// 登记命中区时同样传 g_show_menu，而不是 Begin 的返回值。
// ==============================================================================

extern void SetJavaFloatMode(bool enabled);

// ============================================================
// 预设主题数据结构
// ------------------------------------------------------------
// 每个预设包含四组 RGBA（背景/框体/按钮/文字），均为 0~1。
// 点击预设只是写入 g_theme_*，并置 g_theme_needs_apply，
// 真正的 ImGuiStyle 更新发生在下一帧 NewFrame 之前。
// ============================================================
struct ThemePreset {
    const char* name;
    float bg[4];
    float frame[4];
    float button[4];
    float text[4];
};

// 预设的整体风格（背景、框、按钮、文字）
const ThemePreset kThemePresets[] = {
    {"暗色默认", {0.10f, 0.10f, 0.10f, 0.90f}, {0.20f, 0.20f, 0.20f, 1.00f}, {0.26f, 0.59f, 0.98f, 0.80f}, {1.00f, 1.00f, 1.00f, 1.00f}},
    {"粉色",     {0.20f, 0.10f, 0.15f, 0.95f}, {0.35f, 0.20f, 0.25f, 1.00f}, {0.90f, 0.40f, 0.60f, 0.80f}, {1.00f, 0.90f, 0.95f, 1.00f}},
    {"绿色",     {0.10f, 0.15f, 0.10f, 0.95f}, {0.20f, 0.30f, 0.20f, 1.00f}, {0.30f, 0.80f, 0.40f, 0.80f}, {0.90f, 1.00f, 0.90f, 1.00f}},
    {"深海蓝",   {0.05f, 0.10f, 0.15f, 0.95f}, {0.10f, 0.20f, 0.30f, 1.00f}, {0.20f, 0.60f, 0.90f, 0.80f}, {0.80f, 0.90f, 1.00f, 1.00f}},
    {"赛博朋克", {0.08f, 0.02f, 0.12f, 0.95f}, {0.20f, 0.05f, 0.30f, 1.00f}, {0.80f, 0.10f, 0.60f, 0.80f}, {0.00f, 1.00f, 1.00f, 1.00f}},
    {"夕阳橙",   {0.20f, 0.10f, 0.05f, 0.95f}, {0.30f, 0.15f, 0.10f, 1.00f}, {0.90f, 0.50f, 0.20f, 0.80f}, {1.00f, 0.90f, 0.80f, 1.00f}},
    {"浅色模式", {0.90f, 0.90f, 0.90f, 0.95f}, {0.80f, 0.80f, 0.80f, 1.00f}, {0.30f, 0.50f, 0.80f, 0.80f}, {0.10f, 0.10f, 0.10f, 1.00f}}
};

// 按钮快捷预设色（只修改按钮和高亮色）
const ImVec4 kButtonColors[] = {
    {0.80f, 0.20f, 0.20f, 0.80f}, // 红
    {0.90f, 0.50f, 0.20f, 0.80f}, // 橙
    {0.90f, 0.80f, 0.20f, 0.80f}, // 黄
    {0.30f, 0.80f, 0.30f, 0.80f}, // 绿
    {0.20f, 0.50f, 0.90f, 0.80f}, // 蓝
    {0.60f, 0.30f, 0.90f, 0.80f}, // 紫
    {0.90f, 0.40f, 0.60f, 0.80f}, // 粉
    {0.50f, 0.50f, 0.50f, 0.80f}  // 灰
};

void DrawMainMenu() {
    if (!g_show_menu) {
        // 主菜单隐藏时撤销命中区，否则会一直吞掉屏幕左侧的触摸。
        g_hit_main_active = false;
        return;
    }

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;

    // 首次显示：按屏幕裁剪尺寸并居中。设置 inited 后不再干预，
    // 避免每帧把用户拖动的位置覆盖回中心。
    if (!g_main_menu_inited && displaySize.x > 0 && displaySize.y > 0) {
        float w = g_main_menu_size.x;
        float h = g_main_menu_size.y;
        if (w > displaySize.x * 0.95f) w = displaySize.x * 0.95f;
        if (h > displaySize.y * 0.95f) h = displaySize.y * 0.95f;
        g_main_menu_size = ImVec2(w, h);
        g_main_menu_pos = ImVec2((displaySize.x - w) / 2.0f, (displaySize.y - h) / 2.0f);
        g_main_menu_inited = true;
    }

    ImGui::SetNextWindowSize(g_main_menu_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_main_menu_pos, ImGuiCond_FirstUseEver);

    bool open = ImGui::Begin("SFSMod", &g_show_menu);
    if (open) {
        g_main_menu_pos = ImGui::GetWindowPos();
        g_main_menu_size = ImGui::GetWindowSize();

        ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1.0f), "音量上 = 显隐菜单");
        ImGui::Separator();
        ImGui::Text("FPS: %.1f", displayFPS);
        ImGui::Separator();

        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 呼出方式 ===");
        // 用 RadioButton 的选中态反推点击（!!g_use_float_button）：
        // 这样无需额外维护两个互斥的 bool。切换时立即保存并通知 Java。
        if (ImGui::RadioButton("音量键呼出", !g_use_float_button)) {
            if (g_use_float_button) {
                g_use_float_button = false;
                SaveMenuSettings();
                SetJavaFloatMode(false);
            }
        }
        ImGui::SameLine();
        if (ImGui::RadioButton("悬浮球呼出", g_use_float_button)) {
            if (!g_use_float_button) {
                g_use_float_button = true;
                SaveMenuSettings();
                SetJavaFloatMode(true);
            }
        }
        if (g_use_float_button) {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "提示: 屏幕上的 M 按钮可拖动");
        }
        ImGui::Separator();

        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 功能板块 ===");
        ImGui::Checkbox("零件编辑器", &g_show_part_editor);
        ImGui::Checkbox("建造设置",   &g_show_build_settings);
        ImGui::Checkbox("图片覆盖",   &g_show_overlay_menu);
        ImGui::Checkbox("飞行数据",   &g_show_flight_telemetry);
        ImGui::Checkbox("自动控制",   &g_show_auto_control);
        ImGui::Checkbox("资源监控",   &g_show_resource_monitor);
        ImGui::Checkbox("日志显示",   &g_show_log_window);
        ImGui::Separator();

        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 字体 ===");
        ImGui::Text("字体缩放: %.2f", g_font_scale);
        ImGui::SetNextItemWidth(-1.0f);
        ImGui::SliderFloat("##font", &g_font_scale, 0.8f, 2.5f, "");
        ImGui::Separator();

        // ★ 界面主题色
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 预设风格 ===");
        
        // 预设按钮排成每行 3 个：用 SameLine 控制换行，
        // 同时避免最后一个按钮后面多一个空位导致布局跳动。
        float btnW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 2.0f) / 3.0f;
        for (int i = 0; i < IM_ARRAYSIZE(kThemePresets); i++) {
            const auto& p = kThemePresets[i];
            if (ImGui::Button(p.name, ImVec2(btnW, 0))) {
                memcpy(g_theme_bg, p.bg, sizeof(p.bg));
                memcpy(g_theme_frame, p.frame, sizeof(p.frame));
                memcpy(g_theme_button, p.button, sizeof(p.button));
                memcpy(g_theme_text, p.text, sizeof(p.text));
                g_theme_needs_apply = true;
            }
            if ((i + 1) % 3 != 0 && i != IM_ARRAYSIZE(kThemePresets) - 1) {
                ImGui::SameLine();
            }
        }
        
        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 快捷按钮色 ===");
        ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f), "点击下方色块直接改变按钮颜色");
        
        float colorBtnW = (ImGui::GetContentRegionAvail().x - ImGui::GetStyle().ItemSpacing.x * 3.0f) / 4.0f;
        float colorBtnH = ImGui::GetFrameHeight() * 1.5f; 
        if (colorBtnH < 45.0f) colorBtnH = 45.0f;

        // 色块按钮：把文字 alpha 设为 0（透明）只留色块本身，
        // 这样按钮宽度可以更紧凑，也避免文字颜色与底色冲突。
        for (int i = 0; i < IM_ARRAYSIZE(kButtonColors); i++) {
            ImGui::PushStyleColor(ImGuiCol_Button, kButtonColors[i]);
            ImGui::PushStyleColor(ImGuiCol_ButtonHovered, kButtonColors[i]);
            ImGui::PushStyleColor(ImGuiCol_ButtonActive, kButtonColors[i]);
            ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(0,0,0,0)); 
            
            char label[32];
            snprintf(label, sizeof(label), "##col%d", i);
            if (ImGui::Button(label, ImVec2(colorBtnW, colorBtnH))) {
                g_theme_button[0] = kButtonColors[i].x;
                g_theme_button[1] = kButtonColors[i].y;
                g_theme_button[2] = kButtonColors[i].z;
                g_theme_button[3] = kButtonColors[i].w;
                g_theme_needs_apply = true;
            }
            ImGui::PopStyleColor(4);

            if ((i + 1) % 4 != 0) {
                ImGui::SameLine();
            }
        }

        ImGui::Spacing();
        if (ImGui::TreeNode("自定义微调颜色")) {
            bool changed = false;
            ImGui::TextColored(ImVec4(0.8f,0.8f,0.8f,1), "背景色:");
            changed |= ImGui::SliderFloat("##bgR", &g_theme_bg[0], 0.0f, 1.0f, "R %.2f");
            changed |= ImGui::SliderFloat("##bgG", &g_theme_bg[1], 0.0f, 1.0f, "G %.2f");
            changed |= ImGui::SliderFloat("##bgB", &g_theme_bg[2], 0.0f, 1.0f, "B %.2f");
            ImGui::Spacing();
            ImGui::TextColored(ImVec4(0.8f,0.8f,0.8f,1), "按钮色:");
            changed |= ImGui::SliderFloat("##btR", &g_theme_button[0], 0.0f, 1.0f, "R %.2f");
            changed |= ImGui::SliderFloat("##btG", &g_theme_button[1], 0.0f, 1.0f, "G %.2f");
            changed |= ImGui::SliderFloat("##btB", &g_theme_button[2], 0.0f, 1.0f, "B %.2f");
            if (changed) g_theme_needs_apply = true;
            ImGui::TreePop();
        }

        ImGui::Separator();
        ImGui::Spacing();
        if (ImGui::Button("保存设置", ImVec2(-1, 0))) {
            SaveMenuSettings();
            ShowToast("设置已保存", 1.5);
        }
        if (ImGui::Button("恢复默认", ImVec2(-1, 0))) {
            // 只重置“布局与外观”相关项，不动功能开关 g_show_*，
            // 避免用户点一下就把正在看的窗口全部关掉。
            // 各窗口的 inited 置 false，让它们在下一帧重新居中。
            g_font_scale = 1.3f;
            g_step_scale = 0.1f;
            g_step_pos = 0.5f;
            g_step_rot = 15.0f;
            g_step_var = 0.1f;
            g_main_menu_size = ImVec2(340.0f, 420.0f);
            g_part_editor_size = ImVec2(500.0f, 700.0f);
            g_build_settings_size = ImVec2(420.0f, 520.0f);
            g_log_size = ImVec2(600.0f, 300.0f);
            g_main_menu_inited = false;
            g_part_editor_inited = false;
            g_build_settings_inited = false;
            g_log_inited = false;
            
            const auto& p = kThemePresets[0];
            memcpy(g_theme_bg, p.bg, sizeof(p.bg));
            memcpy(g_theme_frame, p.frame, sizeof(p.frame));
            memcpy(g_theme_button, p.button, sizeof(p.button));
            memcpy(g_theme_text, p.text, sizeof(p.text));
            g_theme_needs_apply = true;
        }

        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.9f, 0.7f, 0.3f, 1.0f), "作者: World-DD");
        ImGui::TextColored(ImVec4(0.8f, 0.5f, 0.5f, 1.0f), "请勿用于交易、诈骗等非法用途");
    }

    // 命中区使用 g_show_menu（而非 open）：窗口折叠时仍可点击标题栏展开。
    RegisterMenuHitbox(g_show_menu, &g_hit_main_active,
                       &g_hit_main_x, &g_hit_main_y, &g_hit_main_w, &g_hit_main_h);
    ImGui::End();
}