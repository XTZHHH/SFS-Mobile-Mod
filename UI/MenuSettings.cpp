#include "MenuSettings.h"
#include "Common.h"
#include "OverlayRenderer.h"
#include <cstdio>
#include <cstdlib>
#include <cmath>
#include <fstream>
#include <string>
#include <map>
#include <sys/stat.h>
#include <sys/types.h>

#include "PathUtils.h"

// ==============================================================================
// MenuSettings.cpp —— 菜单布局/开关/参数的持久化（sfsmod_menu.cfg）
// ------------------------------------------------------------------------------
// 文件格式：每行 "key=value"，'#' 开头为注释。选择这个格式而不是 ImGui 自带的
// ini，是因为需要保存的不仅是窗口布局，还有各功能参数（自动入轨、主题色等），
// 而且用户可以直接用文本编辑器改。
//
// 保存时机：
//   - UIRenderer 每 5 秒自动保存一次；
//   - 上下文丢失（切后台/息屏）时保存；
//   - 用户点“保存”按钮时保存。
// 全部发生在渲染线程，因此这里不对 g_* 做额外加锁。
//
// 读取策略：
//   1) 先把整个文件解析进 map（允许键顺序任意、允许旧版本缺少新键）；
//   2) 再按白名单 kLoaders 逐项应用，缺键就用默认值。
//   这样新增配置项时旧配置文件不会导致异常，删除配置项也不会报错。
//
// 健壮性：所有数值解析后都做钳制（clamp）。配置文件可能被用户手改坏，
// 或来自旧版本；若把 0/负数/超大值直接灌进相机、轨道参数，会导致游戏
// 画面翻折、除零或物理异常，所以宁可“纠正”也不能信任输入。
//
// 小坑：overlay 的图片文件名直接写进 value，如果文件名本身含 '=' 会被
// 第二次解析截断。实际使用中图片名一般不含 '='，这里不做转义。
// ==============================================================================

static std::string MenuCfgPath() {
    return SFSMod::GetModPath("sfsmod_menu.cfg");
}

static void EnsureMenuDir() {
    SFSMod::EnsureModBaseDir();
}

namespace {
// 解析器类型：统一成 const char* -> void，便于用表驱动方式批量注册。
// 表驱动的好处是“新增一项只需加一行”，不需要改读取循环。
using ParserFn = void(*)(const char*);
void ParseFloat(const char* v, float* dst)          { *dst = (float)atof(v); }
void ParseBool (const char* v, bool*  dst)          { *dst = (atoi(v) != 0); }
// 窗口位置解析 "x,y"。这里复用 inited 标志：
// 配置里出现负数（默认哨兵 -1）表示“尚未摆放”，此时置 inited=false，
// 菜单首帧便会自动居中；只有合法非负坐标才算真正初始化过。
void ParseImVec2(const char* v, ImVec2* dst, bool* inited) {
    float x = 0, y = 0;
    if (sscanf(v, "%f,%f", &x, &y) == 2) {
        *dst = ImVec2(x, y);
        if (inited) {
            if (x >= 0.0f && y >= 0.0f) *inited = true;
            else *inited = false;
        }
    }
}
// 步长必须为正：0 会让“加/减”按钮无效，负数会让方向反转，
// 因此低于 0.001 一律回落到默认步长。
void ParseStep(const char* v, float* dst, float def) {
    *dst = (float)atof(v);
    if (*dst < 0.001f) *dst = def;
}
void ParseRotationDegrees(const char* v) {
    g_rotationDegrees = (float)atof(v);
    if (g_rotationDegrees < 1.0f)   g_rotationDegrees = 90.0f;
    if (g_rotationDegrees > 360.0f) g_rotationDegrees = 360.0f;
}
void ParseLaunchTargetAlt(const char* v) {
    float x = (float)atof(v);
    if (x < 20.0f)    x = 20.0f;
    if (x > 1000.0f)  x = 1000.0f;
    g_autolaunch_target_alt_km = x;
}
void ParseLaunchAltTol(const char* v) {
    float x = (float)atof(v);
    if (x < 0.05f)  x = 0.05f;
    if (x > 5.0f)   x = 5.0f;
    g_autolaunch_alt_tol_km = x;
}
void ParseLaunchBurnLead(const char* v) {
    float x = (float)atof(v);
    if (x < 1.0f)  x = 1.0f;
    if (x > 60.0f) x = 60.0f;
    g_autolaunch_burn_lead_s = x;
}
void ParseLaunchMaxLead(const char* v) {
    float x = (float)atof(v);
    if (x < 1.0f)   x = 1.0f;
    if (x > 120.0f) x = 120.0f;
    g_autolaunch_max_lead_s = x;
}

// 自动入轨高级参数解析
void ParseLaunchStartTurn(const char* v) {
    float x = (float)atof(v);
    if (x < 0.2f)  x = 0.2f;
    if (x > 10.0f) x = 10.0f;
    g_autolaunch_start_turn_km = x;
}
void ParseLaunchTurnCurve(const char* v) {
    float x = (float)atof(v);
    if (x < 0.3f) x = 0.3f;
    if (x > 2.0f) x = 2.0f;
    g_autolaunch_turn_curve = x;
}
void ParseLaunchTurnRate(const char* v) {
    float x = (float)atof(v);
    if (x < 1.0f)  x = 1.0f;
    if (x > 20.0f) x = 20.0f;
    g_autolaunch_turn_rate_max = x;
}
void ParseLaunchTargetTWR(const char* v) {
    float x = (float)atof(v);
    if (x < 1.2f) x = 1.2f;
    if (x > 2.0f) x = 2.0f;
    g_autolaunch_target_twr = x;
}
void ParseLaunchMicroApoPct(const char* v) {
    float x = (float)atof(v);
    if (x < 50.0f) x = 50.0f;
    if (x > 99.0f) x = 99.0f;
    g_autolaunch_micro_apo_pct = x;
}
void ParseLaunchMicroTWR(const char* v) {
    float x = (float)atof(v);
    if (x < 0.1f) x = 0.1f;
    if (x > 1.0f) x = 1.0f;
    g_autolaunch_micro_twr = x;
}
void ParseTransferAlignLead(const char* v) {
    float x = (float)atof(v);
    if (x < 0.0f)   x = 0.0f;
    if (x > 300.0f) x = 300.0f;
    g_transfer_align_lead_s = x;
}
void ParseTransferCapturePeriapsis(const char* v) {
    float x = (float)atof(v);
    if (x < 10.0f)    x = 10.0f;
    if (x > 2000.0f)  x = 2000.0f;
    g_transfer_capture_periapsis_km = x;
}
void ParseTransferCaptureMaxTWR(const char* v) {
    float x = (float)atof(v);
    if (x < 0.01f) x = 0.01f;
    if (x > 0.5f)  x = 0.5f;
    g_transfer_capture_max_twr = x;
}
void ParseMoonCircTWR(const char* v) {
    float x = (float)atof(v);
    if (x < 0.02f) x = 0.02f;
    if (x > 1.0f)  x = 1.0f;
    g_moon_circ_twr = x;
}
void ParseMoonCircApoPct(const char* v) {
    float x = (float)atof(v);
    if (x < 100.0f) x = 100.0f;
    if (x > 300.0f) x = 300.0f;
    g_moon_circ_apo_pct = x;
}

// 白名单加载表。按“键 -> 解析函数”组织，顺序无关。
// 各 ParseLaunchXxx 的钳制范围必须与 MenuCommon.cpp 的 kHashEntries
// 保持一致，否则会出现“输入框允许 1000km、重载后却被改成别的值”的割裂。
struct SettingEntry { const char* key; ParserFn fn; };
const SettingEntry kLoaders[] = {
    { "font_scale",           [](const char* v){ ParseFloat(v, &g_font_scale); } },
    { "show_menu",            [](const char* v){ ParseBool(v, &g_show_menu); } },
    { "show_part_editor",     [](const char* v){ ParseBool(v, &g_show_part_editor); } },
    { "show_build_settings",  [](const char* v){ ParseBool(v, &g_show_build_settings); } },
    { "show_log_window",      [](const char* v){ ParseBool(v, &g_show_log_window); } },
    { "adapt_disabled",       [](const char* v){ g_adapt_disabled.store(atoi(v) != 0); } },
    { "rotation_degrees",     [](const char* v){ ParseRotationDegrees(v); } },
    { "step_scale",           [](const char* v){ ParseStep(v, &g_step_scale, 0.1f); } },
    { "step_pos",             [](const char* v){ ParseStep(v, &g_step_pos,   0.5f); } },
    { "step_rot",             [](const char* v){ ParseStep(v, &g_step_rot,  15.0f); } },
    { "step_var",             [](const char* v){ ParseStep(v, &g_step_var,   0.1f); } },
    { "log_auto_scroll",      [](const char* v){ ParseBool(v, &g_log_auto_scroll); } },
    { "camera_zoom_override", [](const char* v){ g_camera_zoom_override.store(atoi(v) != 0); } },
    { "camera_min_distance",  [](const char* v){ g_camera_min_distance.store((float)atof(v)); } },
    { "camera_max_distance",  [](const char* v){ g_camera_max_distance.store((float)atof(v)); } },
    { "use_float_button",     [](const char* v){ g_use_float_button = (atoi(v) != 0); } },
    { "main_menu_pos",        [](const char* v){ ParseImVec2(v, &g_main_menu_pos,       &g_main_menu_inited); } },
    { "main_menu_size",       [](const char* v){ ParseImVec2(v, &g_main_menu_size,      nullptr); } },
    { "part_editor_pos",      [](const char* v){ ParseImVec2(v, &g_part_editor_pos,     &g_part_editor_inited); } },
    { "part_editor_size",     [](const char* v){ ParseImVec2(v, &g_part_editor_size,    nullptr); } },
    { "build_settings_pos",   [](const char* v){ ParseImVec2(v, &g_build_settings_pos,  &g_build_settings_inited); } },
    { "build_settings_size",  [](const char* v){ ParseImVec2(v, &g_build_settings_size, nullptr); } },
    { "log_pos",              [](const char* v){ ParseImVec2(v, &g_log_pos,             &g_log_inited); } },
    { "log_size",             [](const char* v){ ParseImVec2(v, &g_log_size,            nullptr); } },
    { "show_overlay_menu",    [](const char* v){ g_show_overlay_menu = (atoi(v) != 0); } },
    { "overlay_pos",          [](const char* v){ ParseImVec2(v, &g_overlay_pos,  &g_overlay_inited); } },
    { "overlay_size",         [](const char* v){ ParseImVec2(v, &g_overlay_size, nullptr); } },

    { "show_flight_telemetry",[](const char* v){ g_show_flight_telemetry = (atoi(v) != 0); } },
    { "flight_pos",           [](const char* v){ ParseImVec2(v, &g_flight_pos,  &g_flight_inited); } },
    { "flight_size",          [](const char* v){ ParseImVec2(v, &g_flight_size, nullptr); } },

    { "show_auto_control",    [](const char* v){ g_show_auto_control = (atoi(v) != 0); } },
    { "auto_control_pos",     [](const char* v){ ParseImVec2(v, &g_auto_control_pos,  &g_auto_control_inited); } },
    { "auto_control_size",    [](const char* v){ ParseImVec2(v, &g_auto_control_size, nullptr); } },

    { "show_resource_monitor", [](const char* v){ g_show_resource_monitor = (atoi(v) != 0); } },
    { "resource_monitor_pos",  [](const char* v){ ParseImVec2(v, &g_resource_monitor_pos,  &g_resource_monitor_inited); } },
    { "resource_monitor_size", [](const char* v){ ParseImVec2(v, &g_resource_monitor_size, nullptr); } },

    // 自动控制菜单折叠状态
    { "acollapse_throttle", [](const char* v){ g_acollapse_throttle = (atoi(v) != 0); } },
    { "acollapse_staging",  [](const char* v){ g_acollapse_staging  = (atoi(v) != 0); } },
    { "acollapse_turning",  [](const char* v){ g_acollapse_turning  = (atoi(v) != 0); } },
    { "acollapse_time",     [](const char* v){ g_acollapse_time     = (atoi(v) != 0); } },
    { "acollapse_launch",   [](const char* v){ g_acollapse_launch   = (atoi(v) != 0); } },

    // 飞行数据折叠状态
    { "collapse_flight_rocket", [](const char* v){ g_collapse_flight_rocket = (atoi(v) != 0); } },
    { "collapse_flight_thrust", [](const char* v){ g_collapse_flight_thrust = (atoi(v) != 0); } },
    { "collapse_flight_dv",     [](const char* v){ g_collapse_flight_dv     = (atoi(v) != 0); } },
    { "collapse_flight_nav",    [](const char* v){ g_collapse_flight_nav    = (atoi(v) != 0); } },
    { "collapse_flight_orbit",  [](const char* v){ g_collapse_flight_orbit  = (atoi(v) != 0); } },
    { "collapse_flight_planet", [](const char* v){ g_collapse_flight_planet = (atoi(v) != 0); } },

    // 零件编辑器折叠状态
    { "collapse_part_scale",   [](const char* v){ g_collapse_part_scale = (atoi(v) != 0); } },
    { "collapse_part_pos",     [](const char* v){ g_collapse_part_pos = (atoi(v) != 0); } },
    { "collapse_part_rot",     [](const char* v){ g_collapse_part_rot = (atoi(v) != 0); } },
    { "collapse_part_temp",    [](const char* v){ g_collapse_part_temp = (atoi(v) != 0); } },
    { "collapse_part_vars",    [](const char* v){ g_collapse_part_vars = (atoi(v) != 0); } },
    { "collapse_part_bools",   [](const char* v){ g_collapse_part_bools = (atoi(v) != 0); } },
    { "collapse_part_strings", [](const char* v){ g_collapse_part_strings = (atoi(v) != 0); } },
    { "collapse_part_burn",    [](const char* v){ g_collapse_part_burn = (atoi(v) != 0); } },

    // 自动入轨目标参数
    { "launch_target_alt_km", [](const char* v){ ParseLaunchTargetAlt(v); } },
    { "launch_alt_tol_km",    [](const char* v){ ParseLaunchAltTol(v); } },
    { "launch_burn_lead_s",   [](const char* v){ ParseLaunchBurnLead(v); } },
    { "launch_max_lead_s",    [](const char* v){ ParseLaunchMaxLead(v); } },
    
    // 自动入轨高级参数
    { "launch_start_turn_km", [](const char* v){ ParseLaunchStartTurn(v); } },
    { "launch_turn_curve",    [](const char* v){ ParseLaunchTurnCurve(v); } },
    { "launch_turn_rate",     [](const char* v){ ParseLaunchTurnRate(v); } },
    { "launch_target_twr",    [](const char* v){ ParseLaunchTargetTWR(v); } },
    { "launch_launch_dir",    [](const char* v){ g_autolaunch_launch_dir = atoi(v) >= 0 ? 1 : -1; } },
    { "launch_micro_apo_pct", [](const char* v){ ParseLaunchMicroApoPct(v); } },
    { "launch_micro_twr",     [](const char* v){ ParseLaunchMicroTWR(v); } },

    // 地月转移
    { "transfer_align_lead_s",[](const char* v){ ParseTransferAlignLead(v); } },
    { "transfer_hud_enabled", [](const char* v){ g_transfer_hud_enabled = (atoi(v) != 0); } },
    { "transfer_capture_direction", [](const char* v){ g_transfer_capture_direction = atoi(v) >= 0 ? 1 : -1; } },
    { "transfer_target_name", [](const char* v){
        snprintf(g_transfer_target_name, sizeof(g_transfer_target_name), "%s", v ? v : "");
    } },
    { "transfer_capture_periapsis_km", [](const char* v){ ParseTransferCapturePeriapsis(v); } },
    { "transfer_capture_max_twr", [](const char* v){ ParseTransferCaptureMaxTWR(v); } },
    { "moon_circ_enabled", [](const char* v){ g_moon_circ_enabled = (atoi(v) != 0); } },
    { "moon_circ_twr", [](const char* v){ ParseMoonCircTWR(v); } },
    { "moon_circ_apo_pct", [](const char* v){ ParseMoonCircApoPct(v); } },

    // 入轨控制面板 / HUD
    { "launch_menu_pos",      [](const char* v){ ParseImVec2(v, &g_launch_menu_pos,  &g_launch_menu_inited); } },
    { "launch_menu_size",     [](const char* v){ ParseImVec2(v, &g_launch_menu_size, nullptr); } },
    { "launch_hud_enabled",   [](const char* v){ g_launch_hud_enabled = (atoi(v) != 0); } },
    { "launch_hud_pitch",     [](const char* v){ g_launch_hud_show_pitch = (atoi(v) != 0); } },
    { "launch_hud_stage_dv",  [](const char* v){ g_launch_hud_show_stage_dv = (atoi(v) != 0); } },
    { "launch_hud_burn_time", [](const char* v){ g_launch_hud_show_burn_time = (atoi(v) != 0); } },
    { "launch_hud_burn_dv",   [](const char* v){ g_launch_hud_show_burn_dv = (atoi(v) != 0); } },
    { "launch_hud_side",      [](const char* v){
        g_launch_hud_side = atoi(v);
        if (g_launch_hud_side < 0 || g_launch_hud_side > 2) g_launch_hud_side = 0;
    } },

    // 主题
    { "theme_bg_r", [](const char* v){ g_theme_bg[0] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bg_g", [](const char* v){ g_theme_bg[1] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bg_b", [](const char* v){ g_theme_bg[2] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bg_a", [](const char* v){ g_theme_bg[3] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_fm_r", [](const char* v){ g_theme_frame[0] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_fm_g", [](const char* v){ g_theme_frame[1] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_fm_b", [](const char* v){ g_theme_frame[2] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_fm_a", [](const char* v){ g_theme_frame[3] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bt_r", [](const char* v){ g_theme_button[0] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bt_g", [](const char* v){ g_theme_button[1] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bt_b", [](const char* v){ g_theme_button[2] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_bt_a", [](const char* v){ g_theme_button[3] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_tx_r", [](const char* v){ g_theme_text[0] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_tx_g", [](const char* v){ g_theme_text[1] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_tx_b", [](const char* v){ g_theme_text[2] = (float)atof(v); g_theme_needs_apply = true; } },
    { "theme_tx_a", [](const char* v){ g_theme_text[3] = (float)atof(v); g_theme_needs_apply = true; } },
};
} // namespace

// 保存配置。整个文件 trunc 重写：配置项数量固定，全量写最简单可靠，
// 也避免“删除的配置项残留在旧文件里”的问题。
// 写入失败（目录不可写）时静默返回，由 PathUtils 的日志提供线索；
// 保存属于尽力而为，不能因此阻塞渲染线程。
void SaveMenuSettings() {
    EnsureMenuDir();
    std::ofstream f(MenuCfgPath(), std::ios::trunc);
    if (!f.is_open()) return;

    f << "# SFSMod menu settings v24\n";  // 版本更新
    f << "font_scale="            << g_font_scale             << "\n";
    f << "show_menu="             << (g_show_menu            ? 1 : 0) << "\n";
    f << "show_part_editor="      << (g_show_part_editor     ? 1 : 0) << "\n";
    f << "show_build_settings="   << (g_show_build_settings  ? 1 : 0) << "\n";
    f << "show_log_window="       << (g_show_log_window      ? 1 : 0) << "\n";
    f << "adapt_disabled="        << (g_adapt_disabled.load()       ? 1 : 0) << "\n";
    f << "rotation_degrees="      << g_rotationDegrees       << "\n";
    f << "step_scale="            << g_step_scale            << "\n";
    f << "step_pos="              << g_step_pos              << "\n";
    f << "step_rot="              << g_step_rot              << "\n";
    f << "step_var="              << g_step_var              << "\n";
    f << "log_auto_scroll="       << (g_log_auto_scroll      ? 1 : 0) << "\n";
    f << "camera_zoom_override="  << (g_camera_zoom_override.load() ? 1 : 0) << "\n";
    f << "camera_min_distance="   << g_camera_min_distance.load()   << "\n";
    f << "camera_max_distance="   << g_camera_max_distance.load()   << "\n";
    f << "use_float_button="      << (g_use_float_button     ? 1 : 0) << "\n";
    f << "main_menu_pos="         << g_main_menu_pos.x       << "," << g_main_menu_pos.y       << "\n";
    f << "main_menu_size="        << g_main_menu_size.x      << "," << g_main_menu_size.y      << "\n";
    f << "part_editor_pos="       << g_part_editor_pos.x     << "," << g_part_editor_pos.y     << "\n";
    f << "part_editor_size="      << g_part_editor_size.x    << "," << g_part_editor_size.y    << "\n";
    f << "build_settings_pos="    << g_build_settings_pos.x  << "," << g_build_settings_pos.y  << "\n";
    f << "build_settings_size="   << g_build_settings_size.x << "," << g_build_settings_size.y << "\n";
    f << "log_pos="               << g_log_pos.x             << "," << g_log_pos.y             << "\n";
    f << "log_size="              << g_log_size.x            << "," << g_log_size.y            << "\n";

    f << "show_overlay_menu="     << (g_show_overlay_menu ? 1 : 0) << "\n";
    f << "overlay_pos="           << g_overlay_pos.x  << "," << g_overlay_pos.y  << "\n";
    f << "overlay_size="          << g_overlay_size.x << "," << g_overlay_size.y << "\n";

    f << "show_flight_telemetry=" << (g_show_flight_telemetry ? 1 : 0) << "\n";
    f << "flight_pos="            << g_flight_pos.x  << "," << g_flight_pos.y  << "\n";
    f << "flight_size="           << g_flight_size.x << "," << g_flight_size.y << "\n";

    f << "show_auto_control="     << (g_show_auto_control ? 1 : 0) << "\n";
    f << "auto_control_pos="      << g_auto_control_pos.x  << "," << g_auto_control_pos.y  << "\n";
    f << "auto_control_size="     << g_auto_control_size.x << "," << g_auto_control_size.y << "\n";

    f << "show_resource_monitor=" << (g_show_resource_monitor ? 1 : 0) << "\n";
    f << "resource_monitor_pos="  << g_resource_monitor_pos.x  << "," << g_resource_monitor_pos.y  << "\n";
    f << "resource_monitor_size=" << g_resource_monitor_size.x << "," << g_resource_monitor_size.y << "\n";

    // 自动控制菜单折叠状态
    f << "acollapse_throttle=" << (g_acollapse_throttle ? 1 : 0) << "\n";
    f << "acollapse_staging="  << (g_acollapse_staging  ? 1 : 0) << "\n";
    f << "acollapse_turning="  << (g_acollapse_turning  ? 1 : 0) << "\n";
    f << "acollapse_time="     << (g_acollapse_time     ? 1 : 0) << "\n";
    f << "acollapse_launch="   << (g_acollapse_launch   ? 1 : 0) << "\n";

    // 飞行数据折叠状态
    f << "collapse_flight_rocket=" << (g_collapse_flight_rocket ? 1 : 0) << "\n";
    f << "collapse_flight_thrust=" << (g_collapse_flight_thrust ? 1 : 0) << "\n";
    f << "collapse_flight_dv="     << (g_collapse_flight_dv     ? 1 : 0) << "\n";
    f << "collapse_flight_nav="    << (g_collapse_flight_nav    ? 1 : 0) << "\n";
    f << "collapse_flight_orbit="  << (g_collapse_flight_orbit  ? 1 : 0) << "\n";
    f << "collapse_flight_planet=" << (g_collapse_flight_planet ? 1 : 0) << "\n";

    // 零件编辑器折叠状态
    f << "collapse_part_scale="   << (g_collapse_part_scale ? 1 : 0) << "\n";
    f << "collapse_part_pos="     << (g_collapse_part_pos ? 1 : 0) << "\n";
    f << "collapse_part_rot="     << (g_collapse_part_rot ? 1 : 0) << "\n";
    f << "collapse_part_temp="    << (g_collapse_part_temp ? 1 : 0) << "\n";
    f << "collapse_part_vars="    << (g_collapse_part_vars ? 1 : 0) << "\n";
    f << "collapse_part_bools="   << (g_collapse_part_bools ? 1 : 0) << "\n";
    f << "collapse_part_strings=" << (g_collapse_part_strings ? 1 : 0) << "\n";
    f << "collapse_part_burn="    << (g_collapse_part_burn ? 1 : 0) << "\n";

    // 自动入轨目标参数
    f << "launch_target_alt_km=" << g_autolaunch_target_alt_km << "\n";
    f << "launch_alt_tol_km="    << g_autolaunch_alt_tol_km    << "\n";
    f << "launch_burn_lead_s="   << g_autolaunch_burn_lead_s   << "\n";
    f << "launch_max_lead_s="    << g_autolaunch_max_lead_s    << "\n";
    
    // 自动入轨高级参数
    f << "launch_start_turn_km=" << g_autolaunch_start_turn_km << "\n";
    f << "launch_turn_curve="    << g_autolaunch_turn_curve    << "\n";
    f << "launch_turn_rate="     << g_autolaunch_turn_rate_max << "\n";
    f << "launch_target_twr="    << g_autolaunch_target_twr    << "\n";
    f << "launch_launch_dir="    << g_autolaunch_launch_dir    << "\n";
    f << "launch_micro_apo_pct=" << g_autolaunch_micro_apo_pct << "\n";
    f << "launch_micro_twr="     << g_autolaunch_micro_twr     << "\n";

    // 地月转移
    f << "transfer_align_lead_s=" << g_transfer_align_lead_s << "\n";
    f << "transfer_hud_enabled="  << (g_transfer_hud_enabled ? 1 : 0) << "\n";
    f << "transfer_capture_direction=" << g_transfer_capture_direction << "\n";
    f << "transfer_target_name=" << g_transfer_target_name << "\n";
    f << "transfer_capture_periapsis_km=" << g_transfer_capture_periapsis_km << "\n";
    f << "transfer_capture_max_twr=" << g_transfer_capture_max_twr << "\n";
    f << "moon_circ_enabled=" << (g_moon_circ_enabled ? 1 : 0) << "\n";
    f << "moon_circ_twr=" << g_moon_circ_twr << "\n";
    f << "moon_circ_apo_pct=" << g_moon_circ_apo_pct << "\n";

    // 入轨控制面板 / HUD
    f << "launch_menu_pos="      << g_launch_menu_pos.x  << "," << g_launch_menu_pos.y  << "\n";
    f << "launch_menu_size="     << g_launch_menu_size.x << "," << g_launch_menu_size.y << "\n";
    f << "launch_hud_enabled="   << (g_launch_hud_enabled ? 1 : 0) << "\n";
    f << "launch_hud_pitch="     << (g_launch_hud_show_pitch ? 1 : 0) << "\n";
    f << "launch_hud_stage_dv="  << (g_launch_hud_show_stage_dv ? 1 : 0) << "\n";
    f << "launch_hud_burn_time=" << (g_launch_hud_show_burn_time ? 1 : 0) << "\n";
    f << "launch_hud_burn_dv="   << (g_launch_hud_show_burn_dv ? 1 : 0) << "\n";
    f << "launch_hud_side="      << g_launch_hud_side << "\n";

    f << "overlay_count=" << g_overlays.size() << "\n";
    for (size_t i = 0; i < g_overlays.size(); ++i) {
        f << "overlay_" << i << "_enabled=" << (g_overlays[i].enabled ? 1 : 0) << "\n";
        f << "overlay_" << i << "_image="   << g_overlays[i].imageName << "\n";
        f << "overlay_" << i << "_x="       << g_overlays[i].offsetX << "\n";
        f << "overlay_" << i << "_y="       << g_overlays[i].offsetY << "\n";
        f << "overlay_" << i << "_w="       << g_overlays[i].scaleX  << "\n";
        f << "overlay_" << i << "_h="       << g_overlays[i].scaleY  << "\n";
        f << "overlay_" << i << "_a="       << g_overlays[i].alpha   << "\n";
    }

    f << "theme_bg_r=" << g_theme_bg[0]     << "\n";
    f << "theme_bg_g=" << g_theme_bg[1]     << "\n";
    f << "theme_bg_b=" << g_theme_bg[2]     << "\n";
    f << "theme_bg_a=" << g_theme_bg[3]     << "\n";
    f << "theme_fm_r=" << g_theme_frame[0]  << "\n";
    f << "theme_fm_g=" << g_theme_frame[1]  << "\n";
    f << "theme_fm_b=" << g_theme_frame[2]  << "\n";
    f << "theme_fm_a=" << g_theme_frame[3]  << "\n";
    f << "theme_bt_r=" << g_theme_button[0] << "\n";
    f << "theme_bt_g=" << g_theme_button[1] << "\n";
    f << "theme_bt_b=" << g_theme_button[2] << "\n";
    f << "theme_bt_a=" << g_theme_button[3] << "\n";
    f << "theme_tx_r=" << g_theme_text[0]   << "\n";
    f << "theme_tx_g=" << g_theme_text[1]   << "\n";
    f << "theme_tx_b=" << g_theme_text[2]   << "\n";
    f << "theme_tx_a=" << g_theme_text[3]   << "\n";

    f.close();
}

// 先把所有键值收进 map，再统一分发。
// 不边读边应用的原因：overlay 这类“动态键名”需要先知道总数/前缀，
// 而且键顺序可能被用户手动打乱，两阶段解析天然兼容任意顺序。
void LoadMenuSettings() {
    std::ifstream f(MenuCfgPath());
    if (!f.is_open()) return;

    std::map<std::string, std::string> kv;
    std::string line;
    int fileVersion = 0;
    while (std::getline(f, line)) {
        if (line.empty()) continue;
        if (line[0] == '#') {
            // 头注释形如 "# SFSMod menu settings v22"，用来做默认值迁移。
            size_t vp = line.find(" v");
            if (fileVersion == 0 && vp != std::string::npos) {
                fileVersion = atoi(line.c_str() + vp + 2);
            }
            continue;
        }
        size_t eq = line.find('=');
        if (eq == std::string::npos) continue;
        kv[line.substr(0, eq)] = line.substr(eq + 1);
    }
    f.close();

    for (const auto& entry : kLoaders) {
        if (kv.count(entry.key)) entry.fn(kv[entry.key].c_str());
    }

    // v23 起“末段精修推重比上限”的默认值由 0.5 改为 0.1，
    // v24 起再改为 0.025。旧配置里存的还是旧默认值（用户没改过）时自动迁移，
    // 避免升级后仍沿用旧默认导致熄火颗粒度太粗。
    if (fileVersion < 23 && std::fabs(g_transfer_capture_max_twr - 0.5f) < 0.001f) {
        g_transfer_capture_max_twr = 0.1f;
    }
    if (fileVersion < 24 && std::fabs(g_transfer_capture_max_twr - 0.1f) < 0.001f) {
        g_transfer_capture_max_twr = 0.025f;
    }

    // 重建覆盖图片列表。缺字段时给安全默认值（缩放 0.25、全不透明 1.0），
    // 并对读入值做钳制，防止手改配置造成不可见或反向的图片。
    g_overlays.clear();
    int count = kv.count("overlay_count") ? atoi(kv["overlay_count"].c_str()) : 0;
    for (int i = 0; i < count; ++i) {
        std::string prefix = "overlay_" + std::to_string(i) + "_";
        if (!kv.count(prefix + "image")) continue;

        OverlayInstance inst;
        inst.imageName = kv[prefix + "image"];
        inst.enabled   = kv.count(prefix + "enabled") ? (atoi(kv[prefix + "enabled"].c_str()) != 0) : true;
        inst.offsetX   = kv.count(prefix + "x") ? (float)atof(kv[prefix + "x"].c_str()) : 0.0f;
        inst.offsetY   = kv.count(prefix + "y") ? (float)atof(kv[prefix + "y"].c_str()) : 0.0f;
        inst.scaleX    = kv.count(prefix + "w") ? (float)atof(kv[prefix + "w"].c_str()) : 0.25f;
        inst.scaleY    = kv.count(prefix + "h") ? (float)atof(kv[prefix + "h"].c_str()) : 0.25f;
        inst.alpha     = kv.count(prefix + "a") ? (float)atof(kv[prefix + "a"].c_str()) : 1.0f;

        if (inst.imageName.empty()) continue;
        if (inst.scaleX < 0.01f) inst.scaleX = 0.01f;
        if (inst.scaleY < 0.01f) inst.scaleY = 0.01f;
        if (inst.alpha < 0.0f)   inst.alpha = 0.0f;
        if (inst.alpha > 1.0f)   inst.alpha = 1.0f;

        g_overlays.push_back(inst);
    }
}