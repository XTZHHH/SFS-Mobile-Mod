#include "Common.h"
#include "Log.h"

// ==============================================================================
// Global.cpp —— Common.h 中所有全局变量的唯一定义处
// ------------------------------------------------------------------------------
// 这里不做业务逻辑，只负责“落地”默认值。约定：
//   - 窗口位置默认 (-1,-1)，是“尚未摆放”的哨兵值，各菜单见到它才自动居中；
//   - 窗口尺寸给一个可用的初始值，用户拖动后由菜单回写并持久化；
//   - 所有 UI 可见标志默认关闭，只有主菜单 g_show_menu 默认 true；
//   - 跨线程共享的状态用 std::atomic 初始化，保证线程安全且无静态初始化顺序问题。
// 注意：这些变量可能在不同线程初始化阶段被读取，故不要依赖构造顺序，
//       需要运行时初始化的一次性逻辑放到对应模块的 Init/Start 函数里。
// ==============================================================================

DebugData g_debugData = {};

// IL2CPP 运行时入口与类缓存，全部在 Il2CppInit.cpp 初始化完成后才有值。
// il2cpp_ready 是其它模块的安全闸门：为 false 时不要碰任何游戏对象。
Il2CppDomain* gameDomain = nullptr;
Il2CppImage* gameImage = nullptr;
Il2CppClass* cachedBuildManagerClass = nullptr;
FieldInfo* cachedInstanceField = nullptr;
Il2CppClass* cachedDoubleClass = nullptr;
Il2CppClass* cachedBooleanClass = nullptr;
bool il2cpp_ready = false;

std::atomic<bool> g_app_paused{false};

// JNI 侧句柄，由 JNI_OnLoad 写入，之后只读。
JavaVM* g_vm = nullptr;
jclass g_bridge_class = nullptr;   // 原 g_activity_class：现在指向 com/sfsmod/SFSModNative

// Toast 状态：文本 + 到期时间（GetCurrentTime 的单调时钟秒数）。
// 单一全局槽位意味着后一条 Toast 会覆盖前一条，这是有意为之（避免叠字）。
char g_toast_text[384] = "";
double g_toast_until = 0.0;

std::atomic<void*> g_currentPart{nullptr};
std::atomic<uint32_t> g_currentPartHandle{0};
char g_current_part_name[128] = "Unknown";
std::atomic<float> g_scale_x{1.0f}, g_scale_y{1.0f}, g_scale_z{1.0f};
std::atomic<float> g_pos_x{0.0f}, g_pos_y{0.0f}, g_pos_z{0.0f};
std::atomic<float> g_rot_z{0.0f};
std::atomic<int>   g_pos_method{0};
std::atomic<float> g_current_temp{0.0f};

std::vector<PartVariable> g_partVariables;
std::vector<BoolVariable> g_boolVariables;
std::vector<TextVariable> g_textVariables;
std::mutex g_varMutex;

std::vector<std::pair<std::string, double>> g_pending_writes;
std::mutex g_write_mutex;
std::atomic<bool> g_has_pending_writes{false};
std::atomic<bool> g_skip_refresh_once{false};
std::atomic<bool> g_pending_burn_apply{false};

std::vector<std::pair<std::string, std::string>> g_pending_string_writes;
std::mutex g_string_write_mutex;
std::atomic<bool> g_has_pending_string_writes{false};

std::vector<std::string> g_pending_fragment_writes;
std::mutex g_fragment_write_mutex;
std::atomic<bool> g_has_pending_fragment_writes{false};

std::map<std::string, double> g_bool_override_until;
std::mutex g_bool_override_mutex;

// 零件“Safe”存取：指针本身用 atomic 保存；handle 存的是指针低 32 位，
// 仅作为“对象是否变化”的轻量比较键（32 位相加/比较比 64 位原子在部分 ARM
// 设备上更快，且低 32 位在进程内足够区分不同对象）。
void SetCurrentPartSafe(void* part) {
    g_currentPart.store(part);
    g_currentPartHandle.store(part ? (uint32_t)((uintptr_t)part & 0xFFFFFFFFu) : 0);
}

void* GetCurrentPartSafe() {
    return g_currentPart.load();
}

FlightTelemetry g_flightData = {};

// 玩家火箭同理：裸指针 + 低 32 位变更标记。真正的 GC 保护由 GCGuard 负责，
// 这里的 handle 不能当作 GCHandle 使用。
Il2CppObject* s_playerRocket = nullptr;
std::atomic<uint32_t> s_playerRocketHandle{0};

void SetPlayerRocketSafe(Il2CppObject* rocket) {
    s_playerRocket = rocket;
    s_playerRocketHandle.store(rocket ? (uint32_t)((uintptr_t)rocket & 0xFFFFFFFFu) : 0);
}

Il2CppObject* GetPlayerRocketSafe() {
    return s_playerRocket;
}

// 各功能窗口的默认状态。(-1,-1) 表示“还没摆放”，菜单首帧会据此自动居中；
// 尺寸只给建议值，最终以 ImGui 实际窗口尺寸为准（会因字体缩放而变化）。
bool g_show_flight_telemetry = false;
ImVec2 g_flight_pos = ImVec2(-1, -1);
ImVec2 g_flight_size = ImVec2(420.0f, 520.0f);
bool g_flight_inited = false;
bool  g_hit_flight_active = false;
float g_hit_flight_x = 0, g_hit_flight_y = 0, g_hit_flight_w = 0, g_hit_flight_h = 0;

bool g_show_build_settings = false;
ImVec2 g_build_settings_pos = ImVec2(-1, -1);
ImVec2 g_build_settings_size = ImVec2(420.0f, 520.0f);
bool g_build_settings_inited = false;
bool  g_hit_buildset_active = false;
float g_hit_buildset_x = 0, g_hit_buildset_y = 0, g_hit_buildset_w = 0, g_hit_buildset_h = 0;

float g_rotationDegrees = 90.0f;
std::atomic<float> g_burn_intensity{0.5f};
std::atomic<float> g_burn_angle{0.0f};
std::atomic<float> g_burn_x{0.0f};
std::atomic<float> g_grid_rotation_deg{0.0f};
std::atomic<float> g_applied_grid_rotation{0.0f};
std::atomic<bool>  g_camera_zoom_override{false};
std::atomic<float> g_camera_min_distance{1.0f};
std::atomic<float> g_camera_max_distance{100.0f};
std::atomic<bool>  g_camera_read_pending{false};
std::atomic<bool>  g_new_build_unlocked{false};
std::atomic<bool>  g_adapt_disabled{false};

bool g_show_overlay_menu = false;
ImVec2 g_overlay_pos = ImVec2(-1, -1);
ImVec2 g_overlay_size = ImVec2(460.0f, 660.0f);
bool g_overlay_inited = false;
bool  g_hit_overlay_active = false;
float g_hit_overlay_x = 0, g_hit_overlay_y = 0, g_hit_overlay_w = 0, g_hit_overlay_h = 0;
int g_overlay_edit_idx = -1;

bool g_show_resource_monitor = false;
ImVec2 g_resource_monitor_pos = ImVec2(-1, -1);
ImVec2 g_resource_monitor_size = ImVec2(420.0f, 520.0f);
bool g_resource_monitor_inited = false;
bool  g_hit_resource_active = false;
float g_hit_resource_x = 0, g_hit_resource_y = 0, g_hit_resource_w = 0, g_hit_resource_h = 0;

// 主菜单默认显示，方便首次安装后立刻看到入口。
// g_menu_toggle_pending 由音量键的 Java 回调置位，渲染线程消费。
bool g_show_menu = true;
bool g_show_part_editor = false;
bool g_show_log_window = false;
std::atomic<bool> g_menu_toggle_pending{false};
std::atomic<bool> g_modal_popup_active{false};
std::atomic<bool> g_popupOpenNow{false};
bool g_use_float_button = false;

float displayFPS = 0.0f;

ImVec2 g_main_menu_pos = ImVec2(-1, -1);
ImVec2 g_main_menu_size = ImVec2(340.0f, 420.0f);
bool g_main_menu_inited = false;

ImVec2 g_part_editor_pos = ImVec2(-1, -1);
ImVec2 g_part_editor_size = ImVec2(500.0f, 700.0f);
bool g_part_editor_inited = false;

ImVec2 g_log_pos = ImVec2(-1, -1);
ImVec2 g_log_size = ImVec2(600.0f, 300.0f);
bool g_log_inited = false;
bool g_log_auto_scroll = true;

bool  g_hit_main_active = false;
float g_hit_main_x = 0, g_hit_main_y = 0, g_hit_main_w = 0, g_hit_main_h = 0;
bool  g_hit_part_active = false;
float g_hit_part_x = 0, g_hit_part_y = 0, g_hit_part_w = 0, g_hit_part_h = 0;
bool  g_hit_log_active = false;
float g_hit_log_x = 0, g_hit_log_y = 0, g_hit_log_w = 0, g_hit_log_h = 0;
bool  g_hit_pad_active = false;
float g_hit_pad_x = 0, g_hit_pad_y = 0, g_hit_pad_w = 0, g_hit_pad_h = 0;

float g_step_scale = 0.1f;
float g_step_pos   = 0.5f;
float g_step_rot   = 15.0f;
float g_step_var   = 0.1f;
float g_font_scale = 1.3f;

// 数字键盘/编辑弹窗的共享状态：
//   g_edit_idx      正在编辑的列表项下标（-1 表示无）
//   g_edit_buf      输入缓冲，最大 31 字符 + 结尾 0
//   g_edit_var_name 目标变量名（普通零件变量名，或 "#xxx" 形式的配置键）
// 配置键以 '#' 开头，由 MenuCommon.cpp 的 TryHandleHashEntry 直接处理，
// 不会进入零件变量写入队列——这是两条完全不同的写入路径。
int g_edit_idx = -1;
char g_edit_buf[32] = "";
bool g_edit_popup_open = false;
std::string g_edit_var_name = "";

// g_touch_down_seq 在 TouchManager.cpp 定义并递增，供渲染线程检测漏 UP。
std::atomic<bool>  g_touch_down{false};
std::atomic<float> g_touch_x{0.0f};
std::atomic<float> g_touch_y{0.0f};
std::mutex g_touch_mutex;
std::atomic<bool> g_show_keyboard_pending{false};
std::atomic<bool> g_hide_keyboard_pending{false};

// 默认为深色主题，g_theme_needs_apply=true 保证首帧必定应用一次。
float g_theme_bg[4]      = {0.1f, 0.1f, 0.1f, 0.90f};
float g_theme_frame[4]   = {0.20f, 0.20f, 0.20f, 1.00f};
float g_theme_button[4]  = {0.26f, 0.59f, 0.98f, 0.70f};
float g_theme_text[4]    = {1.00f, 1.00f, 1.00f, 1.00f};
bool  g_theme_needs_apply = true;

bool g_show_auto_control = false;
ImVec2 g_auto_control_pos = ImVec2(-1, -1);
ImVec2 g_auto_control_size = ImVec2(340.0f, 260.0f);
bool g_auto_control_inited = false;
bool g_hit_auto_active = false;
float g_hit_auto_x = 0, g_hit_auto_y = 0, g_hit_auto_w = 0, g_hit_auto_h = 0;
bool g_hit_launch_active = false;
float g_hit_launch_x = 0, g_hit_launch_y = 0, g_hit_launch_w = 0, g_hit_launch_h = 0;
float g_autopilot_target_angle = 90.0f;

bool g_acollapse_throttle = false;
bool g_acollapse_staging = false;
bool g_acollapse_turning = false;
bool g_acollapse_time = false;
bool g_acollapse_launch = false;

float g_autolaunch_target_alt_km = 50.0f;
float g_autolaunch_alt_tol_km = 0.1f;
float g_autolaunch_burn_lead_s = 15.0f;
float g_autolaunch_max_lead_s  = 25.0f;   // 最大提前点火/加速时间

// ★ 修复：补全缺失的自动入轨高级参数全局定义
float g_autolaunch_start_turn_km = 1.0f;
float g_autolaunch_turn_curve = 0.5f;
float g_autolaunch_turn_rate_max = 8.0f;   // 重力转弯最大角速度（°/s，真空）
float g_autolaunch_target_twr = 1.4f;
int   g_autolaunch_launch_dir = 1;
float g_autolaunch_micro_apo_pct = 90.0f;
float g_autolaunch_micro_twr = 0.5f;

// ★ 自动发射入轨独立控制面板
bool   g_show_launch_menu = false;
ImVec2 g_launch_menu_pos = ImVec2(-1, -1);
ImVec2 g_launch_menu_size = ImVec2(340.0f, 620.0f);
bool   g_launch_menu_inited = false;

// ★ 自动地月转移独立面板
bool   g_show_transfer_menu = false;
ImVec2 g_transfer_menu_pos = ImVec2(-1, -1);
ImVec2 g_transfer_menu_size = ImVec2(370.0f, 570.0f);
bool   g_transfer_menu_inited = false;
bool   g_hit_transfer_active = false;
float  g_hit_transfer_x = 0, g_hit_transfer_y = 0, g_hit_transfer_w = 0, g_hit_transfer_h = 0;
float  g_transfer_align_lead_s = 20.0f;
bool   g_transfer_hud_enabled = true;
int    g_transfer_capture_direction = 1;
char   g_transfer_target_name[64] = "";
float  g_transfer_capture_periapsis_km = 100.0f;
float  g_transfer_capture_max_twr = 0.025f;
bool   g_moon_circ_enabled = true;
float  g_moon_circ_twr = 0.2f;
float  g_moon_circ_apo_pct = 110.0f;

// ★ 入轨 HUD
bool g_launch_hud_enabled = false;
bool g_launch_hud_show_pitch = true;
bool g_launch_hud_show_stage_dv = true;
bool g_launch_hud_show_burn_time = true;
bool g_launch_hud_show_burn_dv = true;
int  g_launch_hud_side = 0;

// 在 Global.cpp 末尾加入：
bool g_collapse_flight_rocket = false;
bool g_collapse_flight_thrust = false;
bool g_collapse_flight_dv = false;
bool g_collapse_flight_nav = false;
bool g_collapse_flight_orbit = false;
bool g_collapse_flight_planet = false;

// 在 Global.cpp 末尾加入：
bool g_collapse_part_scale = false;
bool g_collapse_part_pos = false;
bool g_collapse_part_rot = false;
bool g_collapse_part_temp = false;
bool g_collapse_part_vars = false;
bool g_collapse_part_bools = false;
bool g_collapse_part_strings = false;
bool g_collapse_part_burn = false;