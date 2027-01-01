#include "MenuCommon.h"
#include "Common.h"
#include "Log.h"
#include "OverlayRenderer.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <cmath>
#include <mutex>
#include "imgui.h"

// ==============================================================================
// MenuCommon.cpp —— 各菜单共用的 UI 组件、Toast、数字键盘、命中区登记
// ------------------------------------------------------------------------------
// 本文件是 UI 层的“公共工具箱”，MenuMain / MenuSettings / 各功能窗口都会调用：
//   CollapsingSection      带主题色的折叠区
//   RegisterMenuHitbox     把窗口矩形登记给 TouchManager（最关键）
//   ShowToast / DrawToast  轻提示（底部普通、顶部多行）
//   DrawNumberPadPopup     数字键盘（避免弹出系统输入法遮挡画面）
//   AxisRowWithButtons     三分栏的 [-][编辑][+] 行
//
// 两条“写配置”的路径（一定要区分）：
//   1) 以 '#' 开头的键 -> TryHandleHashEntry，直接写内存里的全局参数并做范围校验；
//      这些是模组自身的设置，不涉及游戏对象。
//   2) 其它名字 -> 进入 g_pending_writes 队列，由游戏线程在安全时机写回零件变量。
//      绝不能在渲染线程直接调用 il2cpp_field_set_value。
//
// 触摸相关的坑（详见 RegisterMenuHitbox 与 DrawNumberPadPopup 的注释）：
//   - 命中区必须跟着“窗口真实可见”走，不能复用 ImGui::Begin 的返回值；
//   - 弹窗关闭时必须把 g_hit_pad_active 置 false，否则整个屏幕都会被吞触摸。
// ==============================================================================

extern double GetCurrentTime();

// 折叠区组件。统一在这里做配色，避免每个菜单各调一遍颜色导致风格不一致。
// SetNextItemOpen(..., Always) 是必须的：折叠状态由我们自己的 bool 保存，
// 而 ImGui 默认会记住上次状态，两者不一致时会出现“点一下没反应/状态跳变”。
bool CollapsingSection(const char* label, bool* collapsed, ImVec4 color) {
    ImGui::PushStyleColor(ImGuiCol_Header,        ImVec4(color.x * 0.25f, color.y * 0.25f, color.z * 0.25f, 0.7f));
    ImGui::PushStyleColor(ImGuiCol_HeaderHovered, ImVec4(color.x * 0.35f, color.y * 0.35f, color.z * 0.35f, 0.85f));
    ImGui::PushStyleColor(ImGuiCol_HeaderActive,  ImVec4(color.x * 0.45f, color.y * 0.45f, color.z * 0.45f, 1.0f));
    ImGui::PushStyleColor(ImGuiCol_Text,          color);

    ImGui::SetNextItemOpen(!(*collapsed), ImGuiCond_Always);
    bool open = ImGui::CollapsingHeader(label);

    ImGui::PopStyleColor(4);
    *collapsed = !open;
    return open;
}

// 所有菜单窗口共用同一套命中区登记逻辑，避免各菜单各写一份时漏项。
//
// ★★ 最重要的约定：visible 必须是 g_show_xxx（窗口显示标志），
//    不能传 ImGui::Begin() 的返回值。
//    原因：窗口被折叠、被裁剪、或内容把窗口挤到屏幕外时，Begin 可能返回 false，
//    但窗口在逻辑上仍是“显示的”。若此时撤销命中区，用户的手指就会穿透到游戏，
//    表现为“点着点着突然点不了”，而且再也点不回来（因为点不到窗口就无法展开）。
//
// 命中矩形用 GetWindowPos/GetWindowSize（整个窗口，含标题栏），
// 而不是内容区：用户点标题栏拖动也需要被拦住。
// 调用时机：Begin 成功之后、End 之前（此时“当前窗口”才是目标窗口）。
void RegisterMenuHitbox(bool visible, bool* active, float* x, float* y, float* w, float* h) {
    if (!active) return;
    if (!visible) { *active = false; return; }

    ImVec2 wp = ImGui::GetWindowPos();
    ImVec2 ws = ImGui::GetWindowSize();

    *active = true;
    if (x) *x = wp.x;
    if (y) *y = wp.y;
    if (w) *w = ws.x;
    if (h) *h = ws.y;
}

// Toast 采用“单槽位”设计：后一条覆盖前一条，最多同时显示一条。
// 这样不会出现多条提示叠在一起糊住画面，也简化了状态管理。
// 时间用 GetCurrentTime（单调时钟），避免用户改系统时间导致提示不消失。
static bool s_toast_top = false;

static void SetToast(const char* text, double seconds, bool atTop) {
    snprintf(g_toast_text, sizeof(g_toast_text), "%s", text);
    g_toast_until = GetCurrentTime() + seconds;
    s_toast_top = atTop;
}

void ShowToast(const char* text, double seconds) { SetToast(text, seconds, false); }
void ShowToastTop(const char* text, double seconds) { SetToast(text, seconds, true); }

void ClearTopToast() {
    // 顶部槽位目前只给 HUD 用；只在当前确实是顶部 Toast 时才清，
    // 避免误伤底部普通提示（例如按钮反馈、错误提示）。
    if (s_toast_top) {
        g_toast_text[0] = '\0';
        g_toast_until = 0.0;
    }
}

// 绘制 Toast。要点：
//   - NoInputs 让 Toast 完全不接收输入，绝不会抢走点击（否则会变成“挡路条”）；
//   - NoSavedSettings 防止 ImGui 把它的位置写进 ini；
//   - 最后 0.5 秒做淡出（alpha 线性降到 0），观感上更自然；
//   - 底部位置用 0.85 屏高，避开常见的游戏操作区；顶部用 8% 屏高，留给多行信息。
void DrawToast() {
    if (g_toast_text[0] == '\0') return;
    double now = GetCurrentTime();
    if (now >= g_toast_until) { g_toast_text[0] = '\0'; return; }
    double remaining = g_toast_until - now;
    float alpha = 1.0f;
    if (remaining < 0.5) alpha = (float)(remaining / 0.5);

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    if (s_toast_top) {
        ImGui::SetNextWindowPos(ImVec2(displaySize.x / 2.0f, displaySize.y * 0.08f + 8.0f),
                                ImGuiCond_Always, ImVec2(0.5f, 0.0f));
    } else {
        ImGui::SetNextWindowPos(ImVec2(displaySize.x / 2.0f, displaySize.y * 0.85f),
                                ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    }
    ImGui::SetNextWindowBgAlpha(0.8f * alpha);

    ImGuiWindowFlags flags = ImGuiWindowFlags_NoDecoration |
                             ImGuiWindowFlags_AlwaysAutoResize |
                             ImGuiWindowFlags_NoSavedSettings |
                             ImGuiWindowFlags_NoFocusOnAppearing |
                             ImGuiWindowFlags_NoNav |
                             ImGuiWindowFlags_NoInputs |
                             ImGuiWindowFlags_NoMove;

    if (ImGui::Begin("##toast", nullptr, flags)) {
        ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1, 1, 1, alpha));
        ImGui::Text("%s", g_toast_text);
        ImGui::PopStyleColor();
    }
    ImGui::End();
}

// ------------------------------------------------------------------------------
// '#' 开头的配置键：白名单 + 范围校验
// ------------------------------------------------------------------------------
// 为什么用 '#' 前缀：编辑弹窗只有一个字符串变量名，需要同时支持
// “零件变量”和“模组设置”两类目标；用前缀区分最简单，也不需要额外枚举。
// 白名单表同时承担三件事：合法键集合、数值范围、越界时的中文错误提示。
// 范围值同时说明了单位（如 launch_target_alt 为 km、turn_rate 为 °/s），
// 修改时务必按这里的注释保持一致。
// ------------------------------------------------------------------------------
namespace {

struct HashEntry {
    const char* key;
    float minVal;
    float maxVal;
    const char* errMsg;
};

const HashEntry kHashEntries[] = {
    { "#step_scale",        0.0001f, 1e9f,    "步长必须 > 0" },
    { "#step_pos",          0.0001f, 1e9f,    "步长必须 > 0" },
    { "#step_rot",          0.0001f, 1e9f,    "步长必须 > 0" },
    { "#step_var",          0.0001f, 1e9f,    "步长必须 > 0" },
    { "#rotation_degrees",  1.0f,    360.0f,  "旋转角度需在 1~360 之间" },
    { "#grid_rotation",     -180.0f, 180.0f,  "网格旋转需在 -180~180 之间" },
    { "#camera_min",        0.01f,   1000.0f, "最小距离需在 0.01~1000" },
    { "#camera_max",        0.01f,   10000.0f,"最大距离需在 0.01~10000" },
    { "#burn_intensity",    0.0f,    1.0f,    "强度需在 0~1 之间" },
    { "#burn_angle",        -180.0f, 180.0f,  "角度需在 -180~180 之间" },
    { "#burn_x",            -1.0f,   1.0f,    "X偏移需在 -1~1 之间" },
    { "#autopilot_angle",   -180.0f, 180.0f,  "目标角度需在 -180~180 之间" },

    { "#launch_target_alt",   20.0f,   1000.0f, "目标高度需在 20~1000 km" },
    { "#launch_alt_tol",      0.05f,   5.0f,    "容差需在 0.05~5 km" },
    { "#launch_burn_lead",    1.0f,    60.0f,   "准备时间需在 1~60 秒" },
    { "#transfer_align_lead", 0.0f,   300.0f,   "提前转向时间需在 0~300 秒" },
    { "#transfer_capture_periapsis", 10.0f, 2000.0f, "近月点高度需在 10~2000 km" },
    { "#transfer_capture_twr", 0.01f, 0.5f,     "精修推重比上限需在 0.01~0.5" },
    { "#moon_circ_twr", 0.02f, 1.0f,            "圆化推重比上限需在 0.02~1.0" },
    { "#moon_circ_apo_pct", 100.0f, 300.0f,     "圆化限推阈值需在 100~300%" },
    { "#launch_max_lead",     1.0f,    120.0f,  "最大提前点火时间需在 1~120 秒" },
    { "#launch_start_turn",   0.2f,    10.0f,   "开始转弯高度需在 0.2~10 km" },
    { "#launch_turn_curve",   0.3f,    2.0f,    "转弯曲线需在 0.3~2.0" },
    { "#launch_turn_rate",    1.0f,    20.0f,   "最大转弯角速度需在 1~20 °/s" },
    { "#launch_target_twr",   1.2f,    2.0f,    "目标 TWR 需在 1.2~2.0" },
    { "#launch_micro_apo_pct",50.0f,   99.0f,   "微调开始高度比例需在 50~99%" },
    { "#launch_micro_twr",    0.1f,    1.0f,    "微调 TWR 需在 0.1~1.0" },
};

// #overlay_sel_X/Y/W/H/A：覆盖图片实例的偏移、缩放、透明度。
// 这几个键是动态的（末尾字母表示字段），因此不放进白名单表，
// 单独按前缀解析；索引来自 g_overlay_edit_idx，需防越界。
// scale 下限 0.01、alpha 限制在 0~1，避免用户输入 0 或负数导致图片消失/翻转。
bool TryHandleHashEntry(const std::string& name, double rawVal) {
    if (name.empty() || name[0] != '#') return false;

    if (name.length() > 13 && name.substr(0, 13) == "#overlay_sel_") {
        if (g_overlay_edit_idx >= 0 && g_overlay_edit_idx < (int)g_overlays.size()) {
            auto& inst = g_overlays[g_overlay_edit_idx];
            char type = name[13];
            float v = (float)rawVal;

            if (type == 'X') inst.offsetX = v;
            else if (type == 'Y') inst.offsetY = v;
            else if (type == 'W') { inst.scaleX = v; if (inst.scaleX < 0.01f) inst.scaleX = 0.01f; }
            else if (type == 'H') { inst.scaleY = v; if (inst.scaleY < 0.01f) inst.scaleY = 0.01f; }
            else if (type == 'A') { inst.alpha = v; if (inst.alpha < 0.0f) inst.alpha = 0.0f; if (inst.alpha > 1.0f) inst.alpha = 1.0f; }
            
            return true;
        }
        return true;
    }

    float v = (float)rawVal;

    const HashEntry* found = nullptr;
    for (const auto& e : kHashEntries) {
        if (name == e.key) { found = &e; break; }
    }
    if (!found) {
        ShowToast("未知配置项", 1.5);
        return true;
    }

    if (v < found->minVal || v > found->maxVal) {
        ShowToast(found->errMsg ? found->errMsg : "数值超出范围", 1.5);
        return true;
    }
    // 相机距离上下限还要互相约束：只校验单项范围不够，
    // 若 min >= max，游戏相机会出现翻折/抖动。
    if (name == "#camera_min" && v >= g_camera_max_distance.load()) {
        ShowToast("最小值必须小于最大值", 1.5);
        return true;
    }
    if (name == "#camera_max" && v <= g_camera_min_distance.load()) {
        ShowToast("最大值必须大于最小值", 1.5);
        return true;
    }

    if      (name == "#step_scale")       g_step_scale        = v;
    else if (name == "#step_pos")         g_step_pos          = v;
    else if (name == "#step_rot")         g_step_rot          = v;
    else if (name == "#step_var")         g_step_var          = v;
    else if (name == "#rotation_degrees") g_rotationDegrees   = v;
    else if (name == "#grid_rotation")    g_grid_rotation_deg.store(v);
    else if (name == "#camera_min")       g_camera_min_distance.store(v);
    else if (name == "#camera_max")       g_camera_max_distance.store(v);
    else if (name == "#burn_intensity")   g_burn_intensity.store(v);
    else if (name == "#burn_angle")       g_burn_angle.store(v);
    else if (name == "#burn_x")           g_burn_x.store(v);
    else if (name == "#autopilot_angle")  g_autopilot_target_angle = v;

    else if (name == "#launch_target_alt")     g_autolaunch_target_alt_km = v;
    else if (name == "#launch_alt_tol")        g_autolaunch_alt_tol_km = v;
    else if (name == "#launch_burn_lead")      g_autolaunch_burn_lead_s = v;
    else if (name == "#transfer_align_lead")   g_transfer_align_lead_s = v;
    else if (name == "#transfer_capture_periapsis") g_transfer_capture_periapsis_km = v;
    else if (name == "#transfer_capture_twr")  g_transfer_capture_max_twr = v;
    else if (name == "#moon_circ_twr")         g_moon_circ_twr = (v < 0.02f) ? 0.02f : (v > 1.0f ? 1.0f : v);
    else if (name == "#moon_circ_apo_pct")     g_moon_circ_apo_pct = (v < 100.0f) ? 100.0f : (v > 300.0f ? 300.0f : v);
    else if (name == "#launch_max_lead")       g_autolaunch_max_lead_s = v;
    else if (name == "#launch_start_turn")     g_autolaunch_start_turn_km = v;
    else if (name == "#launch_turn_curve")     g_autolaunch_turn_curve = v;
    else if (name == "#launch_turn_rate")      g_autolaunch_turn_rate_max = v;
    else if (name == "#launch_target_twr")     g_autolaunch_target_twr = v;
    else if (name == "#launch_micro_apo_pct")  g_autolaunch_micro_apo_pct = v;
    else if (name == "#launch_micro_twr")      g_autolaunch_micro_twr = v;

    if (name == "#burn_intensity" || name == "#burn_angle" || name == "#burn_x") {
        // 这三个属于“粒子/尾焰外观”参数，改了需要通知钩子重新应用一次，
        // 因此在写值之后置一个 pending 标志，由游戏线程消费。
        g_pending_burn_apply.store(true);
    }
    return true;
}

} // namespace

// ==============================================================================
// 数字键盘弹窗
// ------------------------------------------------------------------------------
// 为什么自己画键盘：系统输入法会弹出软键盘并压缩/遮挡画面，还会改变
// Surface 尺寸，触发 ImGui 重建；自绘小键盘完全在模组内闭环，更稳定。
//
// 状态约定：
//   g_edit_popup_open  UI 逻辑上的“弹窗应打开”
//   g_popupOpenNow     本帧弹窗是否真的可见（供看门狗/触摸判断用）
//   g_hit_pad_active   命中区是否有效
//   g_modal_popup_active 模态期间整屏触摸归模组
//
// 坑：ImGui 的 BeginPopupModal 返回 false 表示弹窗刚刚关闭/没打开，
// 此时必须把 g_hit_pad_active 和模态标志清掉，否则整屏会一直吞触摸，
// 用户表现为“点什么都没反应”。TouchManager 还有 10 秒超时兜底。
// ==============================================================================
void DrawNumberPadPopup() {
    if (!g_edit_popup_open) { g_hit_pad_active = false; return; }

    ImGui::OpenPopup("数字键盘");
    bool open = ImGui::BeginPopupModal("数字键盘", nullptr, ImGuiWindowFlags_AlwaysAutoResize);

    if (open) {
        g_popupOpenNow.store(true);
        ImGui::Text("变量: %s", g_edit_var_name.c_str());
        ImGui::Separator();
        ImGui::TextColored(ImVec4(0.0f, 1.0f, 1.0f, 1.0f), "输入: %s", g_edit_buf);
        ImGui::Separator();

        static const char* keys[4][3] = {
            {"7", "8", "9"}, {"4", "5", "6"},
            {"1", "2", "3"}, {".", "0", "-"}
        };
        for (int r = 0; r < 4; r++) {
            for (int c = 0; c < 3; c++) {
                char btnLabel[8];
                snprintf(btnLabel, sizeof(btnLabel), "%s##k%d%d", keys[r][c], r, c);
                if (ImGui::Button(btnLabel, ImVec2(70, 55))) {
                    size_t len = strlen(g_edit_buf);
                    if (len < sizeof(g_edit_buf) - 2) {
                        g_edit_buf[len] = keys[r][c][0];
                        g_edit_buf[len + 1] = '\0';
                    }
                }
                if (c < 2) ImGui::SameLine();
            }
        }
        if (ImGui::Button("删除", ImVec2(105, 50))) {
            size_t len = strlen(g_edit_buf);
            if (len > 0) g_edit_buf[len - 1] = '\0';
        }
        ImGui::SameLine();
        if (ImGui::Button("清空", ImVec2(105, 50))) g_edit_buf[0] = '\0';

        ImGui::Separator();
        if (ImGui::Button("确定", ImVec2(105, 55))) {
            // atof 只做宽松解析（"1.2abc" 会得到 1.2、空串得到 0），
            // 这里接受这种宽容行为，避免用户少按一位就完全无法提交。
            double newVal = atof(g_edit_buf);
            if (!TryHandleHashEntry(g_edit_var_name, newVal)) {
                // 非 '#' 键 = 零件变量：只入队，真正的写回由游戏线程执行。
                // 加锁是因为队列可能被多个线程同时入队/消费。
                std::lock_guard<std::mutex> wlock(g_write_mutex);
                g_pending_writes.push_back({g_edit_var_name, newVal});
                g_has_pending_writes.store(true);
            }
            g_edit_popup_open = false;
            g_edit_idx = -1;
            ImGui::CloseCurrentPopup();
        }
        ImGui::SameLine();
        if (ImGui::Button("取消", ImVec2(105, 55))) {
            g_edit_popup_open = false;
            g_edit_idx = -1;
            ImGui::CloseCurrentPopup();
        }

        RegisterMenuHitbox(true, &g_hit_pad_active,
                           &g_hit_pad_x, &g_hit_pad_y, &g_hit_pad_w, &g_hit_pad_h);

        ImGui::EndPopup();
    } else {
        g_hit_pad_active = false;
    }
}

void OpenStepEditor(const char* key, float curVal) {
    g_edit_idx = -1;
    g_edit_var_name = key;
    snprintf(g_edit_buf, sizeof(g_edit_buf), "%.4f", curVal);
    g_edit_popup_open = true;
}

void StepEditButton(const char* label, const char* key, float curVal) {
    char sb[64];
    snprintf(sb, sizeof(sb), "%s##%s", label, key);
    if (ImGui::SmallButton(sb)) OpenStepEditor(key, curVal);
}

// 三分栏步进行：[-label][编辑][+label]。
// PushID(id) 必须有：同一窗口里可能有多行相同的按钮文字，
// 没有 ID 栈会触发布局/交互 ID 冲突（同一控件被多点命中）。
// localPtr 用于“本地立即生效”的参数（如相机距离），先原子写一份让 UI 立刻有反馈，
// 同时仍把新值塞进待写队列，保证游戏侧最终一致。
void AxisRowWithButtons(const char* id, const char* key, const char* label,
                        float curVal, float step, bool skipZero,
                        std::atomic<float>* localPtr) {
    ImGui::PushID(id);

    float spacing = ImGui::GetStyle().ItemSpacing.x;
    float avail = ImGui::GetContentRegionAvail().x;
    float wBtn = (avail - spacing * 2.0f) / 3.0f;

    char labelMinus[64];
    snprintf(labelMinus, sizeof(labelMinus), "-%s", label);
    char labelPlus[64];
    snprintf(labelPlus, sizeof(labelPlus), "+%s", label);

    if (ImGui::Button(labelMinus, ImVec2(wBtn, 0))) {
        float nv = curVal - step;
        // skipZero 用于“速度/角速度”这类参数：从 0 减一步时跳过 0，
        // 直接到 -step。否则用户想反向时会先经过 0（无操作），手感很别扭。
        if (skipZero && fabsf(nv) < 0.001f) nv = -step;
        if (localPtr) localPtr->store(nv);
        std::lock_guard<std::mutex> wlock(g_write_mutex);
        g_pending_writes.push_back({key, nv});
        g_has_pending_writes.store(true);
    }
    ImGui::SameLine();
    if (ImGui::Button("编辑", ImVec2(wBtn, 0))) {
        g_edit_idx = -1;
        g_edit_var_name = key;
        snprintf(g_edit_buf, sizeof(g_edit_buf), "%.4f", curVal);
        g_edit_popup_open = true;
    }
    ImGui::SameLine();
    if (ImGui::Button(labelPlus, ImVec2(wBtn, 0))) {
        float nv = curVal + step;
        if (skipZero && fabsf(nv) < 0.001f) nv = step;
        if (localPtr) localPtr->store(nv);
        std::lock_guard<std::mutex> wlock(g_write_mutex);
        g_pending_writes.push_back({key, nv});
        g_has_pending_writes.store(true);
    }

    ImGui::PopID();
}