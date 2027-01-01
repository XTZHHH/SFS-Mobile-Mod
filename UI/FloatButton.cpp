#include "FloatButton.h"
#include "Common.h"
#include "Log.h"
#include "PathUtils.h"
#include <GLES2/gl2.h>
#include "imgui.h"
#include <cmath>
#include <sys/stat.h>
#include <unistd.h>
#include <cstring>

#define STB_IMAGE_IMPLEMENTATION
#include "stb_image.h"

// ==============================================================================
// FloatButton.cpp —— 可拖动的悬浮球（每个功能一个）
// ------------------------------------------------------------------------------
// 作用：在没有音量键/不方便按键时，用一个可拖动的小圆钮呼出对应窗口。
// 只有窗口处于隐藏状态时才显示对应的悬浮球；窗口一打开，球自动消失。
//
// 生命周期：
//   InitFloatButton  由 SetupImgui（首次有效帧）调用，此时 GL 上下文可用，
//                    才能加载纹理；纹理创建后不再释放（进程级，几十 KB）。
//   DrawFloatButton  每帧在 DrawMenu 之前调用。
//   IsTouchInFloatButton  TouchManager 用它判断悬浮球区域的按下是否要拦截。
//
// 实现坑：
//   - 每个球是一个独立的 ImGui 窗口（NoBackground/NoDecoration），
//     而不是在同一个窗口里画圆：这样拖动、命中都由 ImGui 自己处理。
//   - 拖动结束用“位移 < 10px”区分点击与拖动，避免手抖就把菜单打开。
//   - 悬浮球位置是静态变量，不持久化；重启后回到默认位置。
// ==============================================================================

static const float BTN_SIZE = 120.0f;
static const float BTN_RADIUS = 56.0f;

// ★ 增加自动控制悬浮球坐标
static ImVec2 s_pos_main = ImVec2(100, 300);
static ImVec2 s_pos_part = ImVec2(100, 450);
static ImVec2 s_pos_build = ImVec2(100, 600);
static ImVec2 s_pos_overlay = ImVec2(100, 750);
static ImVec2 s_pos_flight = ImVec2(100, 900); 
static ImVec2 s_pos_auto = ImVec2(100, 1050); // ★ 新增

static GLuint g_tex_main = 0;
static GLuint g_tex_part = 0;
static GLuint g_tex_build = 0;
static GLuint g_tex_overlay = 0;
static GLuint g_tex_flight = 0; 
static GLuint g_tex_auto = 0; // ★ 新增

// 从 PNG 解码并上传为 GL 纹理。要点：
//   - stbi_load 强制 4 通道（RGBA），与 glTexImage2D 的格式保持一致；
//   - CLAMP_TO_EDGE 防止图标边缘在缩放时采样到对侧像素（出现细边/杂色）；
//   - LINEAR 过滤让拖动缩放时观感平滑；
//   - 不生成 mipmap（min filter 用 LINEAR，避免额外内存）；
//   - 必须在 GL 上下文有效的线程调用（即渲染线程）。
// 加载失败返回 0，调用方会退回“纯色圆 + 文字”的绘制方案。
static GLuint LoadTextureFromFile(const char* filename) {
    if (!SFSMod::FileExists(filename)) return 0;
    int width, height, channels;
    unsigned char* data = stbi_load(filename, &width, &height, &channels, 4);
    if (!data) return 0;
    GLuint texture_id;
    glGenTextures(1, &texture_id);
    glBindTexture(GL_TEXTURE_2D, texture_id);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_LINEAR);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_S, GL_CLAMP_TO_EDGE);
    glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_WRAP_T, GL_CLAMP_TO_EDGE);
    glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, data);
    stbi_image_free(data);
    return texture_id;
}

// 一次性加载全部图标。每个图标先找 FloatingIcons/ 子目录，再找根目录，
// 这样既支持用户整理成文件夹，也兼容“图标直接丢在根目录”的旧用法。
// 任何一张失败都不影响其它图标：对应悬浮球会显示后备色块。
void InitFloatButton() {
    SFSMod::EnsureModBaseDir();
    std::string baseDir = SFSMod::GetModBaseDir() + "/";
    char path_folder[256], path_root[256];

    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/MainMenu.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sMainMenu.png", baseDir.c_str());
    g_tex_main = LoadTextureFromFile(path_folder);
    if (!g_tex_main) g_tex_main = LoadTextureFromFile(path_root);

    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/PartEditor.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sPartEditor.png", baseDir.c_str());
    g_tex_part = LoadTextureFromFile(path_folder);
    if (!g_tex_part) g_tex_part = LoadTextureFromFile(path_root);

    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/BuildSettings.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sBuildSettings.png", baseDir.c_str());
    g_tex_build = LoadTextureFromFile(path_folder);
    if (!g_tex_build) g_tex_build = LoadTextureFromFile(path_root);

    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/Overlay.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sOverlay.png", baseDir.c_str());
    g_tex_overlay = LoadTextureFromFile(path_folder);
    if (!g_tex_overlay) g_tex_overlay = LoadTextureFromFile(path_root);

    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/FlightTelemetry.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sFlightTelemetry.png", baseDir.c_str());
    g_tex_flight = LoadTextureFromFile(path_folder);
    if (!g_tex_flight) g_tex_flight = LoadTextureFromFile(path_root);

    // ★ 加载自动控制图标
    snprintf(path_folder, sizeof(path_folder), "%sFloatingIcons/AutoControl.png", baseDir.c_str());
    snprintf(path_root, sizeof(path_root), "%sAutoControl.png", baseDir.c_str());
    g_tex_auto = LoadTextureFromFile(path_folder);
    if (!g_tex_auto) g_tex_auto = LoadTextureFromFile(path_root);

}

// 绘制并处理一个悬浮球。返回 true 表示“本次是一次有效的点击”（非拖动）。
//
// 交互状态机：
//   IsItemActivated（按下） 记录起始位置与鼠标位置；
//   仍按住             -> 位置 = 起始位置 + 位移，实现拖动；
//   松开              -> 位移小于 10px 判定为点击，否则视为拖动（不触发）。
// 为什么要保存 drag_start_pos：拖动时用“起点 + 累计位移”计算，
// 而不是每帧累加 delta，避免误差累积与帧率不一致导致的漂移。
static bool DrawSingleButton(const char* id, ImVec2& pos, GLuint tex, const char* fallback_text, ImU32 fallback_color) {
    bool clicked = false;
    ImGui::PushID(id);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding, ImVec2(0, 0));
    ImGui::SetNextWindowPos(pos, ImGuiCond_Always);
    ImGui::SetNextWindowSize(ImVec2(BTN_SIZE, BTN_SIZE));
    ImGui::Begin(id, nullptr, ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoBackground | 
        ImGuiWindowFlags_NoSavedSettings | ImGuiWindowFlags_NoFocusOnAppearing | ImGuiWindowFlags_NoNav);

    ImVec2 p = ImGui::GetWindowPos();
    ImDrawList* draw_list = ImGui::GetWindowDrawList();
    ImVec2 center = ImVec2(p.x + BTN_SIZE / 2.0f, p.y + BTN_SIZE / 2.0f);

    if (tex != 0) {
        draw_list->AddImage((ImTextureID)(intptr_t)tex, p, ImVec2(p.x + BTN_SIZE, p.y + BTN_SIZE));
    } else {
        draw_list->AddCircleFilled(center, BTN_RADIUS, fallback_color);
        draw_list->AddCircle(center, BTN_RADIUS, IM_COL32(255, 255, 255, 255), 0, 4.0f);
        ImGui::SetWindowFontScale(1.5f);
        ImVec2 textSize = ImGui::CalcTextSize(fallback_text);
        ImVec2 textPos = ImVec2(center.x - textSize.x / 2.0f, center.y - textSize.y / 2.0f - 4.0f);
        draw_list->AddText(textPos, IM_COL32(255, 255, 255, 255), fallback_text);
    }

    // 动态更新坐标：拖动时直接改 pos，下一帧 SetNextWindowPos 会用到新值。
    // 用 InvisibleButton 覆盖整个球体，让 ImGui 负责按下/激活判定。
    ImGui::SetCursorPos(ImVec2(0, 0));
    ImGui::InvisibleButton("btn", ImVec2(BTN_SIZE, BTN_SIZE));
    
    // 每个球独立的拖动状态。用 id 映射到固定下标，而不是 map：
    // 球的种类是编译期固定的，数组更快也更简单。
    // ★ 数组大小从 5 扩展到 6
    static bool is_dragging[6] = {false, false, false, false, false, false};
    static ImVec2 drag_start_pos[6];
    static ImVec2 drag_start_mouse[6];
    
    int idx = 0;
    if (strcmp(id, "PartEditor") == 0) idx = 1;
    else if (strcmp(id, "BuildSet") == 0) idx = 2;
    else if (strcmp(id, "Overlay") == 0) idx = 3;
    else if (strcmp(id, "FlightTelemetry") == 0) idx = 4;
    else if (strcmp(id, "AutoControl") == 0) idx = 5; // ★ 新增

    if (ImGui::IsItemActivated()) {
        is_dragging[idx] = true;
        drag_start_pos[idx] = pos;
        drag_start_mouse[idx] = ImGui::GetIO().MousePos;
    }

    if (is_dragging[idx]) {
        if (ImGui::IsMouseDown(0)) {
            ImVec2 delta = ImVec2(ImGui::GetIO().MousePos.x - drag_start_mouse[idx].x, ImGui::GetIO().MousePos.y - drag_start_mouse[idx].y);
            pos = ImVec2(drag_start_pos[idx].x + delta.x, drag_start_pos[idx].y + delta.y);
            ImGui::SetWindowPos(pos);
        } else {
            is_dragging[idx] = false;
            // 松手时比较总位移：小于 10px 认为是点击，否则是拖动。
            // 阈值不能太小（手指点击本身有抖动），也不能太大（拖动会被误判为点击）。
            float dx = ImGui::GetIO().MousePos.x - drag_start_mouse[idx].x;
            float dy = ImGui::GetIO().MousePos.y - drag_start_mouse[idx].y;
            if (fabsf(dx) < 10.0f && fabsf(dy) < 10.0f) clicked = true;
        }
    }

    ImGui::End();
    ImGui::PopStyleVar();
    ImGui::PopID();
    return clicked;
}

void DrawFloatButton() {
    // 关闭悬浮球模式时完全不画、也不登记命中区。
    if (!g_use_float_button) return; 

    // 只在对应窗口隐藏时显示悬浮球：窗口已打开就没有必要再占一块屏幕。
    // 点击后直接把 g_show_xxx 置 true，机制比“切换”更符合直觉（球只负责打开）。
    if (!g_show_menu) {
        if (DrawSingleButton("MainMenu", s_pos_main, g_tex_main, "M", IM_COL32(33, 150, 243, 220))) {
            g_show_menu = true;
        }
    }
    if (!g_show_part_editor) {
        if (DrawSingleButton("PartEditor", s_pos_part, g_tex_part, "PE", IM_COL32(76, 175, 80, 220))) {
            g_show_part_editor = true;
        }
    }
    if (!g_show_build_settings) {
        if (DrawSingleButton("BuildSet", s_pos_build, g_tex_build, "BS", IM_COL32(255, 152, 0, 220))) {
            g_show_build_settings = true;
        }
    }
    if (!g_show_overlay_menu) {
        if (DrawSingleButton("Overlay", s_pos_overlay, g_tex_overlay, "IC", IM_COL32(156, 39, 176, 220))) {
            g_show_overlay_menu = true;
        }
    }
    if (!g_show_flight_telemetry) {
        if (DrawSingleButton("FlightTelemetry", s_pos_flight, g_tex_flight, "FT", IM_COL32(255, 87, 34, 220))) {
            g_show_flight_telemetry = true;
        }
    }
    // ★ 新增自动控制的悬浮球
    if (!g_show_auto_control) {
        if (DrawSingleButton("AutoControl", s_pos_auto, g_tex_auto, "AJ", IM_COL32(0, 188, 212, 220))) {
            g_show_auto_control = true;
        }
    }
}

// 命中判断必须与 DrawSingleButton 的窗口位置/尺寸完全一致，
// 并且同样要求“窗口处于隐藏状态”。否则会出现：
//   - 点球打开了窗口，但球消失后命中区还在，继续吞触摸；
//   - 或球显示着却点不到。
bool IsTouchInFloatButton(float x, float y) {
    if (!g_use_float_button) return false;
    auto in_rect = [](float px, float py, ImVec2 pos) {
        return (px >= pos.x && px <= pos.x + BTN_SIZE && py >= pos.y && py <= pos.y + BTN_SIZE);
    };
    if (!g_show_menu && in_rect(x, y, s_pos_main)) return true;
    if (!g_show_part_editor && in_rect(x, y, s_pos_part)) return true;
    if (!g_show_build_settings && in_rect(x, y, s_pos_build)) return true;
    if (!g_show_overlay_menu && in_rect(x, y, s_pos_overlay)) return true;
    if (!g_show_flight_telemetry && in_rect(x, y, s_pos_flight)) return true; 
    if (!g_show_auto_control && in_rect(x, y, s_pos_auto)) return true; // ★ 新增
    return false;
}