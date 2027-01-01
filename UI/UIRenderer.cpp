#include "UIRenderer.h"
#include "Common.h"
#include "Log.h"
#include "MenuSettings.h"
#include "Menu.h"
#include "FloatButton.h"
#include "TouchManager.h"
#include "JniUtils.h"
#include <EGL/egl.h>
#include <GLES2/gl2.h>
#include <dlfcn.h>
#include <mutex>
#include <cmath>
#include <cstring>

#include "imgui.h"
#include "imgui_impl_opengl3.h"
#include "imgui_impl_android.h"

void SaveMenuSettings();
void LoadMenuSettings();

extern double GetCurrentTime();
extern "C" int DobbyHook(void *address, void *replace, void **origin);

enum class RenderState { Uninitialized, Ready, ContextLost };
static RenderState s_state = RenderState::Uninitialized;
volatile int glWidth = 0, glHeight = 0;
static double lastTime = 0.0;
static int frameCount = 0;
static double s_lastAutoSave = 0.0;
static int s_stableFrames = 0;
static int s_frame_fail_streak = 0;

static const int kMaxFontSize = 32 * 1024 * 1024;

static bool IsValidSize(int w, int h) {
    return w > 32 && h > 32 && w < 8192 && h < 8192;
}

static void ApplyImGuiThemeIfNeeded() {
    if (!g_theme_needs_apply) return;
    g_theme_needs_apply = false;
    ImGuiStyle& style = ImGui::GetStyle();
    auto toVec4 = [](const float c[4]) { return ImVec4(c[0], c[1], c[2], c[3]); };
    style.Colors[ImGuiCol_WindowBg]         = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_ChildBg]          = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_PopupBg]          = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_FrameBg]          = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_FrameBgHovered]   = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_FrameBgActive]    = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_Button]           = toVec4(g_theme_button);
    style.Colors[ImGuiCol_ButtonHovered]    = toVec4(g_theme_button);
    style.Colors[ImGuiCol_ButtonActive]     = toVec4(g_theme_button);
    style.Colors[ImGuiCol_Text]             = toVec4(g_theme_text);
    style.Colors[ImGuiCol_TitleBg]          = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_TitleBgActive]    = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_TitleBgCollapsed] = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_Separator]        = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_Border]           = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_ScrollbarBg]      = toVec4(g_theme_bg);
    style.Colors[ImGuiCol_ScrollbarGrab]    = toVec4(g_theme_frame);
    style.Colors[ImGuiCol_Header]           = toVec4(g_theme_button);
    style.Colors[ImGuiCol_HeaderHovered]    = toVec4(g_theme_button);
    style.Colors[ImGuiCol_HeaderActive]     = toVec4(g_theme_button);
}

static bool SetupImgui() {
    IMGUI_CHECKVERSION();
    ImGui::CreateContext();
    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2((float)glWidth, (float)glHeight);
    io.ConfigFlags |= ImGuiConfigFlags_IsTouchScreen;
    ImGui::StyleColorsDark();

    if (!ImGui_ImplOpenGL3_Init("#version 100")) {
        AddDebugLog("ImGui GL3 Init FAILED");
        ImGui::DestroyContext();
        return false;
    }

    ImFontConfig fc;
    fc.SizePixels = 22.0f;
    fc.OversampleH = 2;
    fc.OversampleV = 1;
    fc.FontDataOwnedByAtlas = false;

    bool fontLoaded = false;
    int fontSize = 0;
    const char* fontData = GetFontDataPtr(&fontSize);
    AddDebugLog("Font: SetupImgui fontData=%p size=%d", fontData, fontSize);

    if (fontData && fontSize > 0 && fontSize <= kMaxFontSize) {
        ImFont* f = io.Fonts->AddFontFromMemoryTTF(
            (void*)fontData, fontSize, 22.0f, &fc,
            io.Fonts->GetGlyphRangesChineseFull());
        if (f) fontLoaded = true;
    }
    if (!fontLoaded) io.Fonts->AddFontDefault(&fc);

    unsigned char* pixels = nullptr;
    int w = 0, h = 0;
    io.Fonts->GetTexDataAsRGBA32(&pixels, &w, &h);
    if (!pixels || w <= 0 || h <= 0) {
        ImGui_ImplOpenGL3_Shutdown();
        ImGui::DestroyContext();
        return false;
    }

    ImGui::GetStyle().ScaleAllSizes(3.0f);
    lastTime = GetCurrentTime();
    LoadMenuSettings();
    AddDebugLog("UI: after LoadMenuSettings show=%d", (int)g_show_menu);
    g_show_menu = true;
    InitFloatButton();
    InitTouchManager();
    SetJavaFloatMode(g_use_float_button);
    g_theme_needs_apply = true;
    return true;
}

static void ShutdownImgui() {
    ImGui_ImplOpenGL3_Shutdown();
    ImGui::DestroyContext();
}

static bool IsEGLContextValid(EGLDisplay dpy, EGLSurface surface) {
    if (dpy == EGL_NO_DISPLAY || surface == EGL_NO_SURFACE) return false;
    if (eglGetCurrentContext() == EGL_NO_CONTEXT) return false;
    return true;
}

static EGLBoolean (*old_eglSwapBuffers)(EGLDisplay dpy, EGLSurface surface) = nullptr;

static EGLBoolean hook_eglSwapBuffers(EGLDisplay dpy, EGLSurface surface) {
    static bool s_swapOnce = false;
    if (!s_swapOnce) {
        s_swapOnce = true;
        AddDebugLog("UI: swap hook hit ctx=%d", (int)(eglGetCurrentContext() != EGL_NO_CONTEXT));
    }
    if (!IsEGLContextValid(dpy, surface)) {
        if (s_state == RenderState::Ready) {
            s_state = RenderState::ContextLost;
            SaveMenuSettings();
        }
        g_app_paused = true;
        return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;
    }

    g_app_paused = false;

    EGLint w = 0, h = 0;
    if (eglQuerySurface(dpy, surface, EGL_WIDTH, &w) != EGL_TRUE) w = glWidth;
    if (eglQuerySurface(dpy, surface, EGL_HEIGHT, &h) != EGL_TRUE) h = glHeight;
    if (!IsValidSize(w, h))
        return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;

    glWidth = w; glHeight = h;

    if (s_state == RenderState::ContextLost) {
        ShutdownImgui();
        s_state = RenderState::Uninitialized;
        s_stableFrames = 0;
    }

    if (s_state == RenderState::Uninitialized) {
        s_stableFrames++;
        if (s_stableFrames < 3)
            return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;

        {
            int fs = 0;
            GetFontDataPtr(&fs);
            static double s_fontWaitStart = 0.0;
            if (fs <= 0) {
                if (s_fontWaitStart == 0.0) s_fontWaitStart = GetCurrentTime();
                if (GetCurrentTime() - s_fontWaitStart < 3.0)
                    return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;
            }
        }

        if (!SetupImgui()) {
            s_state = RenderState::ContextLost;
            return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;
        }
        g_menu_toggle_pending = false;
        s_state = RenderState::Ready;
    }

    if (g_menu_toggle_pending) {
        g_menu_toggle_pending = false;
        g_show_menu = !g_show_menu;
        AddDebugLog("UI: toggle pending -> show=%d", (int)g_show_menu);
    }
    if (g_show_keyboard_pending) { g_show_keyboard_pending = false; CallJavaKeyboard("showKeyboard"); }
    if (g_hide_keyboard_pending) { g_hide_keyboard_pending = false; CallJavaKeyboard("hideKeyboard"); }

    frameCount++;
    double now = GetCurrentTime();
    if (now - lastTime >= 0.5) {
        displayFPS = frameCount / (now - lastTime);
        if (!std::isfinite(displayFPS) || displayFPS > 10000.0f || displayFPS < 0.0f)
            displayFPS = 0.0f;
        frameCount = 0;
        lastTime = now;
    }

    if (s_lastAutoSave == 0.0) s_lastAutoSave = now;
    if (now - s_lastAutoSave >= 5.0) { SaveMenuSettings(); s_lastAutoSave = now; }

    ImGuiIO& io = ImGui::GetIO();
    io.DisplaySize = ImVec2((float)glWidth, (float)glHeight);
    {
        std::lock_guard<std::mutex> lock(g_touch_mutex);
        static bool s_prevDown = false;
        static double s_downStart = 0.0;
        static int s_lastDownSeq = 0;
        static bool s_pendingDown = false;
        static double s_pendingDownTime = 0.0;
        static bool s_forceRelease = false;

        // ★ 用"更新前的 s_prevDown"判断新 DOWN 是否属于连续两次
        bool prevFrameDown = s_prevDown;

        int seq = g_touch_down_seq.load();
        if (seq != s_lastDownSeq) {
            s_lastDownSeq = seq;
            if (prevFrameDown) {
                // 上一轮 DOWN 还没等到 UP 就来了新 DOWN：先发一帧 release
                s_forceRelease = true;
            } else {
                // 正常新 DOWN：锁存，即使同帧 UP 也能补发一帧 mouseDown
                s_pendingDown = true;
            }
            s_pendingDownTime = now;
        }

        // 看门狗 + 更新 s_prevDown
        if (g_touch_down) {
            if (!s_prevDown) { s_prevDown = true; s_downStart = now; }
            else if (now - s_downStart > 10.0) {
                g_touch_down = false;
                s_prevDown = false;
                AddDebugLog("[UI] 触摸看门狗：强制释放按下的鼠标");
            }
        } else {
            s_prevDown = false;
        }

        // 计算本帧 MouseDown
        bool emitDown;
        if (s_forceRelease) {
            emitDown = false;
            s_forceRelease = false;
        } else if (g_touch_down) {
            emitDown = true;
            s_pendingDown = false;
        } else if (s_pendingDown && (now - s_pendingDownTime) < 0.15) {
            // 快速点击：DOWN/UP 在同一帧或相邻帧内完成，补发一帧 mouseDown
            emitDown = true;
            s_pendingDown = false;
        } else {
            emitDown = false;
            if (s_pendingDown && (now - s_pendingDownTime) >= 0.15) {
                s_pendingDown = false;
            }
        }

        io.MousePos = ImVec2(g_touch_x, g_touch_y);
        io.MouseDown[0] = emitDown;
    }

    if (!std::isfinite(io.MousePos.x) || !std::isfinite(io.MousePos.y) ||
        io.MousePos.x < -1000 || io.MousePos.x > glWidth + 1000 ||
        io.MousePos.y < -1000 || io.MousePos.y > glHeight + 1000) {
        io.MousePos = ImVec2(-FLT_MAX, -FLT_MAX);
        io.MouseDown[0] = false;
    }

    ApplyImGuiThemeIfNeeded();

    static bool s_firstFrame = false;
    if (!s_firstFrame) { s_firstFrame = true; AddDebugLog("UI: first frame show=%d", (int)g_show_menu); }

    ImGui_ImplOpenGL3_NewFrame();
    ImGui::NewFrame();
    DrawFloatButton();
    DrawMenu();
    ImGui::EndFrame();
    ImGui::Render();
    glViewport(0, 0, glWidth, glHeight);
    ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

    s_frame_fail_streak = 0;
    return old_eglSwapBuffers ? old_eglSwapBuffers(dpy, surface) : EGL_TRUE;
}

void InitUIRenderer() {
    void* egl = dlopen("libEGL.so", RTLD_NOW | RTLD_NOLOAD);
    if (!egl) egl = dlopen("libEGL.so", RTLD_NOW);
    void* addr = egl ? dlsym(egl, "eglSwapBuffers") : nullptr;
    if (!addr) addr = dlsym(RTLD_NEXT, "eglSwapBuffers");

    if (addr) {
        int rc = DobbyHook(addr, (void*)hook_eglSwapBuffers, (void**)&old_eglSwapBuffers);
        if (rc != 0) AddDebugLog("UI: eglSwapBuffers hook failed rc=%d", rc);
        else AddDebugLog("UI: eglSwapBuffers hooked");
    } else {
        AddDebugLog("UI: eglSwapBuffers NOT FOUND, overlay disabled");
    }
}