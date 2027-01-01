#include "TouchManager.h"
#include "Common.h"
#include "FloatButton.h"
#include "Log.h"
#include <mutex>
#include <vector>
#include <cmath>
#include <chrono>

struct WindowHitbox {
    bool* active;
    float* x;
    float* y;
    float* w;
    float* h;
};

static std::vector<WindowHitbox> g_windows;
static bool s_touch_captured = false;
static std::chrono::steady_clock::time_point s_modal_since;
static bool s_modal_was_active = false;

void InitTouchManager() {
    g_windows.clear();
    g_windows.push_back({&g_hit_main_active, &g_hit_main_x, &g_hit_main_y, &g_hit_main_w, &g_hit_main_h});
    g_windows.push_back({&g_hit_part_active, &g_hit_part_x, &g_hit_part_y, &g_hit_part_w, &g_hit_part_h});
    g_windows.push_back({&g_hit_buildset_active, &g_hit_buildset_x, &g_hit_buildset_y, &g_hit_buildset_w, &g_hit_buildset_h});
    g_windows.push_back({&g_hit_overlay_active, &g_hit_overlay_x, &g_hit_overlay_y, &g_hit_overlay_w, &g_hit_overlay_h});
    g_windows.push_back({&g_hit_flight_active, &g_hit_flight_x, &g_hit_flight_y, &g_hit_flight_w, &g_hit_flight_h});
    g_windows.push_back({&g_hit_resource_active, &g_hit_resource_x, &g_hit_resource_y, &g_hit_resource_w, &g_hit_resource_h});
    g_windows.push_back({&g_hit_log_active, &g_hit_log_x, &g_hit_log_y, &g_hit_log_w, &g_hit_log_h});
    g_windows.push_back({&g_hit_pad_active, &g_hit_pad_x, &g_hit_pad_y, &g_hit_pad_w, &g_hit_pad_h});
    g_windows.push_back({&g_hit_auto_active, &g_hit_auto_x, &g_hit_auto_y, &g_hit_auto_w, &g_hit_auto_h});
    g_windows.push_back({&g_hit_launch_active, &g_hit_launch_x, &g_hit_launch_y, &g_hit_launch_w, &g_hit_launch_h});
    g_windows.push_back({&g_hit_transfer_active, &g_hit_transfer_x, &g_hit_transfer_y, &g_hit_transfer_w, &g_hit_transfer_h});
}

static bool IsValidNormalizedTouch(float nx, float ny) {
    if (!std::isfinite(nx) || !std::isfinite(ny)) return false;
    if (nx < -0.1f || nx > 1.1f) return false;
    if (ny < -0.1f || ny > 1.1f) return false;
    return true;
}

static bool IsModalActiveWithTimeout() {
    static bool s_timeoutLogged = false;
    bool active = g_modal_popup_active.load();
    auto now = std::chrono::steady_clock::now();
    if (active) {
        if (!s_modal_was_active) { s_modal_since = now; s_modal_was_active = true; }
        if (now - s_modal_since > std::chrono::seconds(10)) {
            if (!s_timeoutLogged) {
                s_timeoutLogged = true;
                AddDebugLog("[Touch] 弹窗超过 10s 未交互，判定卡死并放行触摸");
            }
            return false;
        }
        s_timeoutLogged = false;
        return true;
    }
    s_modal_was_active = false;
    return false;
}

static bool IsTouchInAnyMenu(float x, float y) {
    if (IsModalActiveWithTimeout()) return true;
    for (const auto& win : g_windows) {
        if (*(win.active) &&
            x >= *(win.x) && x <= *(win.x) + *(win.w) &&
            y >= *(win.y) && y <= *(win.y) + *(win.h)) {
            return true;
        }
    }
    if (IsTouchInFloatButton(x, y)) return true;
    return false;
}

std::atomic<int> g_touch_down_seq{0};

// 入口：nx/ny 为归一化坐标（0~1）。内部乘 glWidth/glHeight 还原到 ImGui 空间。
bool HandleTouch(jint action, jfloat nx, jfloat ny) {
    if (!IsValidNormalizedTouch(nx, ny)) {
        if (action == 1 || action == 3) {
            std::lock_guard<std::mutex> lock(g_touch_mutex);
            g_touch_down = false;
        }
        return false;
    }

    int w = glWidth;
    int h = glHeight;
    if (w <= 0 || h <= 0) {
        if (action == 1 || action == 3) {
            std::lock_guard<std::mutex> lock(g_touch_mutex);
            g_touch_down = false;
        }
        return false;
    }

    float x = nx * (float)w;
    float y = ny * (float)h;

    if (action == 0) {
        bool captured = IsTouchInAnyMenu(x, y);
        s_touch_captured = captured;
        // ★ 关键修复：只有捕获的 DOWN 才递增 seq。
        //   未捕获的 DOWN 如果也递增，UIRenderer 会把它当成"一次快速点击"
        //   触发 pendingDown 锁存，导致 ImGui 在旧坐标（上次捕获的位置）上
        //   误判 mouseDown=true，触发幽灵按钮点击。
        if (captured) {
            g_touch_down_seq.fetch_add(1);
        }
        std::lock_guard<std::mutex> lock(g_touch_mutex);
        g_touch_down = captured;
        if (captured) { g_touch_x = x; g_touch_y = y; }
        return captured;
    }

    if (action == 5) {
        bool inMenu = IsTouchInAnyMenu(x, y);
        if (inMenu) {
            std::lock_guard<std::mutex> lock(g_touch_mutex);
            g_touch_x = x; g_touch_y = y;
        }
        return s_touch_captured || inMenu;
    }

    if (action == 6) {
        bool inMenu = IsTouchInAnyMenu(x, y);
        return s_touch_captured || inMenu;
    }

    if (action == 2) {
        if (s_touch_captured) {
            std::lock_guard<std::mutex> lock(g_touch_mutex);
            g_touch_x = x; g_touch_y = y;
            return true;
        }
        return false;
    }

    if (action == 1 || action == 3) {
        bool was = s_touch_captured;
        s_touch_captured = false;
        {
            std::lock_guard<std::mutex> lock(g_touch_mutex);
            g_touch_down = false; g_touch_x = x; g_touch_y = y;
        }
        return was;
    }

    if (action == 4) {
        s_touch_captured = false;
        std::lock_guard<std::mutex> lock(g_touch_mutex);
        g_touch_down = false;
        return false;
    }
    return false;
}