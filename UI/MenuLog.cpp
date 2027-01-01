#include "MenuLog.h"
#include "Common.h"
#include "Log.h"
#include "MenuCommon.h"
#include "imgui.h"

// ==============================================================================
// MenuLog.cpp —— 游戏内日志窗口
// ------------------------------------------------------------------------------
// 数据源是 Log.cpp 里的环形队列 debugLogs（最多 300 条），本窗口只负责展示。
// 并发：后台线程随时可能 AddDebugLog，因此遍历时必须持有 logMutex；
// 这里持有锁的时间只覆盖遍历绘制，不做磁盘 IO（文件写有另外的锁）。
//
// 交互要点：
//   - 自动滚动只有在用户已经处于底部时才生效；用户往上翻看历史时不能被
//     强行拉回底部，否则根本没法读旧日志。
//   - 命中区在 Begin 之后、End 之前登记，且传 g_show_log_window；
//     这里刻意放在 if(open) 之外，窗口折叠时也要维持命中区。
// ==============================================================================

void DrawLogWindow() {
    if (!g_show_log_window) {
        // 窗口隐藏必须同步撤销命中区，否则隐藏窗口仍会拦截触摸。
        g_hit_log_active = false;
        return;
    }

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;

    // 首次显示时自动摆放到屏幕底部（日志习惯贴近底部），并按屏幕比例裁剪尺寸，
    // 防止在竖屏手机上宽高超出屏幕。之后 inited=true，不再自动摆放。
    if (!g_log_inited && displaySize.x > 0 && displaySize.y > 0) {
        float w = g_log_size.x;
        float h = g_log_size.y;
        if (w > displaySize.x * 0.95f) w = displaySize.x * 0.95f;
        if (h > displaySize.y * 0.5f) h = displaySize.y * 0.5f;
        g_log_size = ImVec2(w, h);
        g_log_pos = ImVec2((displaySize.x - w) / 2.0f, displaySize.y - h - 10);
        g_log_inited = true;
    }

    ImGui::SetNextWindowSize(g_log_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_log_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.85f);

    bool open = ImGui::Begin("日志", &g_show_log_window);
    if (open) {
        // 回写位置/尺寸，供自动保存持久化。
        g_log_pos = ImGui::GetWindowPos();
        g_log_size = ImGui::GetWindowSize();

        ImGui::Checkbox("自动滚动", &g_log_auto_scroll);
        ImGui::SameLine();
        if (ImGui::Button("清空##log")) {
            std::lock_guard<std::mutex> lock(logMutex);
            debugLogs.clear();
        }
        ImGui::Separator();

        ImGui::BeginChild("LogContent", ImVec2(0, 0), false);
        {
            // 持锁遍历并直接 TextWrapped：渲染发生在锁内，但 ImGui 的 Text
            // 只是把文字拷进绘制列表，不会做 IO，临界区仍然很短。
            std::lock_guard<std::mutex> lock(logMutex);
            for (auto& l : debugLogs) {
                ImGui::TextWrapped("%s", l.c_str());
            }
            if (g_log_auto_scroll) {
                // 仅当已经接近底部（10px 容差）才自动滚到底。
                // 这一条件同时兼顾“内容不足一屏时 GetScrollMaxY()==0”的情况。
                if (ImGui::GetScrollY() >= ImGui::GetScrollMaxY() - 10.0f) {
                    ImGui::SetScrollHereY(1.0f);
                }
            }
        }
        ImGui::EndChild();
    }

    // 注意：登记放在 if(open) 之外，且继续使用 g_show_log_window。
    // 这样窗口折叠（Begin 返回 false）时命中区依然有效，用户还能点标题栏展开。
    RegisterMenuHitbox(g_show_log_window, &g_hit_log_active,
                       &g_hit_log_x, &g_hit_log_y, &g_hit_log_w, &g_hit_log_h);
    ImGui::End();
}