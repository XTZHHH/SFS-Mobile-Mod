// ============================================================================
// MenuOverlay.cpp —— 图片覆盖层的控制面板
// ----------------------------------------------------------------------------
// 负责什么：
//   绘制“图片覆盖 (多图)”窗口：浏览已放置的覆盖层、添加/删除、调整每张图的
//   X/Y 偏移、宽高缩放与透明度。
//   本文件只改 g_overlays 里的数值；真正的 Unity 对象由 OverlayRenderer 在
//   主线程的 OverlayTick 里创建/同步，所以这里不需要也不能直接碰 Unity API。
// 在整体流程中的位置：
//   UI/Menu.cpp 的 DrawMenu() 每帧调用，与其它菜单并列。
// 坑：
//   1) 窗口矩形必须登记到 TouchManager（RegisterMenuHitbox），否则触摸会被游戏吃掉；
//      隐藏时要清 g_hit_overlay_active。
//   2) 用 ImGuiCond_Appearing 而不是 FirstUseEver：每次重新打开都套用保存的位置，
//      但拖拽后会把位置写回，所以“下次打开仍是上次的位置”。
//   3) 删除元素会让索引失效：删除后要修正 s_selected_idx，并立即 break 退出循环，
//      避免继续遍历已变化的 vector。
//   4) 分辨率未就绪（DisplaySize<=0）时直接返回，防止 ImGui 记住错误的初始位置。
// ============================================================================
#include "MenuOverlay.h"
#include "Common.h"
#include "MenuCommon.h"
#include "Log.h"
#include "OverlayRenderer.h"
#include "imgui.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <algorithm>

static int s_selected_idx = 0;
static bool s_show_add_menu = false;

void DrawOverlayMenu() {
    // 窗口关闭时清命中标记，避免“看不见但仍拦截触摸”。
    if (!g_show_overlay_menu) {
        g_hit_overlay_active = false;
        return;
    }

    // 首次使用前确保图片列表已扫描；之后由“重新扫描”按钮手动刷新。
    OverlayEnsureScanned();

    ImVec2 ds = ImGui::GetIO().DisplaySize;
    
    // ★ 关键修复 1：屏幕尺寸没准备好，绝不渲染，防止 ImGui 记住错误的初始位置
    if (ds.x <= 0 || ds.y <= 0) return; 

    // 1. 如果没初始化，算居中位置
    if (!g_overlay_inited) {
        float w = g_overlay_size.x, h = g_overlay_size.y;
        if (w <= 0.0f) w = 460.0f;
        if (h <= 0.0f) h = 660.0f;
        if (w > ds.x * 0.95f) w = ds.x * 0.95f;
        if (h > ds.y * 0.95f) h = ds.y * 0.95f;
        g_overlay_size = ImVec2(w, h);
        g_overlay_pos = ImVec2((ds.x - w) / 2.0f, (ds.y - h) / 2.0f);
        g_overlay_inited = true;
    }

    // ★ 关键修复 2：使用 ImGuiCond_Appearing
    // 每次从“隐藏”变“显示”时，都会应用 g_overlay_pos 的位置
    // 而当你拖拽后，我们会更新 g_overlay_pos，下次打开依然是拖拽后的位置
    ImGui::SetNextWindowSize(g_overlay_size, ImGuiCond_Appearing);
    ImGui::SetNextWindowPos(g_overlay_pos, ImGuiCond_Appearing);
    ImGui::SetNextWindowBgAlpha(0.9f);

    bool open = ImGui::Begin("图片覆盖 (多图)", &g_show_overlay_menu);
    if (open) {
        // ★ 关键修复 3：实时记录你拖拽和调整后的大小位置
        g_overlay_pos = ImGui::GetWindowPos();
        g_overlay_size = ImGui::GetWindowSize();

        // 让 s_selected_idx 始终指向有效元素：列表变短时自动前移，
        // 列表为空时保持 0（后续用 s_selected_idx < size 判断是否可编辑）。
        if (s_selected_idx >= (int)g_overlays.size()) s_selected_idx = (int)g_overlays.size() - 1;
        if (s_selected_idx < 0) s_selected_idx = 0;

        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 已放置图片 ===");
        
        if (g_overlays.empty()) {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "暂无图片，点击下方添加。");
            ImGui::Spacing();
        } else {
            // 列表区高度：按 5 行文本估算，同时不超过可用高度的 30%，避免挤占编辑区。
            float placedListH = ImGui::GetTextLineHeightWithSpacing() * 5.0f;
            float maxH = ImGui::GetContentRegionAvail().y * 0.3f;
            placedListH = (std::min)(placedListH, maxH);
            
            ImGui::BeginChild("##ovlist", ImVec2(0, placedListH), true);
            for (int i = 0; i < (int)g_overlays.size(); i++) {
                // 每行一套独立 ID，避免多个 checkbox/按钮因标签相同而互相冲突。
                ImGui::PushID(i);
                
                // 勾选框立即生效（SetActive）；选中行只是切换下方编辑目标。
                bool en = g_overlays[i].enabled;
                if (ImGui::Checkbox("##en", &en)) {
                    OverlaySetVisible(i, en);
                }
                ImGui::SameLine();
                
                float delBtnW = ImGui::CalcTextSize("删除").x + ImGui::GetStyle().FramePadding.x * 2.0f + 4.0f;
                float availW = ImGui::GetContentRegionAvail().x;
                float selW = availW - delBtnW - ImGui::GetStyle().ItemSpacing.x;
                if (selW < 10.0f) selW = 10.0f;

                bool sel = (s_selected_idx == i);
                if (ImGui::Selectable(g_overlays[i].imageName.c_str(), sel, 0, ImVec2(selW, 0))) {
                    s_selected_idx = i;
                }
                ImGui::SameLine();
                if (ImGui::Button("删除", ImVec2(delBtnW, 0))) {
                    OverlayRemove(i);
                    // 删除后索引整体前移；被删项之后的选中项需要跟着减一。
                    if (s_selected_idx >= i) s_selected_idx--;
                    // vector 已改变，必须立刻跳出循环，不能继续用旧的 i/迭代器。
                    ImGui::PopID();
                    break;
                }
                ImGui::PopID();
            }
            ImGui::EndChild();
        }

        // 全部删除按钮
        if (!g_overlays.empty()) {
            if (ImGui::Button("全部删除", ImVec2(-1, 0))) {
                OverlayRemoveAll();
                s_selected_idx = 0;
            }
            ImGui::Spacing();
        }

        if (ImGui::Button("添加图片", ImVec2(-1, 0))) {
            // 展开/收起图片选择列表，不直接弹新窗口，避免多层窗口遮挡。
            s_show_add_menu = !s_show_add_menu;
        }

        if (s_show_add_menu) {
            if (g_overlayImageNames.empty()) {
                ImGui::TextColored(ImVec4(1, 0.6f, 0.4f, 1), "请先往文件夹里放图片");
            } else {
                float addListH = ImGui::GetTextLineHeightWithSpacing() * 8.0f;
                float addMaxH = ImGui::GetContentRegionAvail().y * 0.45f;
                addListH = (std::min)(addListH, addMaxH);
                if (addListH < 100.0f) addListH = 100.0f;

                ImGui::BeginChild("##addlist", ImVec2(0, addListH), true);
                for (size_t i = 0; i < g_overlayImageNames.size(); i++) {
                    if (ImGui::Selectable(g_overlayImageNames[i].c_str())) {
                        // 只登记实例；真正的 Sprite 由主线程 OverlayTick 创建。
                        OverlayAdd(g_overlayImageNames[i].c_str());
                        s_selected_idx = g_overlays.size() - 1;
                        s_show_add_menu = false;
                    }
                }
                ImGui::EndChild();
            }
            if (ImGui::Button("重新扫描##ovscan", ImVec2(-1, 0))) {
                OverlayScanImages();
                ShowToast("扫描完成", 1.5);
            }
            ImGui::Separator();
        }

        if (s_selected_idx >= 0 && s_selected_idx < (int)g_overlays.size()) {
            auto& inst = g_overlays[s_selected_idx];
            ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 编辑图片: %s ===", inst.imageName.c_str());

            auto pairRow = [&](const char* id, const char* label, float* v, float step, const char* hashKey) {
                // 每行独立 ID；中间“编辑”按钮复用全局数字键盘弹窗：
                // 写入目标变量名（hashKey）与当前值，由 MenuCommon 分发并回调到
                // g_overlay_edit_idx 指定的这张图。这样不必为每个字段写一套输入逻辑。
                ImGui::PushID(id);
                ImGui::Text("%s = %.2f", label, *v);
                float sp = ImGui::GetStyle().ItemSpacing.x;
                float w = (ImGui::GetContentRegionAvail().x - sp * 2.0f) / 3.0f;
                if (ImGui::Button("-##m", ImVec2(w, 0))) *v -= step;
                ImGui::SameLine();
                if (ImGui::Button("编辑##e", ImVec2(w, 0))) {
                    g_overlay_edit_idx = s_selected_idx;
                    g_edit_idx = -1;
                    g_edit_var_name = hashKey;
                    snprintf(g_edit_buf, sizeof(g_edit_buf), "%.2f", *v);
                    g_edit_popup_open = true;
                }
                ImGui::SameLine();
                if (ImGui::Button("+##p", ImVec2(w, 0))) *v += step;
                ImGui::PopID();
            };

            pairRow("ovx", "X偏移", &inst.offsetX, 0.1f,  "#overlay_sel_X");
            pairRow("ovy", "Y偏移", &inst.offsetY, 0.1f,  "#overlay_sel_Y");
            pairRow("ovw", "宽度",   &inst.scaleX, 0.05f, "#overlay_sel_W");
            pairRow("ovh", "高度",   &inst.scaleY, 0.05f, "#overlay_sel_H");
            pairRow("ova", "透明度", &inst.alpha,  0.05f, "#overlay_sel_A");

            // 透明度必须夹在 [0,1]，否则 Sprite 颜色可能被游戏侧当作非法值。
            if (inst.alpha < 0.0f) inst.alpha = 0.0f;
            if (inst.alpha > 1.0f) inst.alpha = 1.0f;

            // 重置只改数值，下一帧由 SyncInstanceProperties 差分同步到 Unity 对象。
            if (ImGui::Button("重置该图##ovreset", ImVec2(-1, 0))) {
                inst.offsetX = 0.0f;
                inst.offsetY = 0.0f;
                inst.scaleX = 1.0f;
                inst.scaleY = 1.0f;
                inst.alpha = 1.0f;
            }
        }
    }

    // 登记命中区：TouchManager 会按这个矩形拦截触摸，防止点击穿透到游戏。
    RegisterMenuHitbox(g_show_overlay_menu, &g_hit_overlay_active,
                       &g_hit_overlay_x, &g_hit_overlay_y,
                       &g_hit_overlay_w, &g_hit_overlay_h);
    ImGui::End();
}