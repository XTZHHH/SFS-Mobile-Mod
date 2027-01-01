#include "MenuResourceMonitor.h"
#include "Common.h"
#include "ResourceMonitor.h"
#include "MenuCommon.h"
#include "imgui.h"
#include <cstdio>
#include <cmath>
#include <cstring>

extern float displayFPS;

void DrawResourceMonitor() {
    if (!g_show_resource_monitor) {
        g_hit_resource_active = false;
        return;
    }

    ImVec2 displaySize = ImGui::GetIO().DisplaySize;

    if (!g_resource_monitor_inited && displaySize.x > 0 && displaySize.y > 0) {
        float w = g_resource_monitor_size.x;
        float h = g_resource_monitor_size.y;
        if (w > displaySize.x * 0.95f) w = displaySize.x * 0.95f;
        if (h > displaySize.y * 0.95f) h = displaySize.y * 0.95f;
        g_resource_monitor_size = ImVec2(w, h);
        g_resource_monitor_pos = ImVec2((displaySize.x - w) / 2.0f, (displaySize.y - h) / 2.0f);
        g_resource_monitor_inited = true;
    }

    ImGui::SetNextWindowSize(g_resource_monitor_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_resource_monitor_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.9f);

    bool open = ImGui::Begin("资源监控", &g_show_resource_monitor);
    if (open) {
        g_resource_monitor_pos = ImGui::GetWindowPos();
        g_resource_monitor_size = ImGui::GetWindowSize();

        ResourceStats rs;
        GetResourceStats(&rs);
        ResourcePeaks pk;
        GetResourcePeaks(&pk);

        // ===== 帧率 =====
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 帧率 ===");
        float frameTime = (displayFPS > 0.1f) ? (1000.0f / displayFPS) : 0.0f;
        ImVec4 fpsColor = (displayFPS >= 55.0f) ? ImVec4(0.4f, 1.0f, 0.4f, 1.0f)
                        : (displayFPS >= 30.0f) ? ImVec4(1.0f, 1.0f, 0.4f, 1.0f)
                        : ImVec4(1.0f, 0.4f, 0.4f, 1.0f);
        ImGui::TextColored(fpsColor, "FPS: %.1f    帧时间: %.2f ms", displayFPS, frameTime);

        ImGui::Separator();

        // ===== 内存 =====
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 内存 ===");
        if (!rs.valid) {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "采样中…");
        } else {
            auto kbToMb = [](long kb) { return (float)kb / 1024.0f; };
            ImGui::Text("PSS 总量:  %.1f MB  RSS: %.1f MB", kbToMb(rs.pssTotal), kbToMb(rs.rss));
            ImGui::TextColored(ImVec4(0.7f, 0.9f, 1.0f, 1.0f),
                "Dex: %.1f MB   Native: %.1f MB", kbToMb(rs.pssDex), kbToMb(rs.pssNative));
            if (pk.valid) {
                ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                    "峰值 PSS/RSS: %.1f / %.1f MB", kbToMb(pk.pssPeak), kbToMb(pk.rssPeak));
            }
        }

        ImGui::Separator();

        // ===== CPU / GPU =====
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== CPU / GPU ===");
        if (rs.valid) {
            ImVec4 cpuColor = (rs.cpuPercent >= 80.0f) ? ImVec4(1.0f, 0.4f, 0.4f, 1.0f)
                             : (rs.cpuPercent >= 50.0f) ? ImVec4(1.0f, 1.0f, 0.4f, 1.0f)
                             : ImVec4(0.4f, 1.0f, 0.4f, 1.0f);
            ImGui::TextColored(cpuColor, "CPU: %.1f%%", rs.cpuPercent);

            if (rs.gpuPercent >= 0) {
                ImVec4 gpuColor = (rs.gpuPercent >= 80.0f) ? ImVec4(1.0f, 0.4f, 0.4f, 1.0f)
                                 : (rs.gpuPercent >= 50.0f) ? ImVec4(1.0f, 1.0f, 0.4f, 1.0f)
                                 : ImVec4(0.4f, 1.0f, 0.4f, 1.0f);
                ImGui::TextColored(gpuColor, "GPU: %.1f%%", rs.gpuPercent);
            } else {
                ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "GPU: N/A");
            }

            if (pk.valid) {
                ImGui::TextColored(ImVec4(0.6f, 0.6f, 0.6f, 1.0f),
                    "峰值 CPU/GPU: %.1f%% / %.1f%%", pk.cpuPeak, pk.gpuPeak);
            }

            // ★ 显示抓拍到的幽灵线程
            PeakThreadInfo pt;
            GetPeakThread(&pt);
            if (pt.valid && pt.maxCpu >= 1.0f) {
                ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.2f, 1.0f), 
                    "历史最高线程: %s (TID: %d)", pt.name, pt.tid);
                ImGui::SameLine();
                if (pt.maxCpu >= 50.0f) {
                    ImGui::TextColored(ImVec4(1.0f, 0.2f, 0.2f, 1.0f), "[%.1f%%]", pt.maxCpu);
                } else {
                    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.2f, 1.0f), "[%.1f%%]", pt.maxCpu);
                }
            }
        }

        ImGui::Separator();

        // ===== 启动曲线 =====
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 启动曲线（最近 60 秒）===");
        {
            static TimelinePoint tlBuf[TIMELINE_MAX];
            int tlCount = 0;
            GetTimeline(tlBuf, &tlCount);

            if (tlCount < 2) {
                ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "采样中…");
            } else {
                static float cpuArr[TIMELINE_MAX];
                static float pssArr[TIMELINE_MAX];
                static float fpsArr[TIMELINE_MAX];
                for (int i = 0; i < tlCount; i++) {
                    cpuArr[i] = tlBuf[i].cpuPercent;
                    pssArr[i] = tlBuf[i].pssMb;
                    fpsArr[i] = tlBuf[i].fps;
                }

                ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.4f, 1.0f), "CPU%%  时间 0 → %.1fs", tlBuf[tlCount - 1].timeSec);
                ImGui::PushStyleColor(ImGuiCol_PlotLines, ImVec4(1.0f, 0.6f, 0.3f, 1.0f));
                ImGui::PlotLines("##cpu_plot", cpuArr, tlCount, 0, nullptr, 0.0f, 100.0f, ImVec2(-1, 220));
                ImGui::PopStyleColor();

                ImGui::TextColored(ImVec4(0.6f, 0.9f, 1.0f, 1.0f), "PSS(MB)");
                ImGui::PushStyleColor(ImGuiCol_PlotLines, ImVec4(0.4f, 0.8f, 1.0f, 1.0f));
                float pssMax = 0.0f;
                for (int i = 0; i < tlCount; i++) if (pssArr[i] > pssMax) pssMax = pssArr[i];
                if (pssMax < 50.0f) pssMax = 50.0f;
                ImGui::PlotLines("##pss_plot", pssArr, tlCount, 0, nullptr, 0.0f, pssMax * 1.1f, ImVec2(-1, 180));
                ImGui::PopStyleColor();

                ImGui::TextColored(ImVec4(0.6f, 1.0f, 0.6f, 1.0f), "FPS");
                ImGui::PushStyleColor(ImGuiCol_PlotLines, ImVec4(0.4f, 1.0f, 0.4f, 1.0f));
                ImGui::PlotLines("##fps_plot", fpsArr, tlCount, 0, nullptr, 0.0f, 120.0f, ImVec2(-1, 140));
                ImGui::PopStyleColor();
            }
        }

        ImGui::Separator();

        // ===== 线程 Top =====
        ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "=== 线程 Top (共 %d 个) ===", rs.totalThreads);
        if (rs.valid && rs.topThreadCount > 0) {
            if (ImGui::BeginTable("##threads", 3,
                                  ImGuiTableFlags_Borders | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_ScrollY,
                                  ImVec2(0, 800))) { // ★ 表格高度 800
                // ★ 列宽加大：TID 120，CPU% 100
                ImGui::TableSetupColumn("TID",   ImGuiTableColumnFlags_WidthFixed, 120);
                ImGui::TableSetupColumn("Name",  ImGuiTableColumnFlags_WidthStretch);
                ImGui::TableSetupColumn("CPU%",  ImGuiTableColumnFlags_WidthFixed, 100);
                ImGui::TableHeadersRow();

                for (int i = 0; i < rs.topThreadCount; i++) {
                    ImGui::TableNextRow();
                    ImGui::TableNextColumn();
                    ImGui::Text("%d", rs.topThreads[i].tid);

                    ImGui::TableNextColumn();
                    if (rs.topThreads[i].cpuPercent >= 30.0f) {
                        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "%s",
                                           rs.topThreads[i].name);
                    } else if (rs.topThreads[i].cpuPercent >= 10.0f) {
                        ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.4f, 1.0f), "%s",
                                           rs.topThreads[i].name);
                    } else {
                        ImGui::Text("%s", rs.topThreads[i].name);
                    }

                    ImGui::TableNextColumn();
                    ImGui::Text("%.1f", rs.topThreads[i].cpuPercent);
                }
                ImGui::EndTable();
            }
        } else {
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "采样中…");
        }

        ImGui::Separator();
        ImGui::Spacing();

        float spacing = ImGui::GetStyle().ItemSpacing.x;
        float avail = ImGui::GetContentRegionAvail().x;
        float wBtn = (avail - spacing) * 0.5f;
        if (ImGui::Button("重置峰值", ImVec2(wBtn, 0))) {
            ResetResourcePeaks();
            ResetPeakThread();   // ★ 同时重置幽灵线程记录
            ShowToast("峰值已重置", 1.5);
        }
        ImGui::SameLine();
        if (ImGui::Button("关闭", ImVec2(wBtn, 0))) {
            g_show_resource_monitor = false;
        }

        ImGui::Spacing();
        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f),
            "启动后前 30 秒每 100ms 采样，之后每 500ms 采样");
    }

    RegisterMenuHitbox(g_show_resource_monitor, &g_hit_resource_active,
                       &g_hit_resource_x, &g_hit_resource_y,
                       &g_hit_resource_w, &g_hit_resource_h);
    ImGui::End();
}