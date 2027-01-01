#include "MenuFlightTelemetry.h"
#include "Common.h"
#include "MenuCommon.h"
#include "Log.h"
#include "FlightTelemetry.h"
#include "imgui.h"
#include <cstdio>
#include <cmath>

// ==============================================================================
// MenuFlightTelemetry.cpp —— “飞行数据”面板
// ------------------------------------------------------------------------------
// 职责：把 FlightTelemetry 采集到的 g_flightData 渲染成 ImGui 浮动窗口，
//       包含火箭状态、推力/TWR、分级 Δv、导航、轨道、星球环境六块。
// 在整体流程中的位置：
//   只读 g_flightData，不采集、不计算(除少量显示换算)；数据由 Hook 每帧刷新。
// 被谁调用：主菜单绘制循环(UI)在每帧调用 DrawFlightTelemetry()。
// 关键点：
//   * 窗口矩形必须登记到 TouchManager(RegisterMenuHitbox)，否则触摸事件会被
//     游戏层先吃掉，面板按钮点不动、也无法拖动。
//   * 面板依赖“最近 0.2s 内是否收到火箭存活通知”判断是否在飞行场景。
// 单位：面板内部把质量显示为 T(吨)、推力 kN、高度 m 或 km、Δv m/s。
// ==============================================================================

// 绘制入口：每帧调用一次。未开启面板时清掉命中标记后直接返回。
void DrawFlightTelemetry() {
    if (!g_show_flight_telemetry) {
        g_hit_flight_active = false;
        return;
    }

    // ── 首次定位 ──
    // 等拿到有效的屏幕尺寸后，把窗口默认尺寸设为 420x680 并居中显示一次。
    ImVec2 displaySize = ImGui::GetIO().DisplaySize;
    if (!g_flight_inited && displaySize.x > 0 && displaySize.y > 0) {
        g_flight_size = ImVec2(420, 680);
        g_flight_pos = ImVec2((displaySize.x - 420) / 2.0f, (displaySize.y - 680) / 2.0f);
        g_flight_inited = true;
    }

    // FirstUseEver：只在用户还没手动拖过/改过大小时采用上面的默认位置与尺寸。
    ImGui::SetNextWindowSize(g_flight_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_flight_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.9f);

    bool open = ImGui::Begin("飞行数据", &g_show_flight_telemetry);
    if (open) {
        // 记录当前窗口位置/尺寸，供下次(以及命中区)使用。
        g_flight_pos = ImGui::GetWindowPos();
        g_flight_size = ImGui::GetWindowSize();

        // 刷新按钮：置强制标志，让下一帧 Tick 跳过降频立即采样，并弹提示。
        if (ImGui::Button("刷新数据", ImVec2(-1, 0))) {
            FlightTelemetry_ForceUpdate();
            ShowToast("已强制刷新", 1.0);
        }
        ImGui::Separator();

        // ── 是否处于飞行场景 ──
        // 依据“最近是否收到火箭存活心跳”判断。
        // 超时取 1.5s 而不是 0.2s：0.2s 太贴近单帧间隔，游戏掉帧/短暂卡顿，
        // 甚至暂停时都会让心跳断掉，面板就在“有数据”和“未检测到火箭”之间来回闪。
        // 暂停期间的心跳由 FlightTelemetry_SafeUpdate（后台线程）负责续上，
        // 所以暂停时面板会稳定停在暂停前最后一帧的数据上。
        // ★ 这里也不再调用 FlightTelemetry_ResetCache()：
        //   1) 它在渲染线程里释放 GCHandle / 读游戏对象，渲染线程没附着 il2cpp，
        //      有崩溃风险；2) 每次心跳抖动都清一次数据，正是面板闪烁的直接来源。
        //   真正的清理由游戏线程在场景切换（BuildState 变化）时完成。
        bool noRocket = !FlightTelemetry_IsRocketRecentlyAlive(1.5);

        if (noRocket) {
            ImGui::TextColored(ImVec4(1, 0, 0, 1), "未检测到玩家火箭");
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "请在飞行场景中使用");
        } else {
            // === 火箭状态 ===（质量/高度/速度/加速度/G力/姿态）
            if (CollapsingSection("=== 火箭状态 ===", &g_collapse_flight_rocket, ImVec4(0.4f, 1.0f, 0.4f, 1.0f))) {
                ImGui::Text("名字: %s", g_flightData.rocketName);
                ImGui::Text("质量: %.2f T", g_flightData.mass);
                ImGui::Text("高度: %.1f m", g_flightData.altitude);
                ImGui::Text("总速度: %.1f m/s", g_flightData.speed);
                ImGui::Text("加速度: %.2f m/s²", g_flightData.acceleration);
                ImGui::Text("G 力: %.2f g", g_flightData.gForce);
                ImGui::Text("姿态角: %.1f°", g_flightData.rotation);
            }

            // === 推力与推重比 ===
            // 推力在 g_flightData 中已是 kN；TWR 为无量纲比值(推力吨力/质量吨)。
            // 地面静止(twrOnGround)时实测加速度不可信，改显示提示而非数值。
            if (CollapsingSection("=== 推力与推重比 ===", &g_collapse_flight_thrust, ImVec4(0.6f, 1.0f, 1.0f, 1.0f))) {
                ImGui::Text("最大推力: %.1f kN", g_flightData.maxThrust);
                ImGui::Text("当前推力: %.1f kN", g_flightData.currentThrust);

                if (g_flightData.twrValid && !g_flightData.twrOnGround) {
                    float curTWR = g_flightData.currentTWR;
                    float maxTWR = g_flightData.maxTWR;

                    // 颜色分级：TWR>=1 绿(能起飞)，0.5~1 黄，其余红。
                    ImVec4 twrColor = (curTWR >= 1.0f) ? ImVec4(0.4f, 1.0f, 0.4f, 1.0f)
                                    : (curTWR >= 0.5f) ? ImVec4(1.0f, 0.8f, 0.3f, 1.0f)
                                                       : ImVec4(1.0f, 0.4f, 0.4f, 1.0f);
                    
                    ImGui::TextColored(twrColor, "当前推重比: %.2f", curTWR);
                    ImGui::TextColored(ImVec4(0.8f, 0.8f, 0.8f, 1.0f), "最大推重比: %.2f", maxTWR);
                    
                    const char* verdict = (curTWR >= 1.0f) ? "推力大于重力，正在加速" : "推力不足以克服重力";
                    if (curTWR < 0.02f) verdict = "发动机未点火 / 无推力";
                    ImGui::TextColored(twrColor, "%s", verdict);
                } else if (g_flightData.twrOnGround) {
                    ImGui::TextColored(ImVec4(0.6f, 0.8f, 1.0f, 1.0f), "推重比: 地面静止，无法准确测量");
                } else {
                    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "推重比: --（数据不足）");
                }
                
                ImGui::Text("局部重力: %.2f m/s²", g_flightData.localGravity);
                ImGui::Text("实测加速度: %.2f m/s²", g_flightData.thrustAccel);
            }

            // === 总 Δv ===
            // dvInfinite 表示沙盒开了无限燃料；dvValid=false 表示字段缺失/无引擎。
            // 分级明细最多显示 8 级(与 g_flightData 固定数组长度一致)。
            if (CollapsingSection("=== 总 Δv (模拟) ===", &g_collapse_flight_dv, ImVec4(1.0f, 0.7f, 0.4f, 1.0f))) {
                if (g_flightData.dvInfinite) {
                    ImGui::TextColored(ImVec4(1.0f, 1.0f, 0.4f, 1.0f), "Δv: ∞ (无限燃料)");
                } else if (g_flightData.dvValid) {
                    float dv = g_flightData.dvTotal;
                    // Δv 越大越绿：>=3000 绿、>=1000 黄、>=100 橙、否则红。
                    ImVec4 dvColor = (dv >= 3000.0f) ? ImVec4(0.4f, 1.0f, 0.4f, 1.0f)
                                  : (dv >= 1000.0f) ? ImVec4(1.0f, 0.9f, 0.4f, 1.0f)
                                  : (dv >= 100.0f)  ? ImVec4(1.0f, 0.7f, 0.4f, 1.0f)
                                                    : ImVec4(1.0f, 0.5f, 0.5f, 1.0f);
                    ImGui::TextColored(dvColor, "总 Δv: %.1f m/s", dv);
                    if (dv >= 1000.0f)
                        ImGui::TextColored(dvColor, "       = %.2f km/s", dv / 1000.0f);
                    ImGui::Text("燃烧时长: %.1f s", g_flightData.dvBurnTime);
                    ImGui::Text("检测到 %d 个可用分级", g_flightData.dvStageCount);

                    int stageCount = g_flightData.dvStageCount;
                    if (stageCount > 8) stageCount = 8;
                    if (stageCount < 0) stageCount = 0;
                    if (stageCount >= 1) {
                        ImGui::Spacing();
                        ImGui::TextColored(ImVec4(0.7f, 0.9f, 1.0f, 1.0f), "分级 Δv 明细:");
                        // 第 1 级(底部/先燃烧)用绿色突出，其余灰色。
                        for (int i = 0; i < stageCount; i++) {
                            float sv = g_flightData.dvStageValues[i];
                            float st = g_flightData.dvStageBurnTime[i];
                            ImVec4 sColor = (i == 0) ? ImVec4(0.4f, 1.0f, 0.6f, 1.0f)
                                                    : ImVec4(0.8f, 0.8f, 0.8f, 1.0f);
                            ImGui::TextColored(sColor, "  第 %d 级: %.1f m/s (%.1f s)",
                                i + 1, sv, st);
                        }
                    }
                } else {
                    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "Δv: --（未检测到引擎或字段缺失）");
                }
            }

            // === 导航数据 ===（垂直/水平速度，单位 m/s）
            if (CollapsingSection("=== 导航数据 ===", &g_collapse_flight_nav, ImVec4(1.0f, 0.6f, 0.2f, 1.0f))) {
                if (g_flightData.verticalSpeed > 0.5f) {
                    ImGui::TextColored(ImVec4(0.4f, 1.0f, 0.4f, 1.0f), "垂直速度: +%.1f m/s ↑", g_flightData.verticalSpeed);
                } else if (g_flightData.verticalSpeed < -0.5f) {
                    ImGui::TextColored(ImVec4(1.0f, 0.5f, 0.4f, 1.0f), "垂直速度: %.1f m/s ↓", g_flightData.verticalSpeed);
                } else {
                    ImGui::Text("垂直速度: %.1f m/s", g_flightData.verticalSpeed);
                }
                ImGui::Text("水平速度: %.1f m/s", g_flightData.horizontalSpeed);
            }

            // === 轨道数据 ===
            // 高度/周期换算成 km / 分钟；apoapsisHeight>=1e11 表示逃逸(远地点无穷)。
            if (CollapsingSection("=== 轨道数据 ===", &g_collapse_flight_orbit, ImVec4(0.8f, 0.6f, 1.0f, 1.0f))) {
                if (g_flightData.hasOrbit) {
                    ImGui::Text("当前经度: %.2f°", g_flightData.longitude);
                    ImGui::Spacing();

                    if (g_flightData.apoapsisHeight >= 1e11) {
                        ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.4f, 1.0f), "远地点: 逃逸轨道 (∞)");
                    } else {
                        ImGui::Text("远地点: %.2f km", g_flightData.apoapsisHeight / 1000.0);
                    }

                    if (g_flightData.periapsisHeight < 0.0) {
                        ImGui::TextColored(ImVec4(1.0f, 0.4f, 0.4f, 1.0f), "近地点: %.2f km (坠毁)", g_flightData.periapsisHeight / 1000.0);
                    } else {
                        ImGui::Text("近地点: %.2f km", g_flightData.periapsisHeight / 1000.0);
                    }

                    if (g_flightData.timeToApoapsis >= 0.0f) {
                        float ta = g_flightData.timeToApoapsis;
                        ImGui::Text("到远地点: %.1f s (%.1f min)", ta, ta / 60.0f);
                    } else {
                        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "到远地点: ∞ (逃逸)");
                    }

                    if (g_flightData.timeToPeriapsis >= 0.0f) {
                        float tp = g_flightData.timeToPeriapsis;
                        ImGui::Text("到近地点: %.1f s (%.1f min)", tp, tp / 60.0f);
                    } else {
                        if (g_flightData.apoapsisHeight >= 1e11) {
                            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "到近地点: 已过近拱点");
                        } else {
                            ImGui::Text("到近地点: --");
                        }
                    }

                    ImGui::Spacing();
                    if (g_flightData.eccentricity >= 1.0) {
                        ImGui::Text("偏心率: %.3f (逃逸)", g_flightData.eccentricity);
                    } else {
                        ImGui::Text("偏心率: %.4f", g_flightData.eccentricity);
                    }

                    if (g_flightData.orbitalPeriod > 0.0) {
                        float p_min = (float)g_flightData.orbitalPeriod / 60.0f;
                        if (p_min > 60.0f) {
                            ImGui::Text("轨道周期: %.2f 小时", p_min / 60.0f);
                        } else {
                            ImGui::Text("轨道周期: %.2f 分钟", p_min);
                        }
                    } else {
                        ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "轨道周期: 不适用 (未闭合)");
                    }
                } else {
                    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1.0f), "暂无轨道数据 (未进入太空或速度不足)");
                }
            }

            // === 星球环境 ===（名称/半径 km/表面重力 m/s²）
            if (CollapsingSection("=== 星球环境 ===", &g_collapse_flight_planet, ImVec4(0.6f, 0.8f, 1.0f, 1.0f))) {
                ImGui::Text("当前星球: %s", g_flightData.planetName);
                ImGui::Text("星球半径: %.1f km", g_flightData.planetRadius / 1000.0);
                ImGui::Text("表面重力: %.2f m/s²", g_flightData.gravity);
            }
        }
    }

    // ── 登记命中区(必须放在 End() 之前) ──
    // 把当前窗口矩形写入 g_hit_flight_* 全局变量；TouchManager 会读取这些变量，
    // 判断触摸是否落在面板内。若不登记：游戏会先消费触摸事件，导致面板按钮
    // 点不动/无法拖动。visible 传当前开关状态，关闭时会把 active 置 false。
    RegisterMenuHitbox(g_show_flight_telemetry, &g_hit_flight_active,
                       &g_hit_flight_x, &g_hit_flight_y,
                       &g_hit_flight_w, &g_hit_flight_h);
    ImGui::End();
}