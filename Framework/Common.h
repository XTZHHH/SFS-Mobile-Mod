#ifndef SFSMOD_COMMON_H
#define SFSMOD_COMMON_H

#pragma once

// ==============================================================================
// Common.h —— 全局状态与跨模块接口总表
// ------------------------------------------------------------------------------
// 本文件是整个模组的“公共头”。构建脚本用 -include Framework/Common.h 强制包含它，
// 因此几乎所有 .cpp 都能直接访问这里的声明。
//
// 在整体流程中的位置：
//   Main.cpp（入口线程）-> IL2CPP.cpp / Il2CppInit.cpp（拿到 il2cpp API 与类）
//   -> UIRenderer.cpp（Hook eglSwapBuffers，每帧渲染）
//   -> Menu.cpp（每帧画所有窗口）-> TouchManager.cpp（触摸命中与拦截）
//
// 本文件只放“声明”，定义分别在：
//   - Global.cpp：所有全局变量与两个 Safe 存取函数
//   - 各功能模块 .cpp：GetCurrentTime / ShowToast / FindClassByNameAcrossAssemblies 等
//
// 命名约定（新增菜单请沿用）：
//   g_show_xxx      窗口是否显示，由主菜单复选框或悬浮球切换
//   g_xxx_pos/size  窗口位置/尺寸，单位为屏幕像素（ImGui DisplaySize 坐标系，
//                   左上角为原点，未做 DPI 归一化——游戏已按物理分辨率渲染）
//   g_xxx_inited    是否已完成首次居中/裁剪。为 true 后不再自动摆放，
//                   否则会覆盖用户拖动后的位置
//   g_hit_xxx_*     窗口命中矩形（active/x/y/w/h），由 UI/MenuCommon.cpp 的
//                   RegisterMenuHitbox 每帧写入，TouchManager 读取后决定拦截触摸
//
// 常见坑：
//   1. g_hit_* 与 g_show_* 必须成对维护。只改一个会出现“窗口关不掉”或
//      “窗口看不见但仍然吃掉触摸”。
//   2. 跨线程共享的量（渲染线程 / 游戏线程 / 后台轮询线程）一律用 std::atomic，
//      普通 bool 与 ImVec2 只在渲染线程读写。
//   3. 单位：距离 m（轨道相关字段另外注明 km）、时间 s、角度 deg、速度 m/s、
//      加速度 m/s^2、质量 kg。温度沿用游戏内部单位（开尔文）。
// ==============================================================================

#include <cstdint>
#include <cstddef>
#include <cstdio>
#include <vector>
#include <string>
#include <mutex>
#include <atomic>
#include <map>
#include <utility>
#include <jni.h>
#include "imgui.h"

// ==============================================================================
// 1. 基础结构体与类型定义
// ------------------------------------------------------------------------------
// 这三个结构体用于“零件编辑器”缓存游戏里的变量模块：
//   name          变量名（游戏内显示名，C# string 转成的 UTF-8）
//   value         当前值
//   runtimeVarPtr 运行时变量对象（IL2CPP 裸指针，交给 GCGuard 保护）
//   saveObjPtr    存档里的变量对象（蓝图导出/导入时回写用）
// 注意这些指针都是托管对象的裸指针，跨帧持有必须经过 GCGuard，
// 否则一次 GC 就可能把它们清成悬空指针。
// ==============================================================================
struct PartVariable { std::string name; double value; void* saveObjPtr; void* runtimeVarPtr; };
struct BoolVariable { std::string name; bool value; void* runtimeVarPtr; void* saveObjPtr; };
struct TextVariable { std::string name; std::string value; void* runtimeVarPtr; void* saveObjPtr; };
// 模组自用的小型三维向量，用于在 UI 与逻辑之间传递尺寸/坐标，
// 与 Unity 的 UnityEngine.Vector3（托管结构体）不是同一个东西，不能混用。
struct Vector3 { float x, y, z; };

// 只做前置声明：这些是 IL2CPP 运行时内部类型，真正的定义在 il2cpp 头文件里。
// 模组不需要它们的布局（除了 StringUtil.cpp 里按偏移访问 Il2CppString），
// 声明成不完整类型即可编译并传递指针，避免引入整个 il2cpp API 头。
struct Il2CppDomain; struct Il2CppAssembly; struct Il2CppImage;
struct Il2CppClass; struct FieldInfo; struct MethodInfo;
struct Il2CppException; struct Il2CppType; struct Il2CppString;
struct Il2CppObject; struct Il2CppArray;

// 调试用的旁路数据：飞行逻辑算出来的油门/转向，以及局部速度分量。
// 由飞行 Hook 填充，仅用于显示，不参与控制闭环。
struct DebugData {
    float outThrottle, inThrottle, turnAxis;
    float locVelX, locVelY;
};
extern DebugData g_debugData;

// ==============================================================================
// 2. IL2CPP 引擎函数指针声明
// ------------------------------------------------------------------------------
// il2cpp 的导出 API 无法在编译期链接（模组是独立 .so，游戏加载后才存在），
// 所以这里全部声明成函数指针，由 Framework/IL2CPP.cpp 在运行时 dlsym 填充。
// 调用前必须确认 il2cpp_ready，且当前线程已 il2cpp_thread_attach，
// 否则访问托管堆/元数据可能直接崩溃或触发断言。
// ==============================================================================
extern Il2CppDomain* (*il2cpp_domain_get)();
extern const Il2CppAssembly** (*il2cpp_domain_get_assemblies)(const Il2CppDomain*, size_t*);
extern Il2CppImage* (*il2cpp_assembly_get_image)(const Il2CppAssembly*);
extern size_t (*il2cpp_image_get_class_count)(const Il2CppImage*);
extern Il2CppClass* (*il2cpp_image_get_class)(const Il2CppImage*, size_t);
extern const char* (*il2cpp_class_get_name)(Il2CppClass*);
extern Il2CppClass* (*il2cpp_class_from_name)(const Il2CppImage*, const char*, const char*);
extern FieldInfo* (*il2cpp_class_get_fields)(Il2CppClass*, void**);
extern const char* (*il2cpp_field_get_name)(FieldInfo*);
extern uint32_t (*il2cpp_field_get_flags)(FieldInfo*);
extern const Il2CppType* (*il2cpp_field_get_type)(FieldInfo*);
extern char* (*il2cpp_type_get_name)(const Il2CppType*);
extern FieldInfo* (*il2cpp_class_get_field_from_name)(Il2CppClass*, const char*);
extern void (*il2cpp_field_static_get_value)(FieldInfo*, void*);
extern void (*il2cpp_field_get_value)(void*, FieldInfo*, void*);
extern void (*il2cpp_field_set_value)(void*, FieldInfo*, const void*);
extern Il2CppClass* (*il2cpp_object_get_class)(void*);
extern MethodInfo* (*il2cpp_class_get_method_from_name)(Il2CppClass*, const char*, int);
extern void* (*il2cpp_runtime_invoke)(const MethodInfo*, void*, void**, Il2CppException**);
extern void (*il2cpp_thread_attach)(Il2CppDomain*);
extern uint16_t* (*il2cpp_string_chars)(Il2CppString*);
extern void* (*il2cpp_object_unbox)(Il2CppObject*);
extern Il2CppObject* (*il2cpp_value_box)(Il2CppClass*, void*);
extern const MethodInfo* (*il2cpp_class_get_methods)(Il2CppClass*, void**);
extern const char* (*il2cpp_method_get_name)(const MethodInfo*);
extern uint32_t (*il2cpp_method_get_param_count)(const MethodInfo*);
extern const Il2CppType* (*il2cpp_method_get_return_type)(const MethodInfo*);
extern size_t (*il2cpp_field_get_offset)(FieldInfo*);
extern Il2CppClass* (*il2cpp_class_from_il2cpp_type)(const Il2CppType*);
extern bool (*il2cpp_class_is_valuetype)(const Il2CppClass*);
extern bool (*il2cpp_class_is_assignable_from)(Il2CppClass*, Il2CppClass*);
extern Il2CppClass* (*il2cpp_class_get_parent)(Il2CppClass*);
extern const Il2CppType* (*il2cpp_method_get_param)(const MethodInfo*, uint32_t);
extern const char* (*il2cpp_class_get_namespace)(Il2CppClass*);
extern const char* (*il2cpp_image_get_name)(const Il2CppImage*);
extern Il2CppObject* (*il2cpp_type_get_object)(const Il2CppType*);
extern const Il2CppType* (*il2cpp_class_get_type)(Il2CppClass*);
extern size_t (*il2cpp_class_instance_size)(Il2CppClass*);
extern Il2CppObject* (*il2cpp_object_new)(const Il2CppClass*);
extern Il2CppArray* (*il2cpp_array_new)(Il2CppClass*, uintptr_t);
extern Il2CppClass* (*il2cpp_class_get_element_class)(Il2CppClass*);
// il2cpp ≥2022.2 的 GC 句柄是 64 位不透明值（旧版才是 uint32 索引）。
// 必须按指针宽度保存：截断后再传给 free/get_target 会直接 SIGSEGV。
using Il2CppGCHandle = void*;
extern Il2CppGCHandle (*il2cpp_gchandle_new)(Il2CppObject*, bool pinned);
extern void (*il2cpp_gchandle_free)(Il2CppGCHandle);
extern Il2CppObject* (*il2cpp_gchandle_get_target)(Il2CppGCHandle);
extern Il2CppString* (*il2cpp_string_new)(const char*);
extern const Il2CppClass** (*il2cpp_class_get_interfaces)(Il2CppClass*, void**);
extern MethodInfo* (*il2cpp_object_get_virtual_method)(Il2CppObject*, const MethodInfo*);

// ==============================================================================
// 3. 核心全局状态
// ------------------------------------------------------------------------------
// gameDomain       当前 AppDomain，所有线程 attach 与反射调用的入口
// gameImage        Assembly-CSharp 的 image（游戏逻辑所在程序集）
// cached*Class     启动时缓存的类/字段，避免每帧按名字查找（反射很慢）
// il2cpp_ready     API 与关键类都就绪后置 true，其它模块以此判断能否碰游戏对象
// ==============================================================================
extern Il2CppDomain* gameDomain;
extern Il2CppImage* gameImage;
extern Il2CppClass* cachedBuildManagerClass;
extern FieldInfo* cachedInstanceField;
extern Il2CppClass* cachedDoubleClass;
extern Il2CppClass* cachedBooleanClass;
extern bool il2cpp_ready;

// 应用是否处于后台。由渲染钩子根据 EGL 上下文有效性维护：
// 切后台/息屏时上下文失效置 true，恢复渲染置 false。
// 模组自身的常驻线程与钩子在后台应跳过游戏对象访问，避免进程被回收时崩溃。
extern std::atomic<bool> g_app_paused;
inline bool IsAppPaused() { return g_app_paused.load(std::memory_order_relaxed); }

// JavaVM 由 JNI_OnLoad 保存；g_bridge_class 是 com.sfsmod.SFSModNative 的全局引用。
// 全局引用不会随局部引用表清空而失效，可以长期跨线程使用；
// 代价是永不释放（模组生命周期与进程一致，故可接受）。
extern JavaVM* g_vm;
extern jclass g_bridge_class;

// ==============================================================================
// 4. 通用工具与日志
// ------------------------------------------------------------------------------
// GetCurrentTime 使用 CLOCK_MONOTONIC（单调时钟），不受系统时间修改影响，
// 适合做超时/看门狗/FPS 统计；不要用它换算日历时间。
// ==============================================================================
double GetCurrentTime();
void ShowToast(const char* text, double seconds);
Il2CppClass* FindClassByNameAcrossAssemblies(const char* targetName);
std::string Il2CppStringToUtf8(Il2CppString* s);

extern char g_toast_text[384];
extern double g_toast_until;

// ==============================================================================
// 5. 零件与变量系统 (Features/Part)
// ------------------------------------------------------------------------------
// 当前选中零件的指针在游戏线程（Hook 写入）与渲染线程（UI 读取）之间共享，
// 因此用 atomic。g_currentPartHandle 只是“指针低 32 位”的变更标记，
// 不是真正的 GCHandle——它用于让 UI 检测对象是否换了，不能拿来取对象。
// ==============================================================================
extern std::atomic<void*>     g_currentPart;
extern std::atomic<uint32_t>  g_currentPartHandle;
extern char g_current_part_name[128];
// 零件编辑缓冲（虚拟变量 @scale/@pos/@rot 的当前值）：
//   g_scale_x/y/z  缩放倍数，1.0 = 原始尺寸（x/y 用于 UI，z 预留）
//   g_pos_x/y      位置，单位与游戏 Transform 一致（g_pos_method==2 时为本地坐标）
//   g_rot_z        Z 轴旋转角，单位 deg，归一化到 -180~180
extern std::atomic<float> g_scale_x, g_scale_y, g_scale_z;
extern std::atomic<float> g_pos_x, g_pos_y, g_pos_z;
extern std::atomic<float> g_rot_z;
// 当前零件温度，单位 °C。特殊值约定（游戏侧同样按此判断）：
//   NaN      = 永不烧毁
//   -Inf     = 正常受热
//   其它值   = 实际温度
extern std::atomic<float> g_current_temp;
// 位置读写方式：读取时记录用的是世界坐标还是本地坐标（2 = localPosition），
// 写回时必须用同一种，否则物体会瞬间跳到别处。
extern std::atomic<int>   g_pos_method;

void SetCurrentPartSafe(void* part);
void* GetCurrentPartSafe();

// 零件变量快照。后台/游戏线程填充，UI 读取；读写两侧都必须持有 g_varMutex。
extern std::vector<PartVariable> g_partVariables;
extern std::vector<BoolVariable> g_boolVariables;
extern std::vector<TextVariable> g_textVariables;
extern std::mutex g_varMutex;

// 延迟写入队列：UI 线程只入队，真正的 il2cpp 写操作在游戏线程/轮询线程执行。
// 这是避免在渲染线程里调用 il2cpp_field_set_value（可能触发 GC/异常）的关键设计。
// g_has_pending_* 是给后台线程的快速无锁判断，避免每帧都去抢锁。
extern std::vector<std::pair<std::string, double>> g_pending_writes;
extern std::mutex g_write_mutex;
extern std::atomic<bool> g_has_pending_writes;
extern std::atomic<bool> g_skip_refresh_once;
extern std::atomic<bool> g_pending_burn_apply;

extern std::vector<std::pair<std::string, std::string>> g_pending_string_writes;
extern std::mutex g_string_write_mutex;
extern std::atomic<bool> g_has_pending_string_writes;

extern std::vector<std::string> g_pending_fragment_writes;
extern std::mutex g_fragment_write_mutex;
extern std::atomic<bool> g_has_pending_fragment_writes;

extern std::map<std::string, double> g_bool_override_until;
extern std::mutex g_bool_override_mutex;
// UI 当前渲染空间（EGL Surface 尺寸）。TouchManager 用它把归一化坐标还原成 ImGui 坐标。
extern volatile int glWidth, glHeight;

// ==============================================================================
// 6. 飞行控制 (Features/Flight)
// ------------------------------------------------------------------------------
// FlightTelemetry 是一份“为 UI 准备好的飞行数据快照”，由飞行遥测模块在游戏线程
// 采样后整体写入，UI 线程只读。字段单位见下方分组说明。
// 注意：这些字段是采样值，可能滞后 1~2 帧，不要用于需要严格同步的物理计算。
// ==============================================================================
struct FlightTelemetry {
    // ── 基础状态（均为采样值）──
    // mass kg；altitude 距海平面高度 m；speed 速率 m/s；acceleration m/s^2；
    // gForce 过载（无量纲，1.0 表示 1g）；rotation 姿态角 deg；
    // angularVelocity 角速度 °/s；gravity 重力加速度 m/s^2
    float mass, altitude, speed, acceleration, gForce, rotation, angularVelocity, gravity;
    // 火箭/行星名字缓存，由采样线程写入，UI 直接显示，勿跨线程改写
    char rocketName[64], planetName[64];
    // 行星参数：半径 m、海平面大气密度 kg/m^3、当前位置大气密度 kg/m^3、行星质量 kg
    double planetRadius, seaLevelDensity, currentDensity, planetMass;
    // 速度分解：垂直/水平分量 m/s；velocityAngle 速度方向角 deg（相对当地水平）；
    // progradeError 实际速度方向与目标顺行方向的偏差 deg
    float verticalSpeed, horizontalSpeed, velocityAngle, progradeError;
    // 当地重力加速度 m/s^2（随高度衰减，与上面的 gravity 可能是不同来源）
    float localGravity;
    // 当前推力折算的加速度 m/s^2
    float thrustAccel;
    // 推重比（TWR，无量纲）；twrValid 为 false 时上面两个值无意义；
    // twrOnGround 表示是否处于着陆/地面状态（地面推重比要考虑支撑力）
    float twr;
    bool  twrValid;
    bool  twrOnGround;
    // ── Δv（齐奥尔科夫斯基火箭方程）估算 ──
    // dvTotal 全箭总 Δv m/s；dvBurnTime 当前级剩余燃烧时间 s；
    // dvInitialMass / dvFinalMass 初始/最终质量 kg；dvStageCount 参与计算的级数；
    // dvInfinite 表示存在比冲无穷大的发动机（如某些 MOD 部件），Δv 视为无穷；
    // dvValid 为 false 时整组数据不可信
    float dvTotal;
    float dvBurnTime;
    float dvInitialMass;
    float dvFinalMass;
    int   dvStageCount;
    bool  dvValid;
    bool  dvInfinite;
    // 每级 Δv(m/s)、燃烧时间(s)、质量比 m0/m1。
    // 质量比用于按火箭方程反解“部分级点火”所需时间，比线性插值精确得多。
    float dvStageValues[8];
    float dvStageBurnTime[8];
    float dvStageMassRatio[8];   // ★ 每级质量比 m0/m1（用于火箭方程精确求解部分级点火时长）
    // 是否拿得到轨道根数（未入轨、刚起飞或数据缺失时为 false）
    bool hasOrigin;
    bool hasOrbit;
    // 轨道参数：远/近点高度 m、周期 s、偏心率（0~1，越大越扁）；
    // longitude 当前经度 deg
    double apoapsisHeight, periapsisHeight, orbitalPeriod, eccentricity;
    float longitude;
    // 到远/近点剩余时间 s（可正可负，负值表示已过该点）
    float timeToApoapsis;
    float timeToPeriapsis;
    // 推力相关：当前活动级最大总推力 N、当前实际总推力 N、最大/当前推重比
    float maxThrust;      // ★ 新增：当前活动级最大总推力
    float currentThrust;  // ★ 新增：当前实际总推力
    float maxTWR;         // ★ 新增：最大推重比
    float currentTWR;     // ★ 新增：当前实际推重比
};
extern FlightTelemetry g_flightData;

extern Il2CppObject* s_playerRocket;
extern std::atomic<uint32_t> s_playerRocketHandle;
void SetPlayerRocketSafe(Il2CppObject* rocket);
Il2CppObject* GetPlayerRocketSafe();

extern bool g_show_flight_telemetry;
// 每个窗口都遵循同一套“四件套”：
//   g_xxx_pos/size   窗口左上角与尺寸（像素）
//   g_xxx_inited     是否已完成首次摆放（false 时窗口会自动居中/贴边）
//   g_hit_xxx_active 命中区是否有效（窗口不可见时必须为 false，否则会继续吞触摸）
//   g_hit_xxx_x/y/w/h 命中矩形（像素）
extern ImVec2 g_flight_pos, g_flight_size;
extern bool g_flight_inited;
extern bool g_hit_flight_active;
extern float g_hit_flight_x, g_hit_flight_y, g_hit_flight_w, g_hit_flight_h;

// ==============================================================================
// 7. 建造与网格系统 (Features/Build)
// ------------------------------------------------------------------------------
// 建造相关参数由 BuildHooks 在游戏线程读写，UI 只负责展示与入队修改。
// 旋转/网格旋转单位为角度 deg；相机距离单位为游戏世界单位（与零件尺寸同量纲）。
// ==============================================================================
extern bool g_show_build_settings;
extern ImVec2 g_build_settings_pos, g_build_settings_size;
extern bool g_build_settings_inited;
extern bool g_hit_buildset_active;
extern float g_hit_buildset_x, g_hit_buildset_y, g_hit_buildset_w, g_hit_buildset_h;

// 建造旋转/网格：
//   g_rotationDegrees      当前零件的建造旋转角（deg）
//   g_burn_intensity       尾焰/粒子强度 0~1
//   g_burn_angle           尾焰角度 deg（不同引擎表现不同）
//   g_burn_x               尾焰横向偏移（游戏世界单位）
//   g_grid_rotation_deg    网格旋转角 deg（用户设定的目标值）
//   g_applied_grid_rotation 已经应用到游戏的网格角度，避免每帧重复写
extern float g_rotationDegrees;
extern std::atomic<float> g_burn_intensity;
extern std::atomic<float> g_burn_angle;
extern std::atomic<float> g_burn_x;

extern std::atomic<float> g_grid_rotation_deg;
extern std::atomic<float> g_applied_grid_rotation;
// 相机缩放覆盖：开启后把游戏相机的最小/最大距离替换成下面的值。
// g_camera_read_pending 表示“需要用游戏当前值重新初始化上下限”。
extern std::atomic<bool>  g_camera_zoom_override;
extern std::atomic<float> g_camera_min_distance;
extern std::atomic<float> g_camera_max_distance;
extern std::atomic<bool>  g_camera_read_pending;

// 建造相关的一次性开关补丁：解锁新建造 / 禁用自适应逻辑
extern std::atomic<bool> g_new_build_unlocked;
extern std::atomic<bool> g_adapt_disabled;

// ==============================================================================
// 8. 覆盖系统 (Features/Overlay)
// ------------------------------------------------------------------------------
// 图片覆盖：把用户提供的 PNG 贴到屏幕指定位置（如仪表盘贴图），
// 每个实例的偏移/缩放/透明度由 g_overlays 管理（见 OverlayRenderer.h）。
// ==============================================================================
extern bool g_show_overlay_menu;
extern ImVec2 g_overlay_pos, g_overlay_size;
extern bool g_overlay_inited;
extern bool g_hit_overlay_active;
extern float g_hit_overlay_x, g_hit_overlay_y, g_hit_overlay_w, g_hit_overlay_h;
extern int g_overlay_edit_idx;

// ==============================================================================
// 9. 资源监控 (Features/Monitor)
// ------------------------------------------------------------------------------
// 显示 FPS、内存、线程数等进程级指标，由独立后台线程采样。
// ==============================================================================
extern bool g_show_resource_monitor;
extern ImVec2 g_resource_monitor_pos, g_resource_monitor_size;
extern bool g_resource_monitor_inited;
extern bool g_hit_resource_active;
extern float g_hit_resource_x, g_hit_resource_y, g_hit_resource_w, g_hit_resource_h;

// ==============================================================================
// 10. UI 与菜单通用状态 (UI)
// ------------------------------------------------------------------------------
// 关键约定：
//   - g_show_menu 等“窗口可见标志”同时被 UI 绘制和 TouchManager 命中判断使用。
//   - g_menu_toggle_pending 由 Java 层（音量键）置位，渲染线程在帧首消费，
//     避免在 Java 回调线程里直接改 ImGui 状态。
//   - g_modal_popup_active 让 TouchManager 在弹窗期间拦截整屏触摸（带 10s 超时
//     兜底，防止弹窗状态卡死导致整台手机点不动）。
// ==============================================================================
extern bool g_show_menu;
extern bool g_show_part_editor;
extern bool g_show_log_window;
extern std::atomic<bool> g_menu_toggle_pending;
extern std::atomic<bool> g_modal_popup_active;
extern std::atomic<bool> g_popupOpenNow;
extern bool g_use_float_button;

extern float displayFPS;   // 由 eglSwapBuffers 钩子统计的渲染帧率

// 主菜单 / 零件编辑器 / 日志窗口的位置、尺寸与首次摆放标志
extern ImVec2 g_main_menu_pos, g_main_menu_size;
extern bool g_main_menu_inited;
extern ImVec2 g_part_editor_pos, g_part_editor_size;
extern bool g_part_editor_inited;
extern ImVec2 g_log_pos, g_log_size;
extern bool g_log_inited;
extern bool g_log_auto_scroll;

// 命中区（像素矩形）：只有 active 为 true 时 TouchManager 才会读取
extern bool g_hit_main_active;
extern float g_hit_main_x, g_hit_main_y, g_hit_main_w, g_hit_main_h;
extern bool g_hit_part_active;
extern float g_hit_part_x, g_hit_part_y, g_hit_part_w, g_hit_part_h;
extern bool g_hit_log_active;
extern float g_hit_log_x, g_hit_log_y, g_hit_log_w, g_hit_log_h;
// 数字键盘弹窗的命中区。弹窗关闭时必须把 active 置 false，否则整屏被吞触摸。
extern bool g_hit_pad_active;
extern float g_hit_pad_x, g_hit_pad_y, g_hit_pad_w, g_hit_pad_h;

// 各参数的 +/- 步长；g_font_scale 为 ImGui 全局字体缩放倍率（1.0 = 默认）
extern float g_step_scale, g_step_pos, g_step_rot, g_step_var, g_font_scale;
// 数字键盘编辑状态：
//   g_edit_idx      正在编辑的列表项下标（-1 = 无）
//   g_edit_buf      输入缓冲（最多 31 字符 + 结尾 0）
//   g_edit_popup_open 弹窗是否打开
//   g_edit_var_name 目标键名：'#' 开头为模组配置，'@' 开头为零件虚拟变量，
//                   其余为零件变量名
extern int g_edit_idx;
extern char g_edit_buf[32];
extern bool g_edit_popup_open;
extern std::string g_edit_var_name;

// 触摸中转：TouchManager（JNI/游戏线程）写，UIRenderer（渲染线程）每帧读，
// 因此用 atomic 并用 g_touch_mutex 保证“坐标 + 按下状态”成对更新，
// 避免读到一半新一半旧（例如坐标已更新但按下状态还是上一帧的）。
// 坐标单位：屏幕像素；g_touch_down 表示“当前按下且已被模组捕获”。
extern std::atomic<bool>  g_touch_down;
extern std::atomic<float> g_touch_x, g_touch_y;
extern std::mutex g_touch_mutex;
// 软键盘请求：UI 线程只置标志，渲染线程（已附着 JNI 环境）再调用 Java 方法，
// 避免在非 Java 线程直接操作 InputMethodManager 导致崩溃。
extern std::atomic<bool> g_show_keyboard_pending;
extern std::atomic<bool> g_hide_keyboard_pending;

// 主题色 RGBA（0~1）。g_theme_needs_apply 为 true 时，UIRenderer 在下一帧
// NewFrame 之前把颜色写进 ImGuiStyle；不要在绘制中途改 Style，否则同帧控件
// 会用到一半旧一半新的颜色。
extern float g_theme_bg[4];
extern float g_theme_frame[4];
extern float g_theme_button[4];
extern float g_theme_text[4];
extern bool g_theme_needs_apply;

// 在 Common.h 的 UI 部分加入：
extern bool g_collapse_flight_rocket;
extern bool g_collapse_flight_thrust;
extern bool g_collapse_flight_dv;
extern bool g_collapse_flight_nav;
extern bool g_collapse_flight_orbit;
extern bool g_collapse_flight_planet;

// 在 Common.h 底部新增：
extern bool g_collapse_part_scale;
extern bool g_collapse_part_pos;
extern bool g_collapse_part_rot;
extern bool g_collapse_part_temp;
extern bool g_collapse_part_vars;
extern bool g_collapse_part_bools;
extern bool g_collapse_part_strings;
extern bool g_collapse_part_burn;

// ==============================================================================
// 11. 自动控制 (AutoControl)
// ------------------------------------------------------------------------------
// 自动控制 = 油门/分级/转向/时间加速 + “自动发射入轨”状态机。
// 这里只放共享参数；状态机内部状态在 Features/AutoControl 里。
// 单位：高度 km、时间 s、角度 deg、TWR 无量纲、转弯角速度 °/s。
// ==============================================================================
extern bool g_show_auto_control;
extern ImVec2 g_auto_control_pos, g_auto_control_size;
extern bool g_auto_control_inited;
extern bool g_hit_auto_active;
extern float g_hit_auto_x, g_hit_auto_y, g_hit_auto_w, g_hit_auto_h;

// 独立入轨控制面板（窗口命中区，供 TouchManager 拦截触摸）
extern bool g_show_launch_menu;
extern ImVec2 g_launch_menu_pos, g_launch_menu_size;
extern bool g_launch_menu_inited;
extern bool g_hit_launch_active;
extern float g_hit_launch_x, g_hit_launch_y, g_hit_launch_w, g_hit_launch_h;

extern float g_autopilot_target_angle;   // 自动驾驶目标姿态角 deg（正 = 抬头）

// 自动控制各折叠区的展开状态（仅 UI 记忆，不参与控制）
extern bool g_acollapse_throttle;
extern bool g_acollapse_staging;
extern bool g_acollapse_turning;
extern bool g_acollapse_time;
extern bool g_acollapse_launch;

// 自动入轨高级参数（详见 Features/AutoControl/AutoLaunch.cpp）：
//   target_alt_km      目标圆轨道高度 km
//   alt_tol_km         高度容差 km
//   burn_lead_s        圆化点火提前量 s（按剩余燃烧时间提前关/点火）
//   max_lead_s         提前点火上限 s
//   turn_rate_max      重力转弯最大角速度 °/s（真空中限制转向速率，防抖动）
//   launch_dir         1=向东（顺地球自转），-1=向西
//   micro_apo_pct      进入微调阶段的远点高度比例 %
//   micro_twr          微调阶段目标推重比
extern float g_autolaunch_target_alt_km;
extern float g_autolaunch_alt_tol_km;
extern float g_autolaunch_burn_lead_s;
extern float g_autolaunch_max_lead_s;   // 最大提前点火/加速时间（秒）

// ★ 新增的自动入轨高级参数
//   start_turn_km   开始重力转弯的高度 km
//   turn_curve      转弯曲线形状系数（无量纲，越大前期越平缓）
//   turn_rate_max   最大转弯角速度 °/s
//   target_twr      上升段目标推重比（无量纲）
extern float g_autolaunch_start_turn_km;
extern float g_autolaunch_turn_curve;
extern float g_autolaunch_turn_rate_max;   // 重力转弯最大角速度（°/s，真空）
extern float g_autolaunch_target_twr;
extern int   g_autolaunch_launch_dir;
extern float g_autolaunch_micro_apo_pct;
extern float g_autolaunch_micro_twr;

// ★ 独立的“自动发射入轨”控制面板（从自动控制菜单里点开，不单独做悬浮球）
extern bool   g_show_launch_menu;
extern ImVec2 g_launch_menu_pos, g_launch_menu_size;
extern bool   g_launch_menu_inited;

// ★ 独立的“自动地月转移”面板（同样从自动控制菜单里点开）
extern bool   g_show_transfer_menu;
extern ImVec2 g_transfer_menu_pos, g_transfer_menu_size;
extern bool   g_transfer_menu_inited;
extern bool   g_hit_transfer_active;
extern float  g_hit_transfer_x, g_hit_transfer_y, g_hit_transfer_w, g_hit_transfer_h;
// 霍曼转移：点火前提前多少秒停车转向（独立于入轨面板的提前点火时间）
extern float  g_transfer_align_lead_s;
extern bool   g_transfer_hud_enabled;   // 转移燃烧 HUD 总开关（对准/主燃烧阶段显示）
extern int    g_transfer_capture_direction;    // +1=绕月顺向，-1=绕月逆向
extern char   g_transfer_target_name[64];      // 菜单指定的目标卫星名（空=跟随地图/自动）
extern float  g_transfer_capture_periapsis_km; // 目标近月点高度 km
extern float  g_transfer_capture_max_twr;      // 主燃烧末段精修推重比上限
extern bool   g_moon_circ_enabled;             // 进入月球后自动圆化
extern float  g_moon_circ_twr;                 // 圆化末端推重比上限（远点≤近点110%时生效）
extern float  g_moon_circ_apo_pct;             // 圆化限推阈值：远点 ≤ 近点 × 该百分比（默认110）

// ★ 入轨 HUD（屏幕顶部左右两侧的信息显示，自动发射时生效）
extern bool g_launch_hud_enabled;        // 总开关
extern bool g_launch_hud_show_pitch;     // 俯仰角度
extern bool g_launch_hud_show_stage_dv;  // 当前级剩余 Δv
extern bool g_launch_hud_show_burn_time; // 圆化剩余燃烧时间 / 总燃烧时间
extern bool g_launch_hud_show_burn_dv;   // 剩余 Δv / 入轨所需 Δv
extern int  g_launch_hud_side;           // 0=左右分列 1=全部左侧 2=全部右侧

#endif // SFSMOD_COMMON_H