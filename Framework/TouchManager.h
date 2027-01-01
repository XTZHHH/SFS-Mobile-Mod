#pragma once
#include <jni.h>
#include <atomic>

// ==============================================================================
// TouchManager.h —— 把游戏的触摸事件转成 ImGui 输入，并决定是否拦截
// ------------------------------------------------------------------------------
// 数据流：Java OnTouch -> HandleTouch -> (g_touch_* 全局) -> UIRenderer 每帧
//         读取并写入 ImGuiIO。
// 返回值 true 表示“模组消费了这次触摸”，Java 侧不再交给 Unity。
//
// 核心原则：
//   1. 只有落在已登记窗口命中区（或悬浮球）内的 DOWN 才会被捕获；
//      未命中的 DOWN 直接放行，游戏照常操作。
//   2. 一旦某个手势被捕获，该手势后续的 MOVE/UP 都归模组，避免手指划出
//      窗口后游戏和 UI 同时响应。
//   3. Android 可能漏发 UP/CANCEL，因此 DOWN 总会重置状态、UP/CANCEL 总会
//      释放；另有序列号与看门狗兜底。
// ==============================================================================

// 每次 ACTION_DOWN 递增，渲染线程据此检测“上一次 DOWN 的 UP 丢了”并补一次释放
extern std::atomic<int> g_touch_down_seq;

// 初始化命中区登记表（由 Main.cpp 的 UI 线程调用一次）。
void InitTouchManager();

// 处理一次触摸。action 为 Android MotionEvent 的动作码（见实现文件注释）。
bool HandleTouch(jint action, jfloat x, jfloat y);