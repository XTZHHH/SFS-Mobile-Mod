#pragma once

// ==============================================================================
// JniUtils.h —— 与 Java 层（UnityPlayerActivity）交互的几个小接口
// ------------------------------------------------------------------------------
// 这些函数都只能在 JNI 环境可用后调用（JNI_OnLoad 已执行）。
// 内部会处理线程 attach/detach，因此非 Java 线程（渲染线程）也能安全调用。
// ==============================================================================

// 调用 Java 静态无参方法（如 ShowKeyboard / HideKeyboard）。
// 方法签名必须为 ()V，否则 GetStaticMethodID 返回空、调用被静默跳过。
void CallJavaKeyboard(const char* methodName);

// 写 Java 静态字段 isFloatMode（Z/boolean），通知 Java 层是否显示悬浮球。
void SetJavaFloatMode(bool enabled);

// 取加载器下发的字体数据（进程生命周期内有效），outSize 返回字节数。
const char* GetFontDataPtr(int* outSize);