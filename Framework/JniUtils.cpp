#include "JniUtils.h"
#include "Common.h"
#include "Log.h"
#include <cstring>
#include <cstdlib>
#include <jni.h>

static char* g_fontData = nullptr;
static int g_fontSize = 0;

// Main.cpp 里 SFSMod_HandleTouch 的实现（内部转发到 TouchManager::HandleTouch）
extern "C" jboolean SFSMod_HandleTouch(jint action, jfloat x, jfloat y);

extern "C" __attribute__((visibility("default"))) void SFSMod_SetFontData(const char* data, int size) {
    AddDebugLog("Font: SetFontData data=%p size=%d", data, size);
    if (data && size > 0) {
        if (g_fontData) return;
        g_fontData = (char*)malloc(size);
        if (g_fontData) { memcpy(g_fontData, data, size); g_fontSize = size; }
    }
}

const char* GetFontDataPtr(int* outSize) {
    if (outSize) *outSize = g_fontSize;
    return g_fontData;
}

static JNIEnv* AcquireEnv(bool* attached) {
    *attached = false;
    if (!g_vm) return nullptr;
    JNIEnv* env = nullptr;
    jint r = g_vm->GetEnv((void**)&env, JNI_VERSION_1_6);
    if (r == JNI_EDETACHED) {
        if (g_vm->AttachCurrentThread(&env, nullptr) != JNI_OK) return nullptr;
        *attached = true;
    }
    return env;
}

// ============================================================================
// 导出符号（loader.c 通过 dlsym 查找并转发）：
//   SFSMod_JNI_IsUIMode / SFSMod_JNI_OnTouch / SFSMod_JNI_ToggleModMenu
//
// 注意：libsfsmod.so 由 loader dlopen 加载，JNI_OnLoad 不会被执行，
// 所以 g_vm / g_bridge_class 在第一次被调用时通过 EnsureBridge 补上。
// ============================================================================

static void EnsureBridge(JNIEnv* env, jclass clazz) {
    if (!g_vm) env->GetJavaVM(&g_vm);
    if (!g_bridge_class && clazz) g_bridge_class = (jclass)env->NewGlobalRef(clazz);
}

extern "C" JNIEXPORT jboolean JNICALL
SFSMod_JNI_IsUIMode(JNIEnv* env, jclass clazz) {
    EnsureBridge(env, clazz);
    return JNI_FALSE;
}

extern "C" JNIEXPORT jboolean JNICALL
SFSMod_JNI_OnTouch(JNIEnv* env, jclass clazz, jint action, jfloat x, jfloat y) {
    EnsureBridge(env, clazz);
    return SFSMod_HandleTouch(action, x, y);
}

extern "C" JNIEXPORT void JNICALL
SFSMod_JNI_ToggleModMenu(JNIEnv* env, jclass clazz) {
    EnsureBridge(env, clazz);

    // 悬浮球模式下，音量键不再开关菜单
    if (g_use_float_button) return;

    g_menu_toggle_pending = true;
}

// ---- 反向调用 Java：走 g_bridge_class ----

void CallJavaKeyboard(const char* methodName) {
    if (!g_vm || !g_bridge_class) return;
    bool attached = false;
    JNIEnv* env = AcquireEnv(&attached);
    if (!env) return;

    jmethodID mid = env->GetStaticMethodID(g_bridge_class, methodName, "()V");
    if (mid) env->CallStaticVoidMethod(g_bridge_class, mid);
    if (env->ExceptionCheck()) env->ExceptionClear();
    if (attached) g_vm->DetachCurrentThread();
}

void SetJavaFloatMode(bool enabled) {
    if (!g_vm || !g_bridge_class) return;
    bool attached = false;
    JNIEnv* env = AcquireEnv(&attached);
    if (!env) return;

    jfieldID fid = env->GetStaticFieldID(g_bridge_class, "isFloatMode", "Z");
    if (fid) env->SetStaticBooleanField(g_bridge_class, fid, enabled ? JNI_TRUE : JNI_FALSE);
    if (env->ExceptionCheck()) env->ExceptionClear();
    if (attached) g_vm->DetachCurrentThread();
}

extern "C" void RequestShowKeyboard() { g_show_keyboard_pending = true; }
extern "C" void RequestHideKeyboard() { g_hide_keyboard_pending = true; }