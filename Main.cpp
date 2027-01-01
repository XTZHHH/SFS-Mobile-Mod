#include <jni.h>
#include <pthread.h>
#include <unistd.h>
#include <time.h>
#include <android/log.h>

#include "Common.h"
#include "Log.h"
#include "IL2CPP.h"
#include "Il2CppInit.h"
#include "UIRenderer.h"
#include "TouchManager.h"
#include "FlightTelemetry.h"
#include "BuildPoller.h"
#include "ResourceMonitor.h"

#define LOG_TAG "SFSMod"
#define LOGI(...) __android_log_print(ANDROID_LOG_INFO, LOG_TAG, __VA_ARGS__)

double GetCurrentTime() {
    struct timespec ts; clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec / 1e9;
}

static void *il2cpp_init_thread(void *) {
    sleep(5);
    if (!InitIL2CPPFunctions()) {
        AddDebugLog("SFSMod: InitIL2CPPFunctions FAILED");
        pthread_exit(nullptr); return nullptr;
    }
    AddDebugLog("SFSMod build: %s %s (skin-v23)", __DATE__, __TIME__);
    gameDomain = il2cpp_domain_get();
    AddDebugLog("SFSMod: gameDomain=%p", (void*)gameDomain);
    if (!gameDomain) { pthread_exit(nullptr); return nullptr; }
    il2cpp_thread_attach(gameDomain);
    AddDebugLog("SFSMod: thread_attach ok");
    InitGameClasses();
    AddDebugLog("SFSMod: InitGameClasses done");
    il2cpp_ready = true;
    AddDebugLog("SFSMod: il2cpp_ready=true");
    StartResourceMonitor();   AddDebugLog("SFSMod: StartResourceMonitor done");
    FlightTelemetry_Init();   AddDebugLog("SFSMod: FlightTelemetry_Init done");
    StartBuildPoller();       AddDebugLog("SFSMod: StartBuildPoller done");
    pthread_exit(nullptr);
    return nullptr;
}

static void *imgui_go(void *) {
    sleep(2);
    AddDebugLog("SFSMod: imgui_go start");
    InitUIRenderer();
    AddDebugLog("SFSMod: InitUIRenderer done");
    InitTouchManager();
    AddDebugLog("SFSMod: InitTouchManager done");

    pthread_t tid;
    pthread_create(&tid, NULL, il2cpp_init_thread, NULL);
    pthread_exit(nullptr);
    return nullptr;
}

__attribute__((constructor))
void lib_main() {
    LOGI("libsfsmod.so v137.0 (skin-v23 overlay)");
    pthread_t tid;
    pthread_create(&tid, NULL, imgui_go, NULL);
}

extern "C" jboolean SFSMod_HandleTouch(jint action, jfloat x, jfloat y) {
    return HandleTouch(action, x, y) ? JNI_TRUE : JNI_FALSE;
}
