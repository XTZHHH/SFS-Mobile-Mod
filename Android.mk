LOCAL_PATH  := $(call my-dir)
LOCAL_LDLIBS += -llog -ldl
SFSMOD_DIR  := $(LOCAL_PATH)

# ==============================================================================
# ★ 提取公共参数（避免各模块重复定义，方便统一维护）
# ==============================================================================
# ★ 移除 `-s`（它应在 LDFLAGS 中）和 `-Wno-error`（有 `-w` 就够了）
COMMON_CFLAGS := -w -fvisibility=hidden -fpermissive -fexceptions
COMMON_CPPFLAGS := -w -fvisibility=hidden -std=c++20 -fpermissive -Wall -fexceptions -frtti

# ★ 使用 : 分割路径，避免重复书写
COMMON_C_INCLUDES := $(SFSMOD_DIR) \
                     $(SFSMOD_DIR)/Framework \
                     $(SFSMOD_DIR)/UI \
                     $(SFSMOD_DIR)/Features/Flight \
                     $(SFSMOD_DIR)/Features/Build \
                     $(SFSMOD_DIR)/Features/Part \
                     $(SFSMOD_DIR)/Features/Overlay \
                     $(SFSMOD_DIR)/Features/Monitor \
                     $(SFSMOD_DIR)/Features/AutoControl \
                     $(SFSMOD_DIR)/ImGui \
                     $(SFSMOD_DIR)/ImGui/backends

# ==============================================================================
# 1. Dobby 预编译静态库
# ==============================================================================
include $(CLEAR_VARS)
LOCAL_PATH   := $(SFSMOD_DIR)
LOCAL_MODULE := libdobby
LOCAL_SRC_FILES := libraries/$(TARGET_ARCH_ABI)/libdobby.a
include $(PREBUILT_STATIC_LIBRARY)

# ==============================================================================
# 2. ImGui 静态库
# ==============================================================================
include $(CLEAR_VARS)
LOCAL_PATH   := $(SFSMOD_DIR)
LOCAL_MODULE := libimgui

LOCAL_CFLAGS   := $(COMMON_CFLAGS)
LOCAL_CPPFLAGS := $(COMMON_CPPFLAGS) -DIMGUI_IMPL_OPENGL_ES2
LOCAL_LDLIBS   := -llog -landroid -lEGL -lGLESv2

LOCAL_C_INCLUDES := $(SFSMOD_DIR)/ImGui $(SFSMOD_DIR)/ImGui/backends

LOCAL_SRC_FILES := \
    ImGui/imgui.cpp \
    ImGui/imgui_draw.cpp \
    ImGui/imgui_widgets.cpp \
    ImGui/imgui_tables.cpp \
    ImGui/backends/imgui_impl_opengl3.cpp \
    ImGui/backends/imgui_impl_android.cpp

include $(BUILD_STATIC_LIBRARY)

# ==============================================================================
# 3. Menu 菜单静态库
# ==============================================================================
include $(CLEAR_VARS)
LOCAL_PATH   := $(SFSMOD_DIR)
LOCAL_MODULE := libmenu

LOCAL_CFLAGS   := $(COMMON_CFLAGS)
LOCAL_CPPFLAGS := $(COMMON_CPPFLAGS)
LOCAL_C_INCLUDES := $(COMMON_C_INCLUDES)

# ★ 核心优化：开启 PCH 预编译头
# 因为 libmenu 里的文件大部分都 include 了 Common.h 和 imgui.h
LOCAL_PCH := $(SFSMOD_DIR)/Framework/Common.h
LOCAL_CPPFLAGS += -include $(LOCAL_PCH)

LOCAL_SRC_FILES := \
    UI/Menu.cpp \
    UI/MenuMain.cpp \
    UI/MenuCommon.cpp \
    UI/MenuSettings.cpp \
    UI/MenuLog.cpp \
    UI/FloatButton.cpp \
    Features/Flight/MenuFlightTelemetry.cpp \
    Features/Build/MenuBuildSettings.cpp \
    Features/Part/MenuPartEditor.cpp \
    Features/Overlay/MenuOverlay.cpp \
    Features/Monitor/MenuResourceMonitor.cpp \
    Features/AutoControl/MenuAutoControl.cpp

LOCAL_STATIC_LIBRARIES := libimgui
include $(BUILD_STATIC_LIBRARY)

# ==============================================================================
# 4. 主模块 sfsmod.so
# ==============================================================================
include $(CLEAR_VARS)
LOCAL_PATH   := $(SFSMOD_DIR)
LOCAL_MODULE := sfsmod

LOCAL_CFLAGS   := $(COMMON_CFLAGS)
LOCAL_CPPFLAGS := $(COMMON_CPPFLAGS) -DIMGUI_IMPL_OPENGL_ES2
LOCAL_C_INCLUDES := $(COMMON_C_INCLUDES)

# ★ 核心优化：主模块同样开启 PCH，复用 Common.h
LOCAL_PCH := $(SFSMOD_DIR)/Framework/Common.h
LOCAL_CPPFLAGS += -include $(LOCAL_PCH)

# 链接器选项，这里才需要加 `-s` 和去除无用段
LOCAL_LDFLAGS += -Wl,--gc-sections,--strip-all
# ★ 静态库(libdobby/libimgui/libmenu)带进来的符号一律 hidden，
#   解决 Dobby 的 closure_bridge_arm64.asm 里 adrp 重定位报
#   “R_AARCH64_ADR_PREL_PG_HI21 cannot be used against symbol ... recompile with -fPIC”
LOCAL_LDFLAGS += -Wl,--exclude-libs,ALL
LOCAL_LDLIBS  := -llog -landroid -lEGL -lGLESv2
LOCAL_ARM_MODE := arm

LOCAL_STATIC_LIBRARIES := libdobby libimgui libmenu

LOCAL_SRC_FILES := \
    Main.cpp \
    Framework/Global.cpp \
    Framework/Log.cpp \
    Framework/PathUtils.cpp \
    Framework/IL2CPP.cpp \
    Framework/GCGuard.cpp \
    Framework/JniUtils.cpp \
    Framework/Il2CppInit.cpp \
    Framework/TouchManager.cpp \
    Framework/StringUtil.cpp \
    Framework/Il2CppUtils.cpp \
    UI/UIRenderer.cpp \
    Features/AutoControl/AutoControl.cpp \
    Features/AutoControl/AutoPilot.cpp \
    Features/AutoControl/TimewarpControl.cpp \
    Features/AutoControl/AutoLaunch.cpp \
    Features/AutoControl/BurnPlanning.cpp \
    Features/AutoControl/AutoTransfer.cpp \
    Features/Flight/FlightTelemetry.cpp \
    Features/Flight/OrbitDataAccess.cpp \
    Features/Flight/FlightHooks.cpp \
    Features/Flight/DeltaVCalculator.cpp \
    Features/Build/BuildManagerTweaks.cpp \
    Features/Build/BuildHooks.cpp \
    Features/Build/BuildPoller.cpp \
    Features/Build/SnapToggle.cpp \
    Features/Part/BlueprintAutoImport.cpp \
    Features/Part/BlueprintExporter.cpp \
    Features/Part/PartOps.cpp \
    Features/Part/Variables.cpp \
    Features/Part/TextureScan.cpp \
    Features/Part/SkinGuard.cpp \
    Features/Overlay/OverlayRenderer.cpp \
    Features/Monitor/ResourceMonitor.cpp

include $(BUILD_SHARED_LIBRARY)