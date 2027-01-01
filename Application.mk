APP_ABI := arm64-v8a
APP_STL := c++_static
APP_OPTIM := release
APP_THIN_ARCHIVE := true
APP_PIE := true
APP_PLATFORM := android-23
APP_STRIP_MODE := --strip-unneeded

APP_CPPFLAGS += -std=c++20 -fexceptions -frtti
APP_CPPFLAGS += -Oz