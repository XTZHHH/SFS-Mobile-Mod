#include "PathUtils.h"

// ==============================================================================
// PathUtils.cpp —— 定位模组可写目录（Android scoped storage 兼容）
// ------------------------------------------------------------------------------
// 背景：Android 10 起引入分区存储，Android 11 更是禁止普通应用写
// /sdcard 根目录与别人的 Android/data。模组必须从一个“自己包名下的可写目录”
// 里读配置、写日志和覆盖图片，否则在真机上会静默失败。
//
// 目录选择策略（按优先级）：
//   API <= 29（Android 10 及以下）：/storage/emulated/<user>/Android/data/<pkg>/files
//   API >= 30（Android 11+）      ：/storage/emulated/<user>/Android/media/<pkg>
// 选 media 的原因：Android 11+ 上文件管理器普遍能访问 Android/media，
// 而 Android/data 在部分机型上连系统文件管理器都进不去，用户无法放素材。
//
// 包名不再写死：运行时依次从 /proc/self/cmdline、JNI(ActivityThread)、
// /proc/self/maps 中获取当前真实包名，改包名/共存版不需要改这里。
//
// 多用户/分身：uid = userId * 100000 + appId，所以 userId = uid / 100000；
// 应用分身的 userId 可能是 10/999 等，必须按真实 uid 拼路径，否则会写到主用户
// 目录而当前进程没有权限。
//
// 线程安全：目录探测用 std::call_once，只做一次；首次写日志时会间接触发，
// 因此函数本身绝不能调用 AddDebugLog（会与 Log.cpp 的文件锁互相等待）。
// ==============================================================================

#include <android/log.h>
#include <dirent.h>
#include <dlfcn.h>
#include <jni.h>
#include <sys/system_properties.h>
#include <sys/stat.h>
#include <sys/types.h>
#include <unistd.h>
#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <strings.h>
#include <vector>

// 注意：这里直接用 __android_log_print 输出，不经过 AddDebugLog，
// 避免与 Log.cpp 中持锁的 InitLogPath 产生重入死锁。
#define PLOGI(...) __android_log_print(ANDROID_LOG_INFO, "SFSMod", __VA_ARGS__)
#define PLOGE(...) __android_log_print(ANDROID_LOG_ERROR, "SFSMod", __VA_ARGS__)

namespace SFSMod {

// 最终兜底
static const char* kTmpDir = "/data/local/tmp";

static bool LooksLikePackageName(const std::string& s) {
    if (s.empty() || s.find('.') == std::string::npos) return false;
    if (s.find('/') != std::string::npos) return false;
    for (size_t i = 0; i < s.size(); ++i) {
        char c = s[i];
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z')
              || (c >= '0' && c <= '9') || c == '.' || c == '_')) {
            return false;
        }
    }
    return true;
}

// 进程名就是包名；Android 的多进程组件（如 :service）会带冒号后缀，
// 需要截断。用 /proc/self/cmdline 而不是 getprogname，是因为前者在
// 被重打包/改名的环境下也能拿到真实包名。
static std::string ReadProcessPackageName() {
    FILE* f = fopen("/proc/self/cmdline", "rb");
    if (!f) return std::string();
    char buf[512];
    size_t n = fread(buf, 1, sizeof(buf) - 1, f);
    fclose(f);
    if (n == 0) return std::string();
    buf[n] = '\0';
    std::string s(buf);
    size_t colon = s.find(':');
    if (colon != std::string::npos) s.resize(colon);
    return LooksLikePackageName(s) ? s : std::string();
}

// ---------- JNI 取包名（ActivityThread.currentPackageName / currentApplication） ----------
static std::string JStringToStd(JNIEnv* env, jstring js) {
    if (env == nullptr || js == nullptr) return std::string();
    const char* chars = env->GetStringUTFChars(js, nullptr);
    std::string out;
    if (chars != nullptr) {
        out.assign(chars);
        env->ReleaseStringUTFChars(js, chars);
    }
    env->DeleteLocalRef(js);
    return out;
}

// JNI_GetCreatedJavaVMs 属于 libnativehelper，NDK 默认不链接会报
// undefined symbol。这里用 dlsym 在运行时取，不依赖链接选项。
typedef jint (*JNI_GetCreatedJavaVMs_Fn)(JavaVM**, jsize, jsize*);

static jint GetCreatedJavaVMsCompat(JavaVM** vmBuf, jsize bufLen, jsize* nVMs) {
    static JNI_GetCreatedJavaVMs_Fn fn = nullptr;
    static std::once_flag once;
    std::call_once(once, [] {
        void* h = dlopen("libnativehelper.so", RTLD_NOW);
        if (h != nullptr) {
            fn = reinterpret_cast<JNI_GetCreatedJavaVMs_Fn>(
                    dlsym(h, "JNI_GetCreatedJavaVMs"));
        }
        if (fn == nullptr) {
            fn = reinterpret_cast<JNI_GetCreatedJavaVMs_Fn>(
                    dlsym(RTLD_DEFAULT, "JNI_GetCreatedJavaVMs"));
        }
    });
    if (fn == nullptr) return JNI_ERR;
    return fn(vmBuf, bufLen, nVMs);
}

static std::string QueryPackageNameFromJni() {
    JavaVM* vm = nullptr;
    JNIEnv* env = nullptr;
    jsize vmCount = 0;

    if (GetCreatedJavaVMsCompat(&vm, 1, &vmCount) != JNI_OK
            || vmCount == 0 || vm == nullptr) {
        return std::string();
    }

    bool attached = false;
    jint state = vm->GetEnv(reinterpret_cast<void**>(&env), JNI_VERSION_1_6);
    if (state == JNI_EDETACHED) {
        if (vm->AttachCurrentThread(&env, nullptr) != JNI_OK) return std::string();
        attached = true;
    } else if (state != JNI_OK) {
        return std::string();
    }

    std::string pkg;

    jclass at = env->FindClass("android/app/ActivityThread");
    if (at != nullptr) {
        // 1) ActivityThread.currentPackageName()
        jmethodID mCur = env->GetStaticMethodID(
                at, "currentPackageName", "()Ljava/lang/String;");
        if (mCur != nullptr) {
            jstring js = (jstring) env->CallStaticObjectMethod(at, mCur);
            pkg = JStringToStd(env, js);
        }
        if (env->ExceptionCheck()) env->ExceptionClear();

        // 2) ActivityThread.currentApplication().getPackageName()
        if (pkg.empty()) {
            jmethodID mApp = env->GetStaticMethodID(
                    at, "currentApplication", "()Landroid/app/Application;");
            if (mApp != nullptr) {
                jobject app = env->CallStaticObjectMethod(at, mApp);
                if (env->ExceptionCheck()) {
                    env->ExceptionClear();
                    app = nullptr;
                }
                if (app != nullptr) {
                    jclass appCls = env->GetObjectClass(app);
                    jmethodID mGetPkg = env->GetMethodID(
                            appCls, "getPackageName", "()Ljava/lang/String;");
                    if (mGetPkg != nullptr) {
                        jstring js = (jstring) env->CallObjectMethod(app, mGetPkg);
                        pkg = JStringToStd(env, js);
                    }
                    if (env->ExceptionCheck()) env->ExceptionClear();
                    env->DeleteLocalRef(appCls);
                    env->DeleteLocalRef(app);
                }
            }
            if (env->ExceptionCheck()) env->ExceptionClear();
        }
        env->DeleteLocalRef(at);
    } else {
        env->ExceptionClear();
    }

    if (attached) vm->DetachCurrentThread();
    return LooksLikePackageName(pkg) ? pkg : std::string();
}

// ---------- 从 /proc/self/maps 的路径反解包名 ----------
// 例：/data/app/~~xxxx==/com.W3D.SFS-yyyy==/lib/arm64/libloader.so
//     /data/user/0/com.W3D.SFS/lib/arm64/libloader.so
static std::string ReadPackageNameFromMaps() {
    FILE* f = fopen("/proc/self/maps", "r");
    if (!f) return std::string();

    char line[1024];
    std::string result;
    while (fgets(line, sizeof(line), f) != nullptr) {
        std::string s(line);
        std::string rest;

        size_t p = s.find("/data/app/");
        if (p != std::string::npos) {
            rest = s.substr(p + strlen("/data/app/"));
        } else {
            p = s.find("/data/user/");
            if (p != std::string::npos) {
                rest = s.substr(p + strlen("/data/user/"));
            } else {
                p = s.find("/data/user_de/");
                if (p == std::string::npos) continue;
                rest = s.substr(p + strlen("/data/user_de/"));
            }
        }

        size_t nl = rest.find('\n');
        if (nl != std::string::npos) rest.resize(nl);

        // 跳过 ~~hash== 或 <uid> 这一级目录
        size_t slash = rest.find('/');
        if (slash == std::string::npos) continue;
        rest = rest.substr(slash + 1);

        size_t slash2 = rest.find('/');
        if (slash2 == std::string::npos) continue;
        std::string seg = rest.substr(0, slash2);

        // /data/app 下目录名是 <pkg>-<hash>==，截掉 - 后面的部分
        size_t dash = seg.find('-');
        if (dash != std::string::npos) seg = seg.substr(0, dash);

        if (LooksLikePackageName(seg)) {
            result = seg;
            break;
        }
    }
    fclose(f);
    return result;
}

// 函数内静态变量（C++11 magic static）保证只初始化一次且线程安全。
static const std::string& GetPackageName() {
    static const std::string pkg = [] {
        std::string p = ReadProcessPackageName();
        if (!p.empty()) return p;

        p = QueryPackageNameFromJni();
        if (!p.empty()) return p;

        p = ReadPackageNameFromMaps();
        if (!p.empty()) return p;

        return std::string();   // 拿不到就空串，不再回退写死的包名
    }();
    return pkg;
}

// Android 多用户 / 应用分身 / 工作资料：主用户为 0，分身可能是 10、999 等。
// uid = userId * 100000 + appId，因此 userId = uid / 100000。
static int GetUserId() {
    int u = (int)(getuid() / 100000);
    return (u >= 0 && u <= 999) ? u : 0;
}

// ==================== 基础 ====================

int GetAndroidSdkInt() {
    char buf[PROP_VALUE_MAX] = {0};
    int len = __system_property_get("ro.build.version.sdk", buf);
    if (len > 0) {
        int v = atoi(buf);
        if (v > 0) return v;
    }
    // 读取失败保守视为低版本
    return 0;
}

bool IsDirectory(const std::string& path) {
    struct stat st;
    return !path.empty() && stat(path.c_str(), &st) == 0 && S_ISDIR(st.st_mode);
}

bool FileExists(const std::string& path) {
    struct stat st;
    return !path.empty() && stat(path.c_str(), &st) == 0;
}

bool EnsureDirRecursive(const std::string& path) {
    if (path.empty()) return false;
    std::string cur;
    cur.reserve(path.size() + 1);
    for (size_t i = 0; i < path.size(); ++i) {
        cur += path[i];
        if (path[i] == '/' || i + 1 == path.size()) {
            if (cur.size() <= 1) continue;          // 跳过根 "/"
            if (IsDirectory(cur)) continue;
            if (mkdir(cur.c_str(), 0755) != 0 && errno != EEXIST) return false;
        }
    }
    return IsDirectory(path);
}

bool EnsureParentDir(const std::string& filePath) {
    size_t pos = filePath.find_last_of('/');
    if (pos == std::string::npos || pos == 0) return true;
    return EnsureDirRecursive(filePath.substr(0, pos));
}

// ==================== 根目录 ====================

static std::string s_baseDir;
static bool s_usingDataFiles = false;
static std::once_flag s_initOnce;

// sdk 读不到（返回 0）时按低版本处理：此时优先试探 data/files，
// 万一失败还有后面的候选目录兜底，比“假定是高版本”更安全。
static void InitBaseDir() {
    int sdk = GetAndroidSdkInt();
    const std::string& pkg = GetPackageName();
    int userId = GetUserId();

    auto dataDirOf = [](const std::string& p, int u) {
        return "/storage/emulated/" + std::to_string(u) + "/Android/data/" + p + "/files";
    };
    auto mediaDirOf = [](const std::string& p, int u) {
        return "/storage/emulated/" + std::to_string(u) + "/Android/media/" + p;
    };

    // API <= 29 (Android 10 及以下) 走 data/files；>=30 走 media。
    // sdk==0（读取失败）也走低版本分支，更保守。
    bool preferDataFiles = (sdk <= 29);
    auto preferred = [&](const std::string& p, int u) {
        return preferDataFiles ? dataDirOf(p, u) : mediaDirOf(p, u);
    };
    auto other = [&](const std::string& p, int u) {
        return preferDataFiles ? mediaDirOf(p, u) : dataDirOf(p, u);
    };

    std::vector<std::string> candidates;
    if (!pkg.empty()) {
        candidates.push_back(preferred(pkg, userId));
        candidates.push_back(other(pkg, userId));
        if (userId != 0) {                       // 分身/工作资料：再兜底主用户目录
            candidates.push_back(preferred(pkg, 0));
            candidates.push_back(other(pkg, 0));
        }
    } else {
        PLOGE("PathUtils: cannot detect package name, only %s available", kTmpDir);
    }
    candidates.push_back(kTmpDir);

    // 逐个候选目录尝试创建。第一条成功的作为根目录；
    // 失败时记录 errno（EACCES 权限不足 / EROFS 只读 / ENOSPC 空间不足），
    // 这些日志是用户反馈“配置文件没生成”时最有用的线索。
    for (const auto& c : candidates) {
        if (EnsureDirRecursive(c)) { s_baseDir = c; break; }
        PLOGE("PathUtils: candidate failed: %s (errno=%d: %s)",
              c.c_str(), errno, strerror(errno));
    }
    if (s_baseDir.empty()) {
        s_baseDir = kTmpDir;
        PLOGE("PathUtils: all candidates unavailable, fallback to %s", kTmpDir);
    }

    s_usingDataFiles = (s_baseDir.find("/Android/data/") != std::string::npos);
    PLOGI("PathUtils: base dir = %s (sdk=%d, pkg=%s, user=%d)",
          s_baseDir.c_str(), sdk, pkg.c_str(), userId);
}

const std::string& GetModBaseDir() {
    std::call_once(s_initOnce, InitBaseDir);
    return s_baseDir;
}

bool EnsureModBaseDir() {
    return EnsureDirRecursive(GetModBaseDir());
}

// 路径拼接：rel 以 '/' 开头时视为“相对根目录的绝对子路径”，
// 直接把 base 拼上去（而不是丢掉 base），这样调用方写 "/config/x.ini"
// 与 "config/x.ini" 效果一致，减少使用上的心智负担。
std::string GetModPath(const std::string& rel) {
    const std::string& base = GetModBaseDir();
    if (rel.empty()) return base;
    if (rel[0] == '/') return base + rel;
    return base + "/" + rel;
}

bool IsUsingDataFilesDir() {
    GetModBaseDir();
    return s_usingDataFiles;
}

// ==================== 读写 ====================

// 读取整个文件到内存。maxBytes 是安全阀：目录/设备文件可能报告一个极大
// 的“长度”（如 /proc 下文件 size=0、块设备 size=容量），不限制会一次性
// 分配巨量内存把游戏撑爆。
bool ReadFileAll(const std::string& path, std::string& out, size_t maxBytes) {
    out.clear();
    if (path.empty()) return false;
    FILE* fp = fopen(path.c_str(), "rb");
    if (!fp) return false;

    if (fseek(fp, 0, SEEK_END) != 0) { fclose(fp); return false; }
    long sz = ftell(fp);
    if (sz <= 0 || (size_t)sz > maxBytes) { fclose(fp); return false; }
    if (fseek(fp, 0, SEEK_SET) != 0) { fclose(fp); return false; }

    out.resize((size_t)sz);
    size_t rd = fread(&out[0], 1, (size_t)sz, fp);
    fclose(fp);
    out.resize(rd);
    return rd == (size_t)sz;
}

std::string ReadFileText(const std::string& path, size_t maxBytes) {
    std::string out;
    ReadFileAll(path, out, maxBytes);
    return out;
}

// 全量写文件：先写临时内容再 flush/close 检查返回值。
// 这里没做“临时文件 + rename”的原子替换，是因为配置文件很小、
// 损坏后可重建；但调用方仍需检查 false（空间不足时不能假装成功）。
bool WriteFileAll(const std::string& path, const std::string& data, bool autoMkdir) {
    if (path.empty()) return false;
    if (autoMkdir && !EnsureParentDir(path)) return false;

    FILE* fp = fopen(path.c_str(), "wb");
    if (!fp) return false;
    size_t wr = data.empty() ? 0 : fwrite(data.data(), 1, data.size(), fp);
    bool ok = (wr == data.size());
    if (fflush(fp) != 0) ok = false;
    if (fclose(fp) != 0) ok = false;
    return ok;
}

// ==================== 目录遍历 ====================

static bool EndsWithNoCase(const std::string& s, const std::string& suffix) {
    if (suffix.size() > s.size()) return false;
    const char* a = s.c_str() + (s.size() - suffix.size());
    return strcasecmp(a, suffix.c_str()) == 0;
}

// 统一目录遍历。细节：
//   - 跳过所有以 '.' 开头的项（. / .. 以及隐藏文件），避免 UI 列出垃圾；
//   - exts 为空表示不过滤扩展名；比较用 strcasecmp，用户放 ".PNG" 也能识别；
//   - 返回名字而非全路径，调用方需要时自行拼接（ListFilesFull 就是干这个）；
//   - 结果排序，保证 UI 列表顺序稳定，不会因文件系统顺序而跳动。
std::vector<std::string> ListDir(const std::string& dir, bool dirsOnly,
                                 const std::vector<std::string>& exts) {
    std::vector<std::string> names;
    DIR* d = opendir(dir.c_str());
    if (!d) return names;

    struct dirent* e;
    while ((e = readdir(d))) {
        if (e->d_name[0] == '.') continue;          // 跳过 . / .. / 隐藏项

        std::string full = dir + "/" + e->d_name;
        bool isDir = IsDirectory(full);
        if (dirsOnly) {
            if (!isDir) continue;
        } else {
            if (isDir) continue;
            if (!exts.empty()) {
                bool match = false;
                for (const auto& ext : exts) {
                    if (EndsWithNoCase(e->d_name, ext)) { match = true; break; }
                }
                if (!match) continue;
            }
        }
        names.emplace_back(e->d_name);
    }
    closedir(d);

    std::sort(names.begin(), names.end());
    return names;
}

std::vector<std::string> ListDirs(const std::string& dir) {
    return ListDir(dir, true);
}

std::vector<std::string> ListFilesFull(const std::string& dir,
                                       const std::vector<std::string>& exts) {
    std::vector<std::string> names = ListDir(dir, false, exts);
    std::vector<std::string> full;
    full.reserve(names.size());
    for (const auto& n : names) full.emplace_back(dir + "/" + n);
    return full;
}

} // namespace SFSMod