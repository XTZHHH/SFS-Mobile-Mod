#include "Il2CppInit.h"
#include "Common.h"
#include "Log.h"
#include "IL2CPP.h"
#include "ObfuscatedNames.h"
#include <cstring>

// ==============================================================================
// Il2CppInit.cpp —— 启动时缓存游戏侧的关键类与字段
// ------------------------------------------------------------------------------
// 调用位置：Main.cpp 的 il2cpp_init_thread，在 InitIL2CPPFunctions() 成功之后。
//
// 为什么需要它：il2cpp 按名字找类/字段要走哈希与字符串比较，每次调用都有开销，
// 而模组的功能钩子可能每帧触发。因此启动时只查一次，把 Il2CppClass* / FieldInfo*
// 缓存到全局（cachedBuildManagerClass 等），之后直接复用。
//
// 混淆问题：游戏（Unity il2cpp + 混淆器）把大量类名/字段名改成了随机串，
// 这些名字集中放在 ObfuscatedNames.h。游戏更新后混淆表可能失效，
// 所以这里的每个缓存项都做“命中校验”，缺失时明确打日志而不是静默降级——
// 方便用户/开发者一眼看出是哪一项对不上（见文件末尾的 WARN 输出）。
// ==============================================================================

void InitGameClasses() {
    if (!gameDomain) { AddDebugLog("Il2CppInit: gameDomain is null"); return; }
    // 防御式 attach：本函数可能被不同线程调用，重复 attach 是幂等的。
    if (il2cpp_thread_attach) il2cpp_thread_attach(gameDomain);

    const char* cn = OBF_BuildState;
    size_t count = 0;
    const Il2CppAssembly** asms = il2cpp_domain_get_assemblies(gameDomain, &count);
    if (!asms || count == 0) { AddDebugLog("Il2CppInit: no assemblies"); return; }

    // 清空旧值：重复初始化时必须从头缓存，避免保留上一局/上一版本的悬空指针。
    gameImage = nullptr;
    cachedBuildManagerClass = nullptr;
    cachedInstanceField = nullptr;
    cachedDoubleClass = nullptr;
    cachedBooleanClass = nullptr;

    for (size_t i = 0; i < count; i++) {
        Il2CppImage* img = il2cpp_assembly_get_image(asms[i]);
        if (!img) continue;

        // ★ 按 image 名精确锁定 Assembly-CSharp，而不是取第一个
        // 原因：进程里有 mscorlib、UnityEngine 等大量程序集，游戏逻辑只在
        // Assembly-CSharp；拿错 image 会找不到混淆类，或找到同名但不是游戏实现。
        const char* imgName = il2cpp_image_get_name ? il2cpp_image_get_name(img) : nullptr;
        bool isGameImage = (imgName && strstr(imgName, "Assembly-CSharp") != nullptr);
        if (isGameImage && !gameImage) gameImage = img;

        size_t cc = il2cpp_image_get_class_count(img);
        // 遍历 image 内所有类型。这里的复杂度是 O(类型数)，只在启动时做一次，
        // 因此不做提前退出优化也无所谓；用 cachedXxx 判空保证只记录第一次命中。
        for (size_t j = 0; j < cc; j++) {
            Il2CppClass* k = il2cpp_image_get_class(img, j);
            if (!k) continue;
            const char* n = il2cpp_class_get_name(k);
            if (n && strcmp(n, cn) == 0 && !cachedBuildManagerClass) {
                cachedBuildManagerClass = k;
                void* it = nullptr;
                FieldInfo* f = nullptr;
                // 0x10 = FIELD_ATTRIBUTE_STATIC（il2cpp 字段标志位）。
                // 只找静态字段，因为 BuildState.main 是“全局单例入口”；
                // 实例字段的偏移要配合对象指针使用，不适合这里。
                while ((f = il2cpp_class_get_fields(k, &it))) {
                    if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) {
                        const char* fn = il2cpp_field_get_name(f);
                        if (fn && strcmp(fn, OBF_FIELD_MAIN) == 0) { cachedInstanceField = f; break; }
                    }
                }
            }
            // System.Double / System.Boolean 的类对象用于 value_box（装箱）：
            // 反射设置字段时，值类型参数必须以装箱对象（Il2CppObject*）传入。
            // 这两个类未必在 Assembly-CSharp 里，但 il2cpp_class_from_name 会按
            // image 的引用关系解析到 mscorlib，这里只是借用当前 img 作为查找上下文。
            if (!cachedDoubleClass && strcmp(n ? n : "", "Double") == 0)
                cachedDoubleClass = il2cpp_class_from_name(img, "System", "Double");
            if (!cachedBooleanClass && strcmp(n ? n : "", "Boolean") == 0)
                cachedBooleanClass = il2cpp_class_from_name(img, "System", "Boolean");
        }
        if (gameImage && cachedBuildManagerClass && cachedDoubleClass && cachedBooleanClass) break;
    }

    // ★ 命中校验：缺任何一项就明确报错，不静默继续。
    // 用户看到这些 WARN 就能判断是“混淆表过期”还是“游戏版本不支持”，
    // 比在功能里莫名崩溃更容易排查。
    if (!gameImage)             AddDebugLog("WARN: Assembly-CSharp image not found");
    if (!cachedBuildManagerClass) AddDebugLog("WARN: BuildState class '%s' not found (obfuscation changed?)", cn);
    if (!cachedInstanceField)     AddDebugLog("WARN: static field '%s' not found in BuildState", OBF_FIELD_MAIN);
    if (!cachedDoubleClass)       AddDebugLog("WARN: System.Double not found");
    if (!cachedBooleanClass)      AddDebugLog("WARN: System.Boolean not found");

    if (!cachedBuildManagerClass || !cachedInstanceField)
        AddDebugLog("Il2CppInit: critical classes missing, related features disabled");
}