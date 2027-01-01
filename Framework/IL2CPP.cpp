#include "IL2CPP.h"
#include "Common.h"
#include "GCGuard.h"
#include "Log.h"
#include <dlfcn.h>
#include <cstring>
#include <cstdio>

// ==============================================================================
// IL2CPP.cpp —— 运行时解析 il2cpp 导出 API，并给对象获取入口加 GC 保护
// ------------------------------------------------------------------------------
// 为什么不能直接链接：模组是独立编译的 .so，构建时既没有 il2cpp 的头文件也没有
// 它的库。唯一可行的办法是等游戏进程加载完 libil2cpp.so 后，用 dlopen+dlsym
// 把需要的函数地址取出来，存进 Common.h 声明的那组函数指针里。
//
// 调用链：Main.cpp 的 il2cpp_init_thread -> InitIL2CPPFunctions()
//         -> OpenIl2Cpp() 打开 so -> 逐个 RESOLVE -> InstallGcGuardWrappers()
//         -> 之后 Il2CppInit.cpp 才能用这些指针去缓存类。
//
// 这里还承担一个全局职责：把 il2cpp_field_get_value 等“对象入口”替换成带
// GC 保护的包装函数（函数指针本身可写，不需要改 so 的代码段）。
// 这样所有业务代码无需关心 GC，只要走标准 API 就自动受保护。
// ==============================================================================

// ==============================================================================
// 全局函数指针表：定义（Common.h 中是 extern 声明）。初始全为 nullptr，
// 未解析成功的项由 RESOLVE 宏负责报错/记录，业务侧用前需判空。
// ==============================================================================
Il2CppDomain* (*il2cpp_domain_get)() = nullptr;
const Il2CppAssembly** (*il2cpp_domain_get_assemblies)(const Il2CppDomain*, size_t*) = nullptr;
Il2CppImage* (*il2cpp_assembly_get_image)(const Il2CppAssembly*) = nullptr;
size_t (*il2cpp_image_get_class_count)(const Il2CppImage*) = nullptr;
Il2CppClass* (*il2cpp_image_get_class)(const Il2CppImage*, size_t) = nullptr;
const char* (*il2cpp_class_get_name)(Il2CppClass*) = nullptr;
Il2CppClass* (*il2cpp_class_from_name)(const Il2CppImage*, const char*, const char*) = nullptr;
FieldInfo* (*il2cpp_class_get_fields)(Il2CppClass*, void**) = nullptr;
const char* (*il2cpp_field_get_name)(FieldInfo*) = nullptr;
uint32_t (*il2cpp_field_get_flags)(FieldInfo*) = nullptr;
const Il2CppType* (*il2cpp_field_get_type)(FieldInfo*) = nullptr;
char* (*il2cpp_type_get_name)(const Il2CppType*) = nullptr;
FieldInfo* (*il2cpp_class_get_field_from_name)(Il2CppClass*, const char*) = nullptr;
void (*il2cpp_field_static_get_value)(FieldInfo*, void*) = nullptr;
void (*il2cpp_field_get_value)(void*, FieldInfo*, void*) = nullptr;
void (*il2cpp_field_set_value)(void*, FieldInfo*, const void*) = nullptr;
Il2CppClass* (*il2cpp_object_get_class)(void*) = nullptr;
MethodInfo* (*il2cpp_class_get_method_from_name)(Il2CppClass*, const char*, int) = nullptr;
void* (*il2cpp_runtime_invoke)(const MethodInfo*, void*, void**, Il2CppException**) = nullptr;
void (*il2cpp_thread_attach)(Il2CppDomain*) = nullptr;
uint16_t* (*il2cpp_string_chars)(Il2CppString*) = nullptr;                 // ★ 类型修正
void* (*il2cpp_object_unbox)(Il2CppObject*) = nullptr;
Il2CppObject* (*il2cpp_value_box)(Il2CppClass*, void*) = nullptr;
const MethodInfo* (*il2cpp_class_get_methods)(Il2CppClass*, void**) = nullptr;
const char* (*il2cpp_method_get_name)(const MethodInfo*) = nullptr;
uint32_t (*il2cpp_method_get_param_count)(const MethodInfo*) = nullptr;
const Il2CppType* (*il2cpp_method_get_return_type)(const MethodInfo*) = nullptr;
size_t (*il2cpp_field_get_offset)(FieldInfo*) = nullptr;
Il2CppClass* (*il2cpp_class_from_il2cpp_type)(const Il2CppType*) = nullptr;
bool (*il2cpp_class_is_valuetype)(const Il2CppClass*) = nullptr;
bool (*il2cpp_class_is_assignable_from)(Il2CppClass*, Il2CppClass*) = nullptr;
Il2CppClass* (*il2cpp_class_get_parent)(Il2CppClass*) = nullptr;
const Il2CppType* (*il2cpp_method_get_param)(const MethodInfo*, uint32_t) = nullptr;
const char* (*il2cpp_class_get_namespace)(Il2CppClass*) = nullptr;
const char* (*il2cpp_image_get_name)(const Il2CppImage*) = nullptr;
Il2CppObject* (*il2cpp_type_get_object)(const Il2CppType*) = nullptr;
const Il2CppType* (*il2cpp_class_get_type)(Il2CppClass*) = nullptr;
size_t (*il2cpp_class_instance_size)(Il2CppClass*) = nullptr;
Il2CppObject* (*il2cpp_object_new)(const Il2CppClass*) = nullptr;
Il2CppArray* (*il2cpp_array_new)(Il2CppClass*, uintptr_t) = nullptr;
Il2CppClass* (*il2cpp_class_get_element_class)(Il2CppClass*) = nullptr;
Il2CppGCHandle (*il2cpp_gchandle_new)(Il2CppObject*, bool) = nullptr;
void (*il2cpp_gchandle_free)(Il2CppGCHandle) = nullptr;
Il2CppObject* (*il2cpp_gchandle_get_target)(Il2CppGCHandle) = nullptr;
Il2CppString* (*il2cpp_string_new)(const char*) = nullptr;
const Il2CppClass** (*il2cpp_class_get_interfaces)(Il2CppClass*, void**) = nullptr;  // ★ 类型修正
MethodInfo* (*il2cpp_object_get_virtual_method)(Il2CppObject*, const MethodInfo*) = nullptr;

// ==============================================================================
// 打开 libil2cpp.so 的三级回退
// ------------------------------------------------------------------------------
// 1) RTLD_NOLOAD：游戏已经加载过该库，直接拿句柄，零副作用（最优）。
// 2) 普通 RTLD_LAZY：万一还没加载，主动加载（少数启动较早的场景）。
// 3) 扫描 /proc/self/maps：部分加固/改包环境里 dlopen 按名字会失败，
//    但库其实已映射进内存；从 maps 里取出真实绝对路径再 dlopen 即可。
// 注意第 3 步只取第一个匹配行，且会把行尾换行截断——maps 的路径列里
// 可能带空格，所以这里用“第一个 '/' 到行尾”作为路径，足够应付正常路径。
// ==============================================================================
static void* OpenIl2Cpp() {
    void* h = dlopen("libil2cpp.so", RTLD_NOLOAD | RTLD_LAZY);
    if (h) return h;
    h = dlopen("libil2cpp.so", RTLD_LAZY | RTLD_LOCAL);
    if (h) return h;
    FILE* f = fopen("/proc/self/maps", "r");
    if (f) {
        char line[512];
        while (fgets(line, sizeof(line), f)) {
            if (strstr(line, "libil2cpp.so")) {
                char* p = strchr(line, '/');
                if (p) {
                    char* nl = strchr(p, '\n');
                    if (nl) *nl = '\0';
                    h = dlopen(p, RTLD_LAZY | RTLD_LOCAL);
                    if (h) break;
                }
            }
        }
        fclose(f);
    }
    return h;
}

// ==============================================================================
// GC 保护包装：拦截统一的 IL2CPP 对象获取入口
// ------------------------------------------------------------------------------
// 为什么这样做：il2cpp 的函数指针在我们自己的 .so 里是普通可写数据，
// 把它指向我们的包装函数即可“无侵入”地拿到所有返回对象的调用结果。
// 以后新增功能只要正常使用这些 API，就会自动受到保护，无需单独处理。
//
// 为什么只包这几个入口：
//   field_get_value  读字段（最常见的“拿到引用”来源）
//   object_new/value_box/array_new/string_new  新建托管对象
//   runtime_invoke   反射调用（可能返回引用）
// 不包 field_set_value：它只写不读，不会产生新的悬空引用。
// ==============================================================================
static bool s_gcWrapped = false;
static void (*s_real_field_get_value)(void*, FieldInfo*, void*) = nullptr;
static Il2CppObject* (*s_real_object_new)(const Il2CppClass*) = nullptr;
static Il2CppObject* (*s_real_value_box)(Il2CppClass*, void*) = nullptr;
static Il2CppArray* (*s_real_array_new)(Il2CppClass*, uintptr_t) = nullptr;
static Il2CppString* (*s_real_string_new)(const char*) = nullptr;
static void* (*s_real_runtime_invoke)(const MethodInfo*, void*, void**, Il2CppException**) = nullptr;

// 读字段后检查：只有当字段类型是引用类型时才把读到的对象登记为 GC 根。
// 值类型（int/double/结构体）读出来的是栈上副本，不存在被回收的问题，
// 若也去建句柄会浪费大量 GCHandle，反而拖慢 GC。
static void HookFieldGetValue(void* obj, FieldInfo* field, void* out) {
    if (s_real_field_get_value) s_real_field_get_value(obj, field, out);
    GcGuardAfterFieldRead(field, out);
}

static Il2CppObject* HookObjectNew(const Il2CppClass* cls) {
    Il2CppObject* o = s_real_object_new ? s_real_object_new(cls) : nullptr;
    GcGuardProtect(o);
    return o;
}

static Il2CppObject* HookValueBox(Il2CppClass* cls, void* value) {
    Il2CppObject* o = s_real_value_box ? s_real_value_box(cls, value) : nullptr;
    GcGuardProtect(o);
    return o;
}

static Il2CppArray* HookArrayNew(Il2CppClass* cls, uintptr_t len) {
    Il2CppArray* a = s_real_array_new ? s_real_array_new(cls, len) : nullptr;
    GcGuardProtect(a);
    return a;
}

static Il2CppString* HookStringNew(const char* s) {
    Il2CppString* r = s_real_string_new ? s_real_string_new(s) : nullptr;
    GcGuardProtect(r);
    return r;
}

// 只保护"返回引用类型"的调用结果：既覆盖新功能获取对象的场景，
// 又不会对每帧返回的装箱值类型建句柄造成抖动。
// 注意先判断 exc：调用抛异常时返回值无意义，若还去读指针可能读到垃圾。
static void* HookRuntimeInvoke(const MethodInfo* m, void* obj, void** params, Il2CppException** exc) {
    void* r = s_real_runtime_invoke ? s_real_runtime_invoke(m, obj, params, exc) : nullptr;
    if (r && (!exc || !*exc) && GcGuardIsReturnReference(m)) GcGuardProtect(r);
    return r;
}

// 安装包装：把原函数地址存进 s_real_*，再把函数指针改成我们的 Hook。
// 必须确保前面的 RESOLVE 已完成，否则原地址为空会导致包装里调用空指针。
// s_gcWrapped 防止重复安装（重复安装会把包装函数当成原函数，形成自递归）。
static void InstallGcGuardWrappers() {
    if (s_gcWrapped) return;
    if (!il2cpp_field_get_value) return;

    s_real_field_get_value = il2cpp_field_get_value;
    il2cpp_field_get_value = HookFieldGetValue;

    if (il2cpp_object_new) {
        s_real_object_new = il2cpp_object_new;
        il2cpp_object_new = HookObjectNew;
    }
    if (il2cpp_value_box) {
        s_real_value_box = il2cpp_value_box;
        il2cpp_value_box = HookValueBox;
    }
    if (il2cpp_array_new) {
        s_real_array_new = il2cpp_array_new;
        il2cpp_array_new = HookArrayNew;
    }
    if (il2cpp_string_new) {
        s_real_string_new = il2cpp_string_new;
        il2cpp_string_new = HookStringNew;
    }
    if (il2cpp_runtime_invoke) {
        s_real_runtime_invoke = il2cpp_runtime_invoke;
        il2cpp_runtime_invoke = HookRuntimeInvoke;
    }

    s_gcWrapped = true;
}

// ==============================================================================
// 入口：解析 il2cpp 导出符号
// ------------------------------------------------------------------------------
// RESOLVE   —— 必需符号，取不到就整体失败并返回 false（缺少基础 API 时继续跑
//              只会得到一堆空指针崩溃，不如尽早退出）。
// RESOLVE_OPT —— 可选符号，取不到只留空，相关功能自行判空降级
//              （例如 il2cpp_object_new 缺失只影响“新建对象”类功能）。
// 注意宏定义使用了行尾反斜杠续行，注释不能插进宏体内部，只能在宏之外说明。
// ==============================================================================
bool InitIL2CPPFunctions() {
    void* handle = OpenIl2Cpp();
    if (!handle) { AddDebugLog("Err: dlopen libil2cpp.so (all fallbacks failed)"); return false; }

    #define RESOLVE(name) name = (decltype(name))dlsym(handle, #name); \
        if (!name) { AddDebugLog("Err: " #name " missing"); return false; }
    #define RESOLVE_OPT(name) name = (decltype(name))dlsym(handle, #name);

    RESOLVE(il2cpp_domain_get); RESOLVE(il2cpp_domain_get_assemblies); RESOLVE(il2cpp_assembly_get_image);
    RESOLVE(il2cpp_image_get_class_count); RESOLVE(il2cpp_image_get_class);
    RESOLVE(il2cpp_class_get_name); RESOLVE(il2cpp_class_from_name);
    RESOLVE(il2cpp_class_get_fields); RESOLVE(il2cpp_field_get_name); RESOLVE(il2cpp_field_get_flags);
    RESOLVE(il2cpp_field_get_type); RESOLVE(il2cpp_type_get_name);
    RESOLVE(il2cpp_class_get_field_from_name); RESOLVE(il2cpp_field_static_get_value);
    RESOLVE(il2cpp_field_get_value); RESOLVE(il2cpp_field_set_value);
    RESOLVE(il2cpp_object_get_class); RESOLVE(il2cpp_class_get_method_from_name);
    RESOLVE(il2cpp_runtime_invoke); RESOLVE(il2cpp_thread_attach);
    RESOLVE(il2cpp_string_chars); RESOLVE(il2cpp_object_unbox); RESOLVE(il2cpp_value_box);
    RESOLVE(il2cpp_class_get_methods); RESOLVE(il2cpp_method_get_name); RESOLVE(il2cpp_method_get_param_count);
    RESOLVE(il2cpp_method_get_param); RESOLVE(il2cpp_string_new);
    RESOLVE(il2cpp_gchandle_new); RESOLVE(il2cpp_gchandle_free); RESOLVE(il2cpp_gchandle_get_target); // ★ 提为必需

    RESOLVE_OPT(il2cpp_field_get_offset);
    RESOLVE_OPT(il2cpp_class_from_il2cpp_type);
    RESOLVE_OPT(il2cpp_class_is_valuetype);
    RESOLVE_OPT(il2cpp_class_is_assignable_from);
    RESOLVE_OPT(il2cpp_class_get_parent);
    RESOLVE_OPT(il2cpp_class_get_namespace);
    RESOLVE_OPT(il2cpp_image_get_name);
    RESOLVE_OPT(il2cpp_type_get_object);
    RESOLVE_OPT(il2cpp_class_get_type);
    RESOLVE_OPT(il2cpp_class_instance_size);
    RESOLVE_OPT(il2cpp_object_new);
    RESOLVE_OPT(il2cpp_array_new);
    RESOLVE_OPT(il2cpp_class_get_element_class);
    RESOLVE_OPT(il2cpp_class_get_interfaces);
    RESOLVE_OPT(il2cpp_object_get_virtual_method);
    RESOLVE_OPT(il2cpp_method_get_return_type);

    InstallGcGuardWrappers();

    return true;
}