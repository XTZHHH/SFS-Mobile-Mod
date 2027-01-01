#include "Common.h"
#include "GCGuard.h"

#include <deque>
#include <unordered_map>
#include <utility>

// ==============================================================================
// GCGuard.cpp —— 用 GCHandle 持有托管对象，防止游戏 GC 回收
// ------------------------------------------------------------------------------
// 原理：il2cpp_gchandle_new 等价于 C# 的 GCHandle.Alloc(obj, Normal)，
// 会在 GC 根表中登记这个对象，GC 扫描时视为存活；必须配对调用
// il2cpp_gchandle_free，否则句柄表会永久泄漏（对象也无法回收）。
//
// 为什么要有上限：模组长期运行（一局几小时）会不断从游戏对象读引用，
// 若不淘汰，GCHandle 数量单调增长，最终拖慢甚至卡死 GC。
// 这里用 FIFO 淘汰最早的句柄，可以理解为“有界缓存”：
// 被淘汰的对象若之后仍被使用，只要通过我们的包装 API 重新读取就会再次登记。
//
// 为什么缓存“字段/方法是否引用类型”：判断要调 3 个 il2cpp 函数，
// 而字段读可能每帧发生；缓存后只在第一次付这笔成本。
// ==============================================================================

namespace {

// 最多同时持有多少个强引用。超过后按 FIFO 释放最早的句柄，
// 避免长时间游玩导致句柄无限增长（对象仍会被下次读取时重新保护）。
constexpr size_t kMaxProtected = 32768;

std::mutex s_mutex;
std::unordered_map<void*, Il2CppGCHandle> s_handles;    // object -> gchandle
std::deque<std::pair<void*, Il2CppGCHandle>> s_order;   // 用于 FIFO 淘汰
std::unordered_map<FieldInfo*, bool> s_isRefCache;      // 字段是否引用类型
std::unordered_map<const void*, bool> s_methodRefCache; // 方法返回值是否引用类型

// 判断字段是否为引用类型（结果缓存）。只读一次字段元数据，
// 之后命中缓存直接返回，避免每帧反射开销。
bool IsReferenceField(FieldInfo* field) {
    {
        std::lock_guard<std::mutex> lk(s_mutex);
        auto it = s_isRefCache.find(field);
        if (it != s_isRefCache.end()) return it->second;
    }

    bool isRef = false;
    if (il2cpp_field_get_type && il2cpp_class_from_il2cpp_type && il2cpp_class_is_valuetype) {
        const Il2CppType* t = il2cpp_field_get_type(field);
        if (t) {
            Il2CppClass* c = il2cpp_class_from_il2cpp_type(t);
            if (c) isRef = !il2cpp_class_is_valuetype(c);
        }
    }

    std::lock_guard<std::mutex> lk(s_mutex);
    s_isRefCache[field] = isRef;
    return isRef;
}

} // namespace

// 登记一个托管对象。重复登记直接忽略（哈希表查找），
// 因此调用方不需要自己判重；但高频重复调用仍会有锁开销，
// 所以只在“确实拿到新引用”的入口调用。
void GcGuardProtect(void* obj) {
    if (!obj || !il2cpp_gchandle_new || !il2cpp_gchandle_free) return;

    // 过滤空/低位/未对齐的非法指针。GC 句柄对非法地址调用会直接崩溃，
    // 这层检查与 Il2CppUtils 的 IsSafePtr 思路一致，但不依赖其头文件。
    uintptr_t a = (uintptr_t)obj;
    if (a < 0x10000 || (a & 7) != 0) return;

    // 快速路径：已保护过就直接返回，不进入 attach/加锁流程。
    {
        std::lock_guard<std::mutex> lk(s_mutex);
        if (s_handles.find(obj) != s_handles.end()) return;
    }

    // 渲染线程等非 IL2CPP 线程也可能读字段，创建 GCHandle 前先确保已附着。
    // il2cpp_thread_attach 对已附着的线程是幂等的。
    if (!gameDomain || !il2cpp_thread_attach) return;
    il2cpp_thread_attach(gameDomain);

    std::lock_guard<std::mutex> lk(s_mutex);
    if (s_handles.find(obj) != s_handles.end()) return;   // 并发下二次确认

    // pinned=false：托管对象本来就在 GC 堆上，模组只通过句柄取目标，
    // 不需要固定地址，pinned 反而会阻碍堆压缩。
    Il2CppGCHandle h = il2cpp_gchandle_new((Il2CppObject*)obj, false);
    if (!h) return;

    s_handles[obj] = h;
    s_order.emplace_back(obj, h);

    // FIFO 淘汰。注意同一对象可能被登记多次的旧记录仍留在队列里，
    // 因此释放前要确认“队列里的句柄 == 当前表里的句柄”，
    // 否则会误删后来重新登记的新句柄（这正是 it->second == victim.second 的意义）。
    while (s_order.size() > kMaxProtected) {
        auto victim = s_order.front();
        s_order.pop_front();
        auto it = s_handles.find(victim.first);
        if (it != s_handles.end() && it->second == victim.second) {
            s_handles.erase(it);
        }
        il2cpp_gchandle_free(victim.second);
    }
}

// 字段读取后的统一入口：只有引用类型才继续处理。
// out 指向读取结果（对引用类型即对象指针），非法指针交给 GcGuardProtect 过滤。
void GcGuardAfterFieldRead(FieldInfo* field, void* out) {
    if (!field || !out) return;
    if (!IsReferenceField(field)) return;
    GcGuardProtect(*(void**)out);
}

// 方法返回值类型判断（缓存）。仅 runtime_invoke 使用：
// 若返回的是引用就保护；返回 int/double/struct 时结果是栈上值，无需处理。
bool GcGuardIsReturnReference(const void* method) {
    if (!method) return false;
    {
        std::lock_guard<std::mutex> lk(s_mutex);
        auto it = s_methodRefCache.find(method);
        if (it != s_methodRefCache.end()) return it->second;
    }

    bool isRef = false;
    if (il2cpp_method_get_return_type && il2cpp_class_from_il2cpp_type && il2cpp_class_is_valuetype) {
        const Il2CppType* t = il2cpp_method_get_return_type((const MethodInfo*)method);
        if (t) {
            Il2CppClass* c = il2cpp_class_from_il2cpp_type(t);
            if (c) isRef = !il2cpp_class_is_valuetype(c);
        }
    }

    std::lock_guard<std::mutex> lk(s_mutex);
    s_methodRefCache[method] = isRef;
    return isRef;
}

// ==============================================================================
// LocalGcRoot 实现
// ------------------------------------------------------------------------------
// 设计要点：
//   - 构造/析构与 pin/unpin 走同一个 m_h，重复 pin 幂等。
//   - 每次 pin 前调 il2cpp_thread_attach，容忍渲染线程等非 IL2CPP 线程创建根。
//   - 移动语义只在"临时对象赋值"场景使用，主要保证不会造成句柄泄漏。
// ==============================================================================

LocalGcRoot::LocalGcRoot() = default;

LocalGcRoot::LocalGcRoot(void* obj) {
    pin(obj);
}

LocalGcRoot::~LocalGcRoot() {
    unpin();
}

LocalGcRoot::LocalGcRoot(LocalGcRoot&& o) noexcept : m_h(o.m_h) {
    o.m_h = nullptr;
}

LocalGcRoot& LocalGcRoot::operator=(LocalGcRoot&& o) noexcept {
    if (this != &o) {
        unpin();
        m_h = o.m_h;
        o.m_h = nullptr;
    }
    return *this;
}

void LocalGcRoot::pin(void* obj) {
    if (!obj || m_h) return;
    if (!il2cpp_gchandle_new) return;
    // 非 IL2CPP 线程（渲染、触摸）创建句柄前先 attach
    if (gameDomain && il2cpp_thread_attach) {
        il2cpp_thread_attach(gameDomain);
    }
    // 过滤非法地址：低位/未对齐的指针进 il2cpp_gchandle_new 会直接崩
    uintptr_t a = (uintptr_t)obj;
    if (a < 0x10000 || (a & 7) != 0) return;

    // pinned=false：托管对象本来就在 GC 堆上，通过句柄取目标即可，
    // 不需要固定地址，pinned 反而会阻碍堆压缩。
    m_h = il2cpp_gchandle_new((Il2CppObject*)obj, false);
}

void LocalGcRoot::unpin() {
    if (m_h && il2cpp_gchandle_free) {
        il2cpp_gchandle_free((Il2CppGCHandle)m_h);
    }
    m_h = nullptr;
}

void* LocalGcRoot::get() const {
    if (!m_h || !il2cpp_gchandle_get_target) return nullptr;
    return il2cpp_gchandle_get_target((Il2CppGCHandle)m_h);
}