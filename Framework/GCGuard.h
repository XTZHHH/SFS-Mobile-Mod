#pragma once

// ==============================================================================
// 通用 GC 保护
//
// IL2CPP 里模组拿到的是托管对象的裸指针，如果该对象没有被任何 GC Root 引用，
// 游戏跑着跑着 GC 就可能把它回收，裸指针随即变成悬空指针 -> 崩溃。
//
// 这里把模组所有"从游戏对象里读出来的引用"自动注册成 GCHandle（强引用），
// 让 GC 不再回收它们。接入点是 IL2CPP.cpp 里对 il2cpp_field_get_value /
// il2cpp_object_new / il2cpp_value_box / il2cpp_array_new 的统一包装，
// 因此以后新增功能只要用这些标准 API，就会自动受到保护，不需要单独处理。
//
// 代价与边界：
//   - 句柄表有上限（32768），超出后按 FIFO 淘汰最早的句柄，避免长局游戏
//     无限增长。被淘汰的对象如果之后还要用，必须重新通过 API 读取（会再次保护）。
//   - 只保护“引用类型”。值类型装箱结果按引用处理；纯值字段不建句柄。
//   - 本机制不能替代生命周期正确的设计：不要长期缓存游戏实体指针，
//     能重新从场景/单例读的就重新读。
// ==============================================================================

struct FieldInfo;

// 读完一个字段后调用：若字段是引用类型，则把读出的对象加入保护表
void GcGuardAfterFieldRead(FieldInfo* field, void* out);

// 手动保护一个托管对象（一般不需要直接调用）
void GcGuardProtect(void* obj);

// 判断某个方法的返回值是否为引用类型（用于 runtime_invoke 结果自动保护，
// 避免对每帧返回的装箱值类型也建句柄，造成无谓开销）
bool GcGuardIsReturnReference(const void* method);

// ==============================================================================
// LocalGcRoot —— RAII 局部 GC 根
// ------------------------------------------------------------------------------
// 用于"创建托管对象 → 交给游戏持有"这段短窗口的保护：
//   作用域内 il2cpp_gchandle_new 钉住对象，析构时自动 free。
//
// 与 GcGuardProtect 的分工：
//   - GcGuardProtect 是全局有界缓存，会被 FIFO 淘汰；适合"读到的字段顺手保护"。
//   - LocalGcRoot 是确定性作用域保护，不受淘汰影响；适合"创建后必须成功交接"。
//
// 典型用法：
//   Il2CppObject* v = il2cpp_object_new(cls);
//   LocalGcRoot pin(v);                    // 立刻钉住
//   fill_fields(v);                        // 期间任何 GC 都安全
//   il2cpp_field_set_value(host, f, v);    // 游戏侧接管引用（成为新根）
//   // pin 析构自动释放，此时 v 已被 host.f 持有
//
// 注意：
//   - 必须在 set_value 之后让 LocalGcRoot 析构，或 set_value 完成后再 unpin。
//   - 不需要对从游戏字段读出的对象用 LocalGcRoot——游戏自己持有，模组只是借用。
// ==============================================================================
class LocalGcRoot {
public:
    LocalGcRoot();
    explicit LocalGcRoot(void* obj);
    ~LocalGcRoot();

    LocalGcRoot(const LocalGcRoot&) = delete;
    LocalGcRoot& operator=(const LocalGcRoot&) = delete;
    LocalGcRoot(LocalGcRoot&& o) noexcept;
    LocalGcRoot& operator=(LocalGcRoot&& o) noexcept;

    // 手动钉住 / 释放。重复调用 pin 是幂等的；unpin 后需要重新 pin 才能再保护。
    void pin(void* obj);
    void unpin();

    // 返回当前被保护的对象（Il2CppObject*），无效时返回 nullptr
    void* get() const;
    bool valid() const { return m_h != nullptr; }

private:
    // 用 void* 存 GCHandle，避免 .h 依赖 Common.h（Il2CppGCHandle 在 Common.h 里）
    void* m_h = nullptr;
};