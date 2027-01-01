#include "Il2CppUtils.h"
#include "ObfuscatedNames.h"
#include <cstring>

// ==============================================================================
// Il2CppUtils.cpp —— 反射拿不到时的“裸内存访问”兜底工具
// ------------------------------------------------------------------------------
// 为什么需要直接按偏移读：部分游戏类被混淆到连字段名都没有（或字段名随机），
// il2cpp_class_get_field_from_name 找不到；但 .NET 容器的内存布局是固定的，
// 所以可以按已知布局直接读指针。代价是强依赖 64 位与 Unity 版本，游戏大版本
// 升级后需重新确认偏移。
//
// 本文件假定（仅 64 位）：
//   Il2CppObject 头     klass* @0x00, monitor @0x08，故第一个字段从
//                       0x10 开始（有父类时还要叠加父类字段）。
//   Il2CppArray         bounds @0x10, max_length(int) @0x18, 元素 @0x20
//   Dictionary          _entries(数组) @0x18（不同 Unity 版本可能不同）
//   Dictionary.Entry    24 字节：hashCode(int)@0, next(int)@4,
//                       key(ptr)@8, value(ptr)@0x10
// 所有入口都先过 IsSafePtr，宁可少读也不能 SIGSEGV——一旦在渲染线程崩，
// 整个游戏会直接闪退，用户无法给出任何有效信息。
// ==============================================================================

namespace {

// 大小写不敏感比较，用于字段名兜底匹配（混淆器有时只改大小写）。
bool IEqualsCI(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == 0 && *b == 0;
}

// 通过类名里是否含 "Dictionary" 判断容器类型。
// 不追求精确：调用方只想知道“该走键值对分支还是列表分支”，
// 名字里带 Dictionary 已经足够区分模组目前遇到的全部容器。
bool IsDictionaryObj(void* obj) {
    if (!IsSafePtr(obj)) return false;
    Il2CppClass* c = il2cpp_object_get_class(obj);
    if (!c) return false;
    const char* n = il2cpp_class_get_name(c);
    return n && strstr(n, "Dictionary") != nullptr;
}

// 判断集合里的元素是“引用类型”还是“值类型”。
// 引用元素可以直接把数组里的指针当对象用；值类型元素是内联的数据块，
// 直接按指针读会得到错误结果，因此这种情况调用方必须放弃遍历。
// 两条探测路径：
//   1) List<T>：看 _items 数组的字段类型（若本身是数组，类型即元素类型）；
//   2) 普通数组：用 il2cpp_class_get_element_class 取元素类型。
// 探测失败时保守地返回 true（当作引用），因为多数游戏容器装的都是对象。
bool IsElementReferenceType(void* coll) {
    if (!IsSafePtr(coll)) return false;
    Il2CppClass* c = il2cpp_object_get_class(coll);
    if (!c) return false;

    FieldInfo* it = il2cpp_class_get_field_from_name(c, "_items");
    if (it) {
        const Il2CppType* t = il2cpp_field_get_type(it);
        if (t && il2cpp_class_from_il2cpp_type && il2cpp_class_is_valuetype) {
            Il2CppClass* fc = il2cpp_class_from_il2cpp_type(t);
            if (fc) return !il2cpp_class_is_valuetype(fc);
        }
        return true;
    }

    if (il2cpp_class_get_element_class && il2cpp_class_is_valuetype) {
        Il2CppClass* ec = il2cpp_class_get_element_class(c);
        if (ec) return !il2cpp_class_is_valuetype(ec);
    }
    return true;
}

} // namespace

// ============================================================
// Dictionary
// ============================================================
// 直接按 64 位 .NET Dictionary 布局取键值对：
//   dict + 0x18 -> _entries 数组对象
//   entries + 0x18 -> 数组长度（int）
//   entries + 0x20 -> Entry 数据区，每项 24 字节
// Entry 内 hashCode<0 表示该槽位已被删除（.NET 用 -1 标记空闲/删除），跳过。
// 长度上限 2000 是防御性限制：读到损坏指针时会得到一个巨大长度，
// 不限制会循环到崩溃或卡死。
std::vector<DictPair> ReadDictionaryPairs(void* dict) {
    std::vector<DictPair> out;
    if (!IsSafePtr(dict)) return out;

    uintptr_t entriesAddr = *(uintptr_t*)((uintptr_t)dict + Layout::kDictEntries);
    if (!IsSafePtr((void*)entriesAddr)) return out;

    int len = *(int*)(entriesAddr + Layout::kArrayLength);
    if (len <= 0 || len > 2000) return out;

    uintptr_t base = entriesAddr + Layout::kArrayData;
    for (int i = 0; i < len; i++) {
        uintptr_t ep = base + (uintptr_t)i * Layout::kDictEntrySize;
        if (*(int*)ep < 0) continue;
        Il2CppString* key = *(Il2CppString**)(ep + Layout::kEntryKey);
        if (!IsSafePtr(key)) continue;
        void* value = *(void**)(ep + Layout::kEntryValue);
        if (IsSafePtr(value)) out.push_back({key, value});
    }
    return out;
}

// ============================================================
// List / Array
// ============================================================
// List<T> 用真实字段名（_size/_items）读取，避免硬编码偏移；
// 但 _items 是普通数组，元素区仍按 +0x20 计算（见文件头布局说明）。
// 上限 500 同样是防损坏指针的保护。
bool ReadList(void* list, int& outSize, void**& outData) {
    outSize = 0;
    outData = nullptr;
    if (!IsSafePtr(list)) return false;

    Il2CppClass* lc = il2cpp_object_get_class(list);
    if (!lc) return false;

    FieldInfo* szf = il2cpp_class_get_field_from_name(lc, "_size");
    FieldInfo* itf = il2cpp_class_get_field_from_name(lc, "_items");
    if (!szf || !itf) return false;

    int n = 0;
    il2cpp_field_get_value(list, szf, &n);
    if (n <= 0 || n > 500) return false;

    void* items = nullptr;
    il2cpp_field_get_value(list, itf, &items);
    if (!IsSafePtr(items)) return false;

    outSize = n;
    outData = (void**)((uintptr_t)items + Layout::kArrayData);
    return true;
}

// 普通数组：长度在 +0x18，元素从 +0x20 开始，元素即对象指针。
// 空槽位（nullptr）会被跳过，以免把 null 传给后续逻辑。
std::vector<void*> ReadArray(void* arr) {
    std::vector<void*> out;
    if (!IsSafePtr(arr)) return out;

    int n = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    if (n <= 0 || n > 500) return out;

    void** data = (void**)((uintptr_t)arr + Layout::kArrayData);
    for (int i = 0; i < n; i++) {
        if (data[i]) out.push_back(data[i]);
    }
    return out;
}

// ============================================================
// List / Array / Dictionary 通吃
// ============================================================
// 调度顺序：Dictionary -> 值类型元素（直接放弃）-> 有 _items（List）-> 否则按数组。
// 这样调用方不必关心游戏给的是哪种容器，UI 代码可以统一遍历。
std::vector<void*> ReadCollection(void* coll) {
    std::vector<void*> out;
    if (!IsSafePtr(coll)) return out;

    if (IsDictionaryObj(coll)) {
        for (auto& p : ReadDictionaryPairs(coll)) out.push_back(p.value);
        return out;
    }
    if (!IsElementReferenceType(coll)) return out;

    Il2CppClass* c = il2cpp_object_get_class(coll);
    if (!c) return out;

    FieldInfo* itf = il2cpp_class_get_field_from_name(c, "_items");
    if (itf) {
        int n = 0;
        void** data = nullptr;
        if (ReadList(coll, n, data)) {
            for (int i = 0; i < n; i++) if (data[i]) out.push_back(data[i]);
        }
    } else {
        int n = *(int*)((uintptr_t)coll + Layout::kArrayLength);
        if (n > 0 && n < 500) {
            void** data = (void**)((uintptr_t)coll + Layout::kArrayData);
            for (int i = 0; i < n; i++) if (data[i]) out.push_back(data[i]);
        }
    }
    return out;
}

// ============================================================
// 字段查找
// ============================================================
// 沿继承链向上找（最多 10 层）：属性/字段经常定义在基类，
// 只在当前类找会漏掉，表现为“某些零件读不到质量/位置”。
// 次数上限防止类元数据损坏时死循环。
FieldInfo* FindFieldInHierarchy(Il2CppClass* klass, const char* name) {
    if (!klass || !name) return nullptr;
    Il2CppClass* k = klass;
    for (int depth = 0; k && depth < 10; depth++) {
        FieldInfo* f = il2cpp_class_get_field_from_name(k, name);
        if (f) return f;
        if (!il2cpp_class_get_parent) break;
        k = il2cpp_class_get_parent(k);
    }
    return nullptr;
}

// 多候选名查找：游戏不同版本/不同混淆器的字段名可能不同，
// 调用方一次给多个候选（如 "mass"/"Mass"），任意命中即可。
// 先用精确名查（快），再遍历字段做大小写不敏感比较（兜底）。
FieldInfo* FindFieldAny(Il2CppClass* cls, std::initializer_list<const char*> names) {
    if (!cls) return nullptr;
    Il2CppClass* k = cls;
    for (int depth = 0; k && depth < 6; depth++) {
        for (const char* n : names) {
            FieldInfo* f = il2cpp_class_get_field_from_name(k, n);
            if (f) return f;
        }
        void* iter = nullptr;
        FieldInfo* f = nullptr;
        while ((f = il2cpp_class_get_fields(k, &iter))) {
            const char* fn = il2cpp_field_get_name(f);
            if (!fn) continue;
            for (const char* n : names) if (IEqualsCI(fn, n)) return f;
        }
        k = il2cpp_class_get_parent(k);
    }
    return nullptr;
}

// ============================================================
// 方法查找
// ============================================================
// C# 属性在 il2cpp 里被编译成 get_/set_ 方法。修改变量值时优先用 set_Value，
// 因为它会走属性内部的校验/事件逻辑；直接写字段只在找不到 setter 时兜底。
// 参数个数 1 是 set_Value 的固定签名（value）。
MethodInfo* FindSetterByName(Il2CppClass* cls) {
    if (!cls) return nullptr;
    Il2CppClass* cur = cls;
    while (cur) {
        MethodInfo* m = il2cpp_class_get_method_from_name(cur, OBF_METHOD_SET_VALUE_PLAIN, 1);
        if (m) return m;
        cur = il2cpp_class_get_parent(cur);
    }
    return nullptr;
}