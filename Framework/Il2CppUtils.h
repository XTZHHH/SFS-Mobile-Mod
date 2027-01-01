#pragma once
#include "Common.h"
#include <vector>
#include <string>
#include <initializer_list>

// ============================================================
// 统一 IL2CPP 反射工具
// ------------------------------------------------------------
// 设计目标：把“按名字找字段/读集合”这类重复逻辑收敛到一处，
// 业务代码只关心“拿到对象列表/某个字段”，不必重复写继承链遍历、
// 容器类型判断和指针合法性检查。
//
// 仅支持 64 位（armeabi-v7a 的偏移不同，本模组未适配）。所有函数
// 遇到非法指针一律返回空结果而不是抛异常/崩溃，调用方需自行判空。
// ============================================================

// ---------- 指针合法性检查 ----------
// 所有底层访问都用它来避免野指针 / SIGSEGV。
// 这是“启发式”检查，不是真正的地址空间验证：
//   - 小于 64KB 的地址视为空/无效（Android 用户态最低映射地址之上）；
//   - 大于 0x7FFFFFFFFFFF 的地址在 48 位用户态下不可能有效；
//   - 必须 8 字节对齐（托管对象指针一定按机器字对齐）。
// 它能挡掉绝大多数“字段偏移算错读出垃圾”的情况，但不能保证 100% 不崩，
// 因此集合遍历仍要配合长度上限。
inline bool IsSafePtr(const void* p) {
    uintptr_t a = (uintptr_t)p;
    if (a < 0x10000) return false;
    if (a > 0x7FFFFFFFFFFFULL) return false;
    if (a & 0x7) return false;
    return true;
}

// ---------- Dictionary<K,V> ----------
// 返回键值对快照（key 为 IL2CPP 字符串指针，value 为对象指针）。
// 只适用于 value 为引用类型的 Dictionary；值类型字典请勿调用。
struct DictPair {
    Il2CppString* key;
    void*         value;
};
std::vector<DictPair> ReadDictionaryPairs(void* dict);

// ---------- List<T> ----------
// 成功时 outData 指向元素数组首地址（元素为对象指针），并保证 outSize 有效。
// outData 直接指向托管数组内部，调用方不要长期持有——GC 移动对象后失效。
bool ReadList(void* list, int& outSize, void**& outData);

// ---------- Array<T> ----------
// 返回数组内的非空元素指针列表。
std::vector<void*> ReadArray(void* arr);

// ---------- List / Array / Dictionary 通吃 ----------
// 自动识别容器类型并返回元素列表；值类型元素容器返回空列表。
std::vector<void*> ReadCollection(void* coll);

// ---------- 字段查找 ----------
// 沿继承链查找字段；找不到返回 nullptr。
FieldInfo* FindFieldInHierarchy(Il2CppClass* klass, const char* name);
// 多候选名（兼容不同版本/混淆命名），精确匹配优先，兜底大小写不敏感。
FieldInfo* FindFieldAny(Il2CppClass* cls, std::initializer_list<const char*> names);

// ---------- 方法查找 ----------
// 沿继承链找 set_Value(1 参数)，用于走属性 setter 修改变量。
MethodInfo* FindSetterByName(Il2CppClass* cls);