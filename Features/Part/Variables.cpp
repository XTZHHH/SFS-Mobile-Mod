// ============================================================================
// Variables.cpp —— 零件变量（RuntimeVariable<T>）的读写封装
// ============================================================================
// 1.7 修复记录：
//   1. SIGSEGV pc=0x0 的根因：ProcessPendingStringWrites 用过期全局指针
//      调 SafeWriteString；现在改成从 saves 按名字现查 runtimeVariable。
//   2. Has/SetValue 混淆名以 ObfuscatedNames.h 当前版本为准。
//   3. ★ 贴图变量走 SkinModule 官方入口：
//      - shape_tex / s            → SkinModule.shapeTextureName.Value
//      - color_tex / shade_tex / sh → SkinModule.colorTextureName.Value
//      String_Reference 的 setter 会触发 OnShapeTextureChange / OnColorTextureChange，
//      让 meshModules[i].textures.texture.xxx 同步更新。直接写 Variable.value
//      字段会绕过回调，导致 TextureSelector 与 Variable.value 不一致，渲染时崩。
//   4. ★ SkinModule 从 Part.modules 字典取（key="SkinModule"），不再用
//      GetComponentsInChildren（Unity 非泛型没这个重载，会抛异常）。
//   5. ★ 找不到 SkinModule 时贴图变量直接放弃，绝不 fallback 到字段直写
//      （字段直写已验证会导致延迟崩溃）。
//   6. 非贴图字符串变量（如 fragment）仍走字段直写。
// ============================================================================

#include "Variables.h"
#include "Common.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "SkinGuard.h"
#include "Il2CppUtils.h"
#include <cstring>
#include <mutex>
#include <map>
#include <string>

extern bool IsUnityObjAlive(Il2CppObject* obj);
extern double GetCurrentTime();
extern void* GetCurrentPartSafe();
extern void ShowToast(const char* text, double seconds);

// 贴图写入后置位，让本轮 tick 跳过 DoRefresh（RegenerateMesh 在 hook 里调用会崩）。
bool g_texture_write_skip_refresh = false;

namespace {

// ── 类型名精确匹配 ──
bool TypeNameIs(const char* tn, const char* leaf) {
    if (!tn || !leaf) return false;
    if (strstr(tn, "Action") || strstr(tn, "Delegate") || strstr(tn, "<")) return false;
    size_t n = strlen(tn), l = strlen(leaf);
    if (n < l) return false;
    if (strcmp(tn + n - l, leaf) != 0) return false;
    return (n == l) || (tn[n - l - 1] == '.');
}

// ── 参数类型校验 ──
bool ParamIs(const MethodInfo* m, int idx, const char* leaf) {
    if (!m || !leaf) return false;
    if (!il2cpp_method_get_param_count) return false;
    if (il2cpp_method_get_param_count(m) <= idx) return false;
    if (!il2cpp_method_get_param) return false;
    const Il2CppType* pt = il2cpp_method_get_param(m, idx);
    const char* tn = (pt && il2cpp_type_get_name) ? il2cpp_type_get_name(pt) : nullptr;
    if (!tn) return false;
    return TypeNameIs(tn, leaf);
}

// 按类型名兜底找字段。
FieldInfo* FindNumericField(Il2CppClass* klass, bool wantDouble) {
    if (!klass) return nullptr;
    void* iter = nullptr;
    FieldInfo* f = nullptr;
    int safety = 0;
    while ((f = il2cpp_class_get_fields(klass, &iter)) && safety++ < 32) {
        if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;
        const Il2CppType* t = il2cpp_field_get_type(f);
        const char* tn = (t && il2cpp_type_get_name) ? il2cpp_type_get_name(t) : nullptr;
        if (!tn) continue;
        if (wantDouble) {
            if (TypeNameIs(tn, "Double") || TypeNameIs(tn, "Single")) return f;
        } else {
            if (TypeNameIs(tn, "Boolean")) return f;
        }
    }
    return nullptr;
}

FieldInfo* FindStringField(Il2CppClass* klass) {
    if (!klass) return nullptr;
    // 沿继承链找第一个「实例、类型为 System.String」的字段。
    // 只按类型匹配，不依赖 Variable.value 的混淆名。
    for (Il2CppClass* c = klass; c;
         c = il2cpp_class_get_parent ? il2cpp_class_get_parent(c) : nullptr) {
        void* iter = nullptr;
        FieldInfo* f = nullptr;
        int safety = 0;
        while ((f = il2cpp_class_get_fields(c, &iter)) && safety++ < 64) {
            if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;   // static 跳过
            const Il2CppType* t = il2cpp_field_get_type(f);
            const char* tn = (t && il2cpp_type_get_name) ? il2cpp_type_get_name(t) : nullptr;
            if (tn && TypeNameIs(tn, "String")) return f;
        }
    }
    return nullptr;
}

MethodInfo* FindMethodUp(Il2CppClass* c, const char* name, int argc) {
    for (Il2CppClass* k = c; k; ) {
        MethodInfo* m = il2cpp_class_get_method_from_name(k, name, argc);
        if (m) return m;
        if (!il2cpp_class_get_parent) break;
        k = il2cpp_class_get_parent(k);
    }
    return nullptr;
}

void* GetVarListObject(void* part, const char* listField) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return nullptr;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return nullptr;
    FieldInfo* vmf = il2cpp_class_get_field_from_name(pc, OBF_FIELD_VARS_MODULE);
    if (!vmf) return nullptr;
    void* vmi = nullptr;
    il2cpp_field_get_value(part, vmf, &vmi);
    if (!vmi || !IsUnityObjAlive((Il2CppObject*)vmi)) return nullptr;
    Il2CppClass* vmc = il2cpp_object_get_class(vmi);
    FieldInfo* lf = vmc ? il2cpp_class_get_field_from_name(vmc, listField) : nullptr;
    if (!lf) return nullptr;
    void* lo = nullptr;
    il2cpp_field_get_value(vmi, lf, &lo);
    if (!lo || !IsUnityObjAlive((Il2CppObject*)lo)) return nullptr;
    return lo;
}

void* FindRuntimeInSaves(void* listObj, const char* targetName) {
    if (!listObj || !targetName) return nullptr;
    Il2CppClass* lc = il2cpp_object_get_class(listObj);
    if (!lc) return nullptr;
    FieldInfo* sf = il2cpp_class_get_field_from_name(lc, OBF_FIELD_SAVES);
    if (!sf) return nullptr;
    void* savesList = nullptr;
    il2cpp_field_get_value(listObj, sf, &savesList);
    if (!savesList) return nullptr;
    Il2CppClass* slc = il2cpp_object_get_class(savesList);
    FieldInfo* szF = slc ? il2cpp_class_get_field_from_name(slc, "_size") : nullptr;
    FieldInfo* itF = slc ? il2cpp_class_get_field_from_name(slc, "_items") : nullptr;
    if (!szF || !itF) return nullptr;
    int size = 0;
    il2cpp_field_get_value(savesList, szF, &size);
    if (size <= 0 || size > 100) return nullptr;
    void* items = nullptr;
    il2cpp_field_get_value(savesList, itF, &items);
    if (!items) return nullptr;
    void** data = (void**)((uintptr_t)items + Layout::kArrayData);
    for (int i = 0; i < size; i++) {
        void* saveObj = data[i];
        if (!saveObj) continue;
        Il2CppClass* sc = il2cpp_object_get_class(saveObj);
        if (!sc) continue;
        FieldInfo* nf = il2cpp_class_get_field_from_name(sc, OBF_FIELD_NAME);
        if (!nf) continue;
        Il2CppString* ns = nullptr;
        il2cpp_field_get_value(saveObj, nf, &ns);
        if (!ns) continue;
        if (Il2CppStringToUtf8(ns) != targetName) continue;
        FieldInfo* rf = il2cpp_class_get_field_from_name(sc, OBF_FIELD_RUNTIME_VAR);
        if (!rf) return nullptr;
        void* ro = nullptr;
        il2cpp_field_get_value(saveObj, rf, &ro);
        if (ro) return ro;
        // runtimeVariable 是惰性的：游戏只在第一次 GetVariable(name) 时才 new。
        // shape_tex / shade_tex 往往还没被 UI 访问过，这里必须主动调
        // VariableList<T>.GetVariable(name) 让它创建，否则永远拿不到对象。
        MethodInfo* gv = FindMethodUp(lc, OBF_VariableList_GetVariable, 1);
        if (gv) {
            void* args[1] = { &ns };
            Il2CppException* ex = nullptr;
            Il2CppObject* created = (Il2CppObject*)il2cpp_runtime_invoke(gv, listObj, args, &ex);
            if (!ex && created) return created;
            AddDebugLog("[Skin] GetVariable(%s) 调用失败", targetName);
        }
        return nullptr;
    }
    return nullptr;
}

bool ListHas(void* list, const char* name) {
    Il2CppClass* lc = il2cpp_object_get_class(list);
    if (!lc) return false;
    static std::map<Il2CppClass*, MethodInfo*> cache;
    static std::mutex mtx;
    MethodInfo* has = nullptr;
    {
        std::lock_guard<std::mutex> lk(mtx);
        auto it = cache.find(lc);
        has = (it != cache.end()) ? it->second : nullptr;
    }
    if (!has) {
        has = FindMethodUp(lc, OBF_VariableList_Has, 1);
        if (!has) {
            AddDebugLog("[Var] ListHas: Has (%s) NOT FOUND on %s",
                        OBF_VariableList_Has, il2cpp_class_get_name(lc));
        }
        std::lock_guard<std::mutex> lk(mtx);
        cache[lc] = has;
    }
    if (!has) return false;
    Il2CppString* nm = il2cpp_string_new(name);
    if (!nm) return false;
    void* args[1] = { &nm };
    Il2CppException* ex = nullptr;
    Il2CppObject* r = (Il2CppObject*)il2cpp_runtime_invoke(has, list, args, &ex);
    if (ex) return false;
    if (!r) return false;
    bool* pb = (bool*)il2cpp_object_unbox(r);
    return pb && *pb;
}

// 前置声明：定义在本文件后面（第 401 行附近）。
bool MethodHasCode(const MethodInfo* m);

// 1.7 的 SetValue 混淆名不稳定：按签名找 SetValue(string, T, ValueTuple<bool,bool>)。
MethodInfo* FindSetValueBySignature(Il2CppClass* lc) {
    for (Il2CppClass* c = lc; c;
         c = il2cpp_class_get_parent ? il2cpp_class_get_parent(c) : nullptr) {
        void* it = nullptr;
        while (const MethodInfo* m = il2cpp_class_get_methods(c, &it)) {
            if (il2cpp_method_get_param_count(m) != 3) continue;
            const Il2CppType* p0 = il2cpp_method_get_param(m, 0);
            const Il2CppType* p2 = il2cpp_method_get_param(m, 2);
            const char* n0 = (p0 && il2cpp_type_get_name) ? il2cpp_type_get_name(p0) : nullptr;
            const char* n2 = (p2 && il2cpp_type_get_name) ? il2cpp_type_get_name(p2) : nullptr;
            if (n0 && strcmp(n0, "System.String") == 0 &&
                n2 && strstr(n2, "ValueTuple") && MethodHasCode(m))
                return const_cast<MethodInfo*>(m);
        }
    }
    return nullptr;
}

bool ListSetValue(void* list, const char* name, void* valueCell, const char* tag) {
    Il2CppClass* lc = il2cpp_object_get_class(list);
    if (!lc) return false;
    static std::map<Il2CppClass*, MethodInfo*> cache;
    static std::mutex mtx;
    MethodInfo* set = nullptr;
    {
        std::lock_guard<std::mutex> lk(mtx);
        auto it = cache.find(lc);
        set = (it != cache.end()) ? it->second : nullptr;
    }
    if (!set) {
        set = FindMethodUp(lc, OBF_VariableList_SetValue, 3);
        if (!set) set = FindSetValueBySignature(lc);
        if (!set) {
            AddDebugLog("[Var] SetValue(3) NOT FOUND on %s", il2cpp_class_get_name(lc));
        }
        std::lock_guard<std::mutex> lk(mtx);
        cache[lc] = set;
    }
    if (!set) return false;
    Il2CppString* nm = il2cpp_string_new(name);
    if (!nm) return false;
    struct VTuple2Bool { bool item1; bool item2; };
    VTuple2Bool opt = { false, false };
    void* args[3] = { &nm, valueCell, &opt };
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(set, list, args, &ex);
    if (ex) { AddDebugLog("[Var] SetValue(%s) %s threw", tag, name); return false; }
    return true;
}

void InvokeActionField(void* obj, Il2CppClass* cls, const char* fieldName,
                       int argCount, void** args) {
    FieldInfo* f = cls ? il2cpp_class_get_field_from_name(cls, fieldName) : nullptr;
    if (!f) return;
    void* actionObj = nullptr;
    il2cpp_field_get_value(obj, f, &actionObj);
    if (!actionObj || !IsUnityObjAlive((Il2CppObject*)actionObj)) return;
    Il2CppClass* ac = il2cpp_object_get_class(actionObj);
    if (!ac) return;
    MethodInfo* inv = il2cpp_class_get_method_from_name(ac, "Invoke", argCount);
    if (!inv) return;
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(inv, actionObj, args, &ex);
    if (ex) AddDebugLog("[Var] callback %s threw", fieldName);
}

// ── ★ 从 Part.modules 字典取 SkinModule ──
// Part 的内部缓存字段：private Dictionary<string, object> modules = ...
// 对应混淆名 OBF_Part_modules（1.7 dump：EIKHANIKBLN）
// key 是 typeof(T).Name，即 "SkinModule"，value 是 T[] 数组。
// 游戏自己的 GetModules<SkinModule>() 已经把结果缓存进去了，直接取即可。
// 不再用 GetComponentsInChildren（Unity 非泛型没这个重载，会抛异常）。
void* FindSkinModuleOnPart(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return nullptr;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return nullptr;

    FieldInfo* mf = il2cpp_class_get_field_from_name(pc, OBF_Part_modules);
    if (!mf) {
        // 兼容性兜底：某些版本可能是明文 OBF_FIELD_PART_MODULES_PLAIN
        mf = il2cpp_class_get_field_from_name(pc, OBF_FIELD_PART_MODULES_PLAIN);
    }
    if (!mf) {
        AddDebugLog("[Skin] Part.modules field NOT FOUND");
        return nullptr;
    }

    void* dict = nullptr;
    il2cpp_field_get_value(part, mf, &dict);
    if (!dict || !IsUnityObjAlive((Il2CppObject*)dict)) {
        AddDebugLog("[Skin] Part.modules is null");
        return nullptr;
    }

    // ★ 不再反射 Dictionary.TryGetValue。
    // 1.7 的 Dictionary<string, object> 上该方法可能解析到泛型定义/空
    // methodPointer，il2cpp_runtime_invoke 会直接跳 0（pc=0，fault_addr=0）。
    // 这里按 .NET Dictionary 的内存布局枚举 entries（DeltaVCalculator 已用同一
    // 套 ReadDictionaryPairs 读 Part.modules），再在 value 里找 SkinModule。
    std::vector<DictPair> pairs = ReadDictionaryPairs(dict);
    for (auto& p : pairs) {
        void* value = p.value;
        if (!value) continue;
        Il2CppClass* vc = il2cpp_object_get_class(value);
        const char* vn = vc ? il2cpp_class_get_name(vc) : nullptr;
        if (!vn) continue;

        // value 直接就是 SkinModule（个别版本可能不是数组）
        if (strcmp(vn, OBF_SkinModule) == 0 && IsUnityObjAlive((Il2CppObject*)value)) {
            return value;
        }

        // value 是 SkinModule[] / List<SkinModule>
        if (strstr(vn, OBF_SkinModule) == nullptr) continue;
        for (void* mod : ReadCollection(value)) {
            if (!mod || !IsUnityObjAlive((Il2CppObject*)mod)) continue;
            Il2CppClass* mc = il2cpp_object_get_class(mod);
            const char* mn = mc ? il2cpp_class_get_name(mc) : nullptr;
            if (mn && strcmp(mn, OBF_SkinModule) == 0) {
                return mod;
            }
        }
    }
    return nullptr;
}

// ============================================================================
// 官方贴图 API 辅助
// ----------------------------------------------------------------------------
// 1.7 的 SkinModule 公开了 GetPatternOptions()/SetPattern()/SetTexture()，
// 它们内部才会正确写 colorTextureName/shapeTextureName 并触发 OnChange。
// 直接反射 set_Value 会绕过名字校验；名字不在字典里时 OnColorTextureChange
// 会回退 defaultColors[i]（Multiple 模式为 null）→ SetSkin(null) 崩溃。
// 所以这里一律先确认名字落在该零件自己的可选贴图列表内，再调用官方入口。
// ============================================================================
bool IsVoidReturn(const MethodInfo* m) {
    if (!il2cpp_method_get_return_type) return true;
    const Il2CppType* t = il2cpp_method_get_return_type(m);
    const char* n = (t && il2cpp_type_get_name) ? il2cpp_type_get_name(t) : nullptr;
    return !n || strcmp(n, "System.Void") == 0;
}

// MethodInfo 的第一个字段是 methodPointer；为 0 时 runtime_invoke 会跳 0。
// 抽象/接口方法常见这种情况，必须先排除，否则就是 pc=0 崩溃。
bool MethodHasCode(const MethodInfo* m) {
    if (!m) return false;
    return (uintptr_t)(*(void**)m) >= 0x1000;
}

// 读取 UnityEngine.Object.name（ColorTexture/ShapeTexture 都是 Unity 对象）
std::string GetUnityObjName(void* obj) {
    if (!obj || !IsUnityObjAlive((Il2CppObject*)obj)) return "";
    Il2CppClass* c = il2cpp_object_get_class(obj);
    MethodInfo* m = FindMethodUp(c, "get_name", 0);
    if (!m || !MethodHasCode(m)) return "";
    Il2CppException* ex = nullptr;
    Il2CppString* s = (Il2CppString*)il2cpp_runtime_invoke(m, obj, nullptr, &ex);
    if (ex || !s) return "";
    return Il2CppStringToUtf8(s);
}

void* InvokeNoArg(void* obj, Il2CppClass* cls, const char* name) {
    MethodInfo* m = FindMethodUp(cls, name, 0);
    if (!m || !MethodHasCode(m)) return nullptr;
    Il2CppException* ex = nullptr;
    void* r = il2cpp_runtime_invoke(m, obj, nullptr, &ex);
    if (ex) { AddDebugLog("[Skin] %s threw", name); return nullptr; }
    return r;
}

// List<T>：_items(+0x10) / _size(+0x18)；数组数据从 +0x20 开始。
bool GetListRaw(void* listObj, void*** itemsOut, int* sizeOut) {
    if (!listObj || !itemsOut || !sizeOut) return false;
    Il2CppClass* lc = il2cpp_object_get_class(listObj);
    if (!lc) return false;
    FieldInfo* itF = il2cpp_class_get_field_from_name(lc, "_items");
    FieldInfo* szF = il2cpp_class_get_field_from_name(lc, "_size");
    void* arr = nullptr;
    int size = 0;
    if (itF && szF) {
        il2cpp_field_get_value(listObj, itF, &arr);
        il2cpp_field_get_value(listObj, szF, &size);
    } else {
        arr  = (void*)(*(uintptr_t*)((uintptr_t)listObj + Layout::kListItems));
        size = *(int*)((uintptr_t)listObj + Layout::kListSize);
    }
    if (!arr || size <= 0 || size > 4096) return false;
    *itemsOut = (void**)((uintptr_t)arr + Layout::kArrayData);
    *sizeOut = size;
    return true;
}

// 在 List<UnityObject> 中按 Unity 对象名查找；找不到返回 nullptr。
void* FindInListByObjName(void* listObj, const char* wanted) {
    if (!wanted) return nullptr;
    void** items = nullptr;
    int size = 0;
    if (!GetListRaw(listObj, &items, &size)) return nullptr;
    for (int i = 0; i < size; i++) {
        void* e = items[i];
        if (!e) continue;
        if (GetUnityObjName(e) == wanted) return e;
    }
    return nullptr;
}

// 在类层级里找 set_Value(string)，且必须是可执行实例方法。
MethodInfo* FindStringRefSetter(Il2CppClass* refCls) {
    MethodInfo* m = FindMethodUp(refCls, "set_Value", 1);
    if (!m) return nullptr;
    if (!ParamIs(m, 0, "String")) return nullptr;
    if (!IsVoidReturn(m)) return nullptr;
    if (!MethodHasCode(m)) return nullptr;
    return m;
}

// ── 全局贴图字典（Base.partsLoader.colorTextures / shapeTextures）──
// 零件自己的 GetPatternOptions/GetShapeTextures 会按 skinTag 过滤；自定义包
// 如果 tags 与零件不匹配，官方列表里就没有它。但游戏回调 OnXxxTextureChange
// 实际查的是全局字典，所以只要名字在全局字典里，写入就是安全的。
// 这里只读全局字典做校验，不绕过回调、不直接改内存。
FieldInfo* s_partsLoaderField = nullptr;
bool s_partsLoaderSearched = false;

void* GetPartsLoader() {
    if (s_partsLoaderField) {
        void* loader = nullptr;
        il2cpp_field_static_get_value(s_partsLoaderField, &loader);
        if (loader && IsUnityObjAlive((Il2CppObject*)loader)) return loader;
    }
    if (s_partsLoaderSearched) return nullptr;
    s_partsLoaderSearched = true;

    // 1.7 把 Base 类名混淆了，按 "partsLoader" 字段名找不到（此前日志 field=0x0）。
    // 但 PartsLoader 类名仍是明文（小名单确认）。所以改为按“字段类型 == PartsLoader”
    // 全程序集扫描所有 static 字段：那个字段就是 Base.partsLoader。无需知道 Base 的
    // 混淆名，也无需知道字段名。
    Il2CppClass* plCls = FindClassByNameAcrossAssemblies(OBF_PartsLoader);
    if (!plCls) {
        AddDebugLog("[Skin] PartsLoader class NOT FOUND");
        return nullptr;
    }
    size_t asmCount = 0;
    const Il2CppAssembly** asms = il2cpp_domain_get_assemblies(gameDomain, &asmCount);
    int scanned = 0;
    for (size_t a = 0; asms && a < asmCount; a++) {
        Il2CppImage* img = il2cpp_assembly_get_image(asms[a]);
        if (!img) continue;
        size_t cc = il2cpp_image_get_class_count(img);
        for (size_t i = 0; i < cc; i++) {
            Il2CppClass* k = il2cpp_image_get_class(img, i);
            if (!k) continue;
            void* it = nullptr;
            FieldInfo* f = nullptr;
            while ((f = il2cpp_class_get_fields(k, &it))) {
                scanned++;
                if (!(il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic)) continue;   // 只看 static
                const Il2CppType* ft = il2cpp_field_get_type(f);
                Il2CppClass* fc = ft ? il2cpp_class_from_il2cpp_type(ft) : nullptr;
                if (fc != plCls) continue;
                void* loader = nullptr;
                il2cpp_field_static_get_value(f, &loader);
                if (!loader || !IsUnityObjAlive((Il2CppObject*)loader)) continue;
                s_partsLoaderField = f;
                return loader;
            }
        }
    }
    AddDebugLog("[Skin] partsLoader static field NOT FOUND (scanned %d fields)", scanned);
    return nullptr;
}

void* GetGlobalTextureDict(bool color) {
    void* loader = GetPartsLoader();
    if (!loader || !IsUnityObjAlive((Il2CppObject*)loader)) return nullptr;
    Il2CppClass* lc = il2cpp_object_get_class(loader);
    FieldInfo* f = lc ? il2cpp_class_get_field_from_name(
                            lc, color ? OBF_FIELD_PL_COLOR_DICT : OBF_FIELD_PL_SHAPE_DICT)
                      : nullptr;
    if (!f) {
        AddDebugLog("[Skin] PartsLoader.%s NOT FOUND",
                    color ? "colorTextures" : "shapeTextures");
        return nullptr;
    }
    void* dict = nullptr;
    il2cpp_field_get_value(loader, f, &dict);
    return dict;
}

void* FindGlobalTexture(bool color, const char* name) {
    void* dict = GetGlobalTextureDict(color);
    if (!dict) return nullptr;
    std::vector<DictPair> pairs = ReadDictionaryPairs(dict);
    for (auto& p : pairs) {
        if (!p.value) continue;
        if (GetUnityObjName(p.value) == name) return p.value;
    }
    return nullptr;
}

bool ReadBoolField(void* obj, Il2CppClass* cls, const char* fieldName, bool defVal) {
    if (!obj || !cls || !fieldName) return defVal;
    FieldInfo* f = il2cpp_class_get_field_from_name(cls, fieldName);
    if (!f) return defVal;
    uint8_t v = defVal ? 1 : 0;
    il2cpp_field_get_value(obj, f, &v);
    return v != 0;
}

// 手机版把 PipeMesh.SetSkin 改成了混淆名，按名字找会失败。
// 按签名找：3 个参数，第 0 个是 ColorTexture，第 1/2 个是同一个值类型（SkinColor）。
MethodInfo* FindSetSkinBySignature(Il2CppClass* cls, Il2CppClass* colorCls) {
    for (Il2CppClass* c = cls; c; c = il2cpp_class_get_parent ? il2cpp_class_get_parent(c) : nullptr) {
        void* iter = nullptr;
        while (const MethodInfo* cm = il2cpp_class_get_methods(c, &iter)) {
            if (il2cpp_method_get_param_count(cm) != 3) continue;
            const Il2CppType* t0 = il2cpp_method_get_param(cm, 0);
            const Il2CppType* t1 = il2cpp_method_get_param(cm, 1);
            const Il2CppType* t2 = il2cpp_method_get_param(cm, 2);
            Il2CppClass* c0 = t0 ? il2cpp_class_from_il2cpp_type(t0) : nullptr;
            Il2CppClass* c1 = t1 ? il2cpp_class_from_il2cpp_type(t1) : nullptr;
            Il2CppClass* c2 = t2 ? il2cpp_class_from_il2cpp_type(t2) : nullptr;
            if (!c0 || !c1 || !c2 || c0 != colorCls || c1 != c2) continue;
            if (!MethodHasCode(cm)) continue;
            return const_cast<MethodInfo*>(cm);
        }
    }
    return nullptr;
}

// 绕过 SkinModule.OnColorTextureChange 的回调门控（pack_Redstone_Atlas/hasRedstone），
// 直接对每个 PipeMesh 调 SetSkin。用于 Redstone Atlas 和 legacy 颜色：
// 游戏在蓝图加载时能显示它们，但运行时回调会回退默认贴图。
bool ApplySkinDirect(void* skin, Il2CppClass* skinCls, void* pattern,
                     const float* colorAOverride, const char* tag) {
    if (!skin || !pattern) return false;
    FieldInfo* mf = il2cpp_class_get_field_from_name(skinCls, OBF_FIELD_MESH_MODULES);
    if (!mf) { AddDebugLog("[Skin] direct: meshModules NOT FOUND"); return false; }
    void* arr = nullptr;
    il2cpp_field_get_value(skin, mf, &arr);
    if (!arr) { AddDebugLog("[Skin] direct: meshModules null"); return false; }
    int len = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    if (len <= 0) { AddDebugLog("[Skin] direct: meshModules len=%d", len); return false; }
    void** data = (void**)((uintptr_t)arr + Layout::kArrayData);

    (void)colorAOverride;
    Il2CppClass* patCls = il2cpp_object_get_class(pattern);
    void* mesh0 = data[0];
    if (!mesh0) return false;
    Il2CppClass* pipeCls = il2cpp_object_get_class(mesh0);
    MethodInfo* setSkin = FindSetSkinBySignature(pipeCls, patCls);
    if (!setSkin) setSkin = FindMethodUp(pipeCls, "SetSkin", 3);   // 兜底：明文名
    if (!setSkin || !MethodHasCode(setSkin)) {
        AddDebugLog("[Skin] direct: PipeMesh.SetSkin(ColorTexture,SkinColor,SkinColor) NOT FOUND");
        return false;
    }
    const Il2CppType* scType = il2cpp_method_get_param ? il2cpp_method_get_param(setSkin, 1) : nullptr;
    Il2CppClass* scCls = scType ? il2cpp_class_from_il2cpp_type(scType) : nullptr;

    // 直接复制游戏自带的静态值 SkinColor.White / DarkGray。
    // 无论 SkinColor 是 struct 还是 class，静态字段的原始值都能直接作为参数传入，
    // 避免反射调用 struct 的 .ctor。
    unsigned char whiteBuf[64] = {0};
    unsigned char darkBuf[64] = {0};
    FieldInfo* wf = scCls ? il2cpp_class_get_field_from_name(scCls, OBF_FIELD_SKIN_WHITE) : nullptr;
    FieldInfo* df = scCls ? il2cpp_class_get_field_from_name(scCls, OBF_FIELD_SKIN_DARK_GRAY) : nullptr;
    if (!wf || !df) {
        AddDebugLog("[Skin] direct: SkinColor.White/DarkGray NOT FOUND");
        return false;
    }
    il2cpp_field_static_get_value(wf, whiteBuf);
    il2cpp_field_static_get_value(df, darkBuf);
    void* aPtr = whiteBuf;
    void* bPtr = darkBuf;

    int okCount = 0;
    for (int i = 0; i < len; i++) {
        void* mesh = data[i];
        if (!mesh) continue;
        void* args[3] = { &pattern, aPtr, bPtr };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(setSkin, mesh, args, &ex);
        if (ex) AddDebugLog("[Skin] direct: SetSkin[%d] threw", i);
        else okCount++;
    }
    (void)tag;
    return okCount > 0;
}

// 应用前检查 SkinModule 的网格模块是否就绪。构建场景里如果拿到的 Part
// 还没 Initialize（meshModules 元素为空/已销毁），OnColorTextureChange 里
// 的 PipeMesh.SetSkin 就会跳到坏指针（pc=0x10000000 这类）。这里只读检查。
bool ValidateSkinModuleForApply(void* skin, Il2CppClass* skinCls, const char* tag) {
    FieldInfo* mf = il2cpp_class_get_field_from_name(skinCls, OBF_FIELD_MESH_MODULES);
    if (!mf) { AddDebugLog("[Skin] %s meshModules field NOT FOUND", tag); return false; }
    void* arr = nullptr;
    il2cpp_field_get_value(skin, mf, &arr);
    if (!arr) { AddDebugLog("[Skin] %s meshModules=null", tag); return false; }
    int len = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    int alive = 0;
    void** data = (void**)((uintptr_t)arr + Layout::kArrayData);
    for (int i = 0; i < len && i < 64; i++) {
        void* m = data[i];
        if (m && IsUnityObjAlive((Il2CppObject*)m)) alive++;
    }
    FieldInfo* df = il2cpp_class_get_field_from_name(skinCls, OBF_FIELD_DEFAULT_COLORS);
    if (!df) df = il2cpp_class_get_field_from_name(skinCls, OBF_SkinModule_defaultColors);
    void* dc = nullptr;
    if (df) il2cpp_field_get_value(skin, df, &dc);
    if (len <= 0 || alive != len) {
        return false;
    }
    return true;
}

// ── 强写内存：直接把贴图对象写进每个 PipeMesh 的 Textures.TextureSelector ──
// 只做字段写入，不调用任何会触发 OnColorTextureChange/OnShapeTextureChange 的方法。
// 路径（来自运行期 dump）：SkinModule.meshModules[i].textures.texture.<selectorField>
int ApplyTextureToMeshes(void* skin, Il2CppClass* skinCls, void* texObj,
                         const char* selectorField) {
    FieldInfo* mf = il2cpp_class_get_field_from_name(skinCls, OBF_FIELD_MESH_MODULES);
    void* arr = nullptr;
    if (mf) il2cpp_field_get_value(skin, mf, &arr);
    int len = arr ? *(int*)((uintptr_t)arr + Layout::kArrayLength) : 0;
    if (len <= 0 || len > 64) {
        AddDebugLog("[Skin] ApplyTextureToMeshes: meshModules len=%d 异常", len);
        return 0;
    }
    void** data = (void**)((uintptr_t)arr + Layout::kArrayData);
    int ok = 0;
    for (int i = 0; i < len; i++) {
        void* mesh = data[i];
        if (!mesh) continue;
        Il2CppClass* mc = il2cpp_object_get_class(mesh);
        FieldInfo* tf = mc ? il2cpp_class_get_field_from_name(mc, OBF_FIELD_TEXTURES_ARR) : nullptr;
        void* texs = nullptr;
        if (tf) il2cpp_field_get_value(mesh, tf, &texs);
        Il2CppClass* tc = texs ? il2cpp_object_get_class(texs) : nullptr;
        if (!tc) continue;

        int wrote = 0;
        // 单段：Textures.texture (TextureSelector)
        FieldInfo* sf = il2cpp_class_get_field_from_name(tc, OBF_FIELD_TEXTURE_SEL);
        void* sel = nullptr;
        if (sf) il2cpp_field_get_value(texs, sf, &sel);
        Il2CppClass* sc = sel ? il2cpp_object_get_class(sel) : nullptr;
        FieldInfo* cf = sc ? il2cpp_class_get_field_from_name(sc, selectorField) : nullptr;
        if (cf) { il2cpp_field_set_value(sel, cf, texObj); wrote++; }

        // 多段：Textures.textures (TextureKey[]) -> 每个 TextureKey.texture (TextureSelector)
        FieldInfo* kf = il2cpp_class_get_field_from_name(tc, OBF_FIELD_TEXTURES_ARR);
        void* keyArr = nullptr;
        if (kf) il2cpp_field_get_value(texs, kf, &keyArr);
        int klen = keyArr ? *(int*)((uintptr_t)keyArr + Layout::kArrayLength) : 0;
        if (klen < 0 || klen > 64) klen = 0;
        if (klen > 0) {
            void** kd = (void**)((uintptr_t)keyArr + Layout::kArrayData);
            for (int k = 0; k < klen; k++) {
                void* key = kd[k];
                if (!key) continue;
                Il2CppClass* kc = il2cpp_object_get_class(key);
                FieldInfo* ksf = kc ? il2cpp_class_get_field_from_name(kc, OBF_FIELD_TEXTURE_SEL) : nullptr;
                void* ksel = nullptr;
                if (ksf) il2cpp_field_get_value(key, ksf, &ksel);
                Il2CppClass* ksc = ksel ? il2cpp_object_get_class(ksel) : nullptr;
                FieldInfo* kcf = ksc ? il2cpp_class_get_field_from_name(ksc, selectorField) : nullptr;
                if (kcf) { il2cpp_field_set_value(ksel, kcf, texObj); wrote++; }
            }
        }
        if (wrote > 0) ok++;
    }
    return ok;
}

// 静默持久化：写 String_Reference.localValue + 其 Variable.value，不触发 OnChange。
bool WriteStringRefSilent(void* skin, Il2CppClass* skinCls, const char* refFieldName,
                          const char* value) {
    FieldInfo* rf = il2cpp_class_get_field_from_name(skinCls, refFieldName);
    if (!rf) return false;
    void* refObj = nullptr;
    il2cpp_field_get_value(skin, rf, &refObj);
    if (!refObj) return false;
    Il2CppClass* rc = il2cpp_object_get_class(refObj);
    if (!rc) return false;

    Il2CppString* s = il2cpp_string_new(value);
    if (!s) return false;

    // 1) 只写 localValue（dump 确认：String @0x20，类型安全）。
    FieldInfo* lv = il2cpp_class_get_field_from_name(rc, OBF_FIELD_LOCAL_VALUE);
    if (lv) {
        il2cpp_field_set_value(refObj, lv, s);
    }

    // 2) 存储值交给游戏官方 API：referenceToVariables.stringVariables.SetValue。
    //    绝不手写 Variable 内部字段（会写坏托管对象 → UI 变空 + memcpy 崩溃）。
    std::string nameStr;
    FieldInfo* nf = il2cpp_class_get_field_from_name(rc, OBF_FIELD_VAR_NAME);
    Il2CppString* nm = nullptr;
    if (nf) il2cpp_field_get_value(refObj, nf, &nm);
    if (nm) nameStr = Il2CppStringToUtf8(nm);
    if (nameStr.empty()) return true;

    FieldInfo* rvF = il2cpp_class_get_field_from_name(rc, OBF_FIELD_REF_VARS);
    void* rvm = nullptr;
    if (rvF) il2cpp_field_get_value(refObj, rvF, &rvm);
    Il2CppClass* vmc = rvm ? il2cpp_object_get_class(rvm) : nullptr;
    FieldInfo* svF = vmc ? il2cpp_class_get_field_from_name(vmc, OBF_FIELD_STRING_VARS) : nullptr;
    void* list = nullptr;
    if (svF) il2cpp_field_get_value(rvm, svF, &list);
    if (list) {
        ListSetValue(list, nameStr.c_str(), &s, "string");
    } else {
        AddDebugLog("[Skin] 未找到 stringVariables[%s]，仅写 localValue", nameStr.c_str());
    }
    return true;
}

// 只把新值写进字符串变量的 value 字段（不触发任何回调）。
// 1.7 实测：
//   - Variable.set_Value 内部会间接调用坏指针（signal=7 pc=0x3）；
//   - 手写 localValue 会导致读回空串；
//   - 泛型委托 Action<T>.Invoke methodPointer=0（signal=11 pc=0）；
//   - 写错字段（非 String / offset=0）会破坏对象头，稍后崩。
// 因此这里：按类型找 String 字段、校验类型与 offset、写后回读。
bool WriteStringVarField(void* part, const char* varName, const char* newValue) {
    void* list = GetVarListObject(part, OBF_FIELD_STRING_VARS);
    if (!list) { AddDebugLog("[Skin] stringVariables 未找到"); return false; }
    void* rv = FindRuntimeInSaves(list, varName);
    if (!rv || !IsUnityObjAlive((Il2CppObject*)rv)) {
        AddDebugLog("[Skin] stringVariables[%s] runtime 未找到", varName);
        return false;
    }
    Il2CppClass* rc = il2cpp_object_get_class(rv);
    if (!rc) return false;

    // ★ 只按类型找 String 字段，绝不再用混淆名（可能是别的字段）。
    FieldInfo* vf = FindStringField(rc);
    if (!vf) {
        AddDebugLog("[Skin] %s 的 String 字段未找到", varName);
        return false;
    }
    const Il2CppType* vt = il2cpp_field_get_type(vf);
    const char* vtn = (vt && il2cpp_type_get_name) ? il2cpp_type_get_name(vt) : nullptr;
    size_t off = il2cpp_field_get_offset ? il2cpp_field_get_offset(vf) : 0;
    if (!vtn || !TypeNameIs(vtn, "String") || off == 0) {
        AddDebugLog("[Skin] %s 字段不可用（类型/偏移异常），放弃写入", varName);
        return false;
    }

    Il2CppString* newStr = il2cpp_string_new(newValue);
    if (!newStr) return false;
    // 用 GCHandle 把新字符串登记为 GC 根，防止写入后立刻被回收（回读变空/悬空）。
    // 与 GcGuardProtect 保持一致：先 ensure 线程已附着，再建非 pinned 句柄。
    if (gameDomain && il2cpp_thread_attach) il2cpp_thread_attach(gameDomain);
    Il2CppGCHandle h = nullptr;
    if (il2cpp_gchandle_new) {
        h = il2cpp_gchandle_new((Il2CppObject*)newStr, false);
    }
    il2cpp_field_set_value(rv, vf, newStr);

    Il2CppString* rb = nullptr;
    il2cpp_field_get_value(rv, vf, &rb);
    std::string rbStr = rb ? Il2CppStringToUtf8(rb) : std::string();
    if (h && il2cpp_gchandle_free) il2cpp_gchandle_free(h);
    return rbStr == newValue;
}

// 直接对每个 PipeMesh 调游戏自己的 SetShapeTexture(ShapeTexture)。
// 与 ApplySkinDirect 同理：非泛型实例方法，不经过变量 setter / 委托。
bool ApplyShapeDirect(void* skin, Il2CppClass* skinCls, void* pattern, const char* tag) {
    if (!skin || !pattern) return false;
    FieldInfo* mf = il2cpp_class_get_field_from_name(skinCls, OBF_FIELD_MESH_MODULES);
    if (!mf) return false;
    void* arr = nullptr;
    il2cpp_field_get_value(skin, mf, &arr);
    if (!arr) return false;
    int len = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    if (len <= 0) return false;
    void** data = (void**)((uintptr_t)arr + Layout::kArrayData);
    Il2CppClass* patCls = il2cpp_object_get_class(pattern);
    int ok = 0;
    for (int i = 0; i < len; i++) {
        void* mesh = data[i];
        if (!mesh) continue;
        Il2CppClass* mc = il2cpp_object_get_class(mesh);
        MethodInfo* fn = il2cpp_class_get_method_from_name(mc, OBF_METHOD_SET_SHAPE_TEXTURE, 1);
        if (fn && !MethodHasCode(fn)) fn = nullptr;
        if (!fn) {
            // 明文名被混淆时，按签名找：1 个参数且类型 == ShapeTexture。
            for (Il2CppClass* c = mc; c;
                 c = il2cpp_class_get_parent ? il2cpp_class_get_parent(c) : nullptr) {
                void* it = nullptr;
                while (const MethodInfo* cm = il2cpp_class_get_methods(c, &it)) {
                    if (il2cpp_method_get_param_count(cm) != 1) continue;
                    Il2CppClass* p0 = il2cpp_class_from_il2cpp_type(il2cpp_method_get_param(cm, 0));
                    if (p0 == patCls && MethodHasCode(cm)) {
                        fn = const_cast<MethodInfo*>(cm);
                        break;
                    }
                }
                if (fn) break;
            }
        }
        if (!fn) {
            AddDebugLog("[Skin] direct: PipeMesh.SetShapeTexture NOT FOUND");
            return false;
        }
        void* args[1] = { &pattern };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(fn, mesh, args, &ex);
        if (ex) AddDebugLog("[Skin] direct: SetShapeTexture[%d] threw", i);
        else ok++;
    }
    (void)tag;
    return ok > 0;
}

// 找 System.Action（非泛型）字段。变量里的 onValueChange 就是它，
// 指向 SkinModule.OnColorTextureChange / OnShapeTextureChange。
FieldInfo* FindPlainActionField(Il2CppClass* klass) {
    if (!klass) return nullptr;
    void* iter = nullptr;
    FieldInfo* f = nullptr;
    int safety = 0;
    while ((f = il2cpp_class_get_fields(klass, &iter)) && safety++ < 64) {
        if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;
        const Il2CppType* t = il2cpp_field_get_type(f);
        const char* tn = (t && il2cpp_type_get_name) ? il2cpp_type_get_name(t) : nullptr;
        if (tn && strcmp(tn, "System.Action") == 0) return f;
    }
    return nullptr;
}

// 触发变量绑定的 onValueChange（= SkinModule 的贴图变更回调）。
// 这里调用的是游戏自己的 Action.Invoke → 原生 OnColorTextureChange，
// 内部会读 colorTextureName.Value（我们刚写好的新名字）并 SetSkin，全程游戏代码。
bool TriggerTextureChangeCallback(void* part, const char* varName) {
    void* list = GetVarListObject(part, OBF_FIELD_STRING_VARS);
    if (!list) return false;
    void* rv = FindRuntimeInSaves(list, varName);
    if (!rv) { AddDebugLog("[Skin] callback: %s runtime 未找到", varName); return false; }
    Il2CppClass* rc = il2cpp_object_get_class(rv);
    FieldInfo* af = FindPlainActionField(rc);
    if (!af) { AddDebugLog("[Skin] callback: %s 无 Action 字段", varName); return false; }
    void* del = nullptr;
    il2cpp_field_get_value(rv, af, &del);
    if (!del || !IsUnityObjAlive((Il2CppObject*)del)) return false;
    Il2CppClass* dc = il2cpp_object_get_class(del);
    if (!dc) return false;
    MethodInfo* inv = il2cpp_class_get_method_from_name(dc, "Invoke", 0);
    if (!inv) {
        AddDebugLog("[Skin] callback: delegate Invoke 未找到 (%s)",
                    il2cpp_class_get_name(dc) ? il2cpp_class_get_name(dc) : "?");
        return false;
    }
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(inv, del, nullptr, &ex);
    return ex == nullptr;
}

// ── ★ 贴图变量：先只把新名字写进变量 ──
// 用户当前目标：先把字符串正确写入（蓝图保存 / UI 显示），暂不触发网格重建。
// 贴图显示后续单独处理（SetSkin / SetShapeTexture 的 native 调用会 pc=0）。
bool TrySetTextureViaSkinModule(void* part, const char* varName, const char* newValue) {
    // 整流罩的 shape_tex 变量名就是 shade_tex（用户实测：两者语义相同）。
    bool isShape = (strcmp(varName, "shape_tex") == 0 ||
                    strcmp(varName, "shade_tex") == 0 ||
                    strcmp(varName, "s") == 0);
    bool isColor = (strcmp(varName, "color_tex") == 0 ||
                    strcmp(varName, "sh") == 0);
    if (!isShape && !isColor) return false;   // 非贴图变量，不走这条路

    if (!WriteStringVarField(part, varName, newValue)) {
        AddDebugLog("[Skin] %s 字符串写入失败", varName);
        return false;
    }

    // 贴图变量写入后不让本帧 DoRefresh 走 RegenerateMesh（历史上会 pc=0）。
    g_texture_write_skip_refresh = true;

    // ★ 交给游戏刷新：调用变量绑定的 onValueChange（SkinModule 的贴图回调）。
    // 它会读我们刚写入的新名字，走 SkinLegacy.Resolve → meshModules[i].SetSkin，
    // 与游戏内 UI 改贴图的路径完全一致。
    if (!TriggerTextureChangeCallback(part, varName)) {
        AddDebugLog("[Skin] %s='%s' 已写入，但回调未触发", varName, newValue);
    }
    return true;
}

// 判断变量名是否为贴图变量（shape_tex / color_tex / shade_tex / s / sh）
bool IsTextureVarName(const char* n) {
    return strcmp(n, "shape_tex") == 0 || strcmp(n, "s") == 0 ||
           strcmp(n, "color_tex") == 0 || strcmp(n, "shade_tex") == 0 ||
           strcmp(n, "sh") == 0;
}

} // namespace

// ============================================================================
// 写入入口
// ============================================================================

bool SetPartDoubleVar(void* part, const char* name, double val) {
    void* list = GetVarListObject(part, OBF_FIELD_DOUBLE_VARS);
    if (!list || !ListHas(list, name)) return false;
    double v = val;
    return ListSetValue(list, name, &v, "double");
}

bool SetPartBoolVar(void* part, const char* name, bool val) {
    void* list = GetVarListObject(part, OBF_FIELD_BOOL_VARS);
    if (!list || !ListHas(list, name)) return false;
    bool v = val;
    return ListSetValue(list, name, &v, "bool");
}

bool SetPartStringVar(void* part, const char* name, const char* newValue) {
    if (TrySetTextureViaSkinModule(part, name, newValue)) return true;

    // 非贴图变量走 ListHas/ListSetValue
    void* list = GetVarListObject(part, OBF_FIELD_STRING_VARS);
    if (!list) return false;
    if (!ListHas(list, name)) return false;
    Il2CppString* s = il2cpp_string_new(newValue);
    if (!s) return false;
    return ListSetValue(list, name, &s, "string");
}

// ── 读 double ──
bool SafeReadDouble(void* runtimeVar, double* out) {
    if (!runtimeVar || !out || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return false;
    if (FieldInfo* precise = il2cpp_class_get_field_from_name(rc, OBF_VariableList_Variable_value)) {
        const Il2CppType* ft = il2cpp_field_get_type(precise);
        const char* tn = (ft && il2cpp_type_get_name) ? il2cpp_type_get_name(ft) : nullptr;
        if (tn && TypeNameIs(tn, "Single")) {
            float fv = 0.0f;
            il2cpp_field_get_value(runtimeVar, precise, &fv);
            *out = fv;
        } else {
            il2cpp_field_get_value(runtimeVar, precise, out);
        }
        return true;
    }
    FieldInfo* f = FindNumericField(rc, true);
    if (!f) return false;
    const char* tn = il2cpp_type_get_name(il2cpp_field_get_type(f));
    if (tn && TypeNameIs(tn, "Single")) {
        float v = 0; il2cpp_field_get_value(runtimeVar, f, &v); *out = v;
    } else {
        il2cpp_field_get_value(runtimeVar, f, out);
    }
    return true;
}

// ── setter 缓存 ──
static std::map<Il2CppClass*, MethodInfo*> s_doubleSetterCache;
static std::mutex s_doubleSetterMutex;

static MethodInfo* FindDoubleSetterCached(Il2CppClass* rc) {
    if (!rc) return nullptr;
    {
        std::lock_guard<std::mutex> lk(s_doubleSetterMutex);
        auto it = s_doubleSetterCache.find(rc);
        if (it != s_doubleSetterCache.end()) return it->second;
    }
    MethodInfo* setter = il2cpp_class_get_method_from_name(rc, OBF_METHOD_SET_VALUE, 1);
    if (setter) {
        if (!ParamIs(setter, 0, "Double") && !ParamIs(setter, 0, "Single")) {
            setter = nullptr;
        }
    }
    std::lock_guard<std::mutex> lk(s_doubleSetterMutex);
    return s_doubleSetterCache[rc] = setter;
}

bool WriteFieldOnly(void* runtimeVar, double val) {
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return false;
    if (MethodInfo* setter = FindDoubleSetterCached(rc)) {
        void* args[1] = { &val };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(setter, runtimeVar, args, &ex);
        if (!ex) return true;
    }
    FieldInfo* valField = il2cpp_class_get_field_from_name(rc, OBF_VariableList_Variable_value);
    if (!valField) valField = FindNumericField(rc, true);
    if (!valField) return false;
    double oldValue = 0.0;
    {
        const Il2CppType* ot = il2cpp_field_get_type(valField);
        const char* otn = (ot && il2cpp_type_get_name) ? il2cpp_type_get_name(ot) : nullptr;
        if (otn && TypeNameIs(otn, "Single")) {
            float of = 0.0f;
            il2cpp_field_get_value(runtimeVar, valField, &of);
            oldValue = of;
        } else {
            il2cpp_field_get_value(runtimeVar, valField, &oldValue);
        }
    }
    const Il2CppType* ft = il2cpp_field_get_type(valField);
    const char* tn = (ft && il2cpp_type_get_name) ? il2cpp_type_get_name(ft) : nullptr;
    if (tn && TypeNameIs(tn, "Single")) {
        float fv = (float)val;
        il2cpp_field_set_value(runtimeVar, valField, &fv);
    } else {
        il2cpp_field_set_value(runtimeVar, valField, &val);
    }
    {
        Il2CppClass* rcx = il2cpp_object_get_class(runtimeVar);
        if (rcx) {
            InvokeActionField(runtimeVar, rcx, OBF_Variable_onValueChange, 0, nullptr);
            void* a1[1] = { &val };
            InvokeActionField(runtimeVar, rcx, OBF_Variable_onValueChangeNew, 1, a1);
            void* a2[2] = { &oldValue, &val };
            InvokeActionField(runtimeVar, rcx, OBF_Variable_onValueChangeOldNew, 2, a2);
        }
    }
    return true;
}

void TriggerCallbacksOldNew(void* runtimeVar, double oldValue, double newValue) {
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return;
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChange, 0, nullptr);
    void* a1[1] = { &newValue };
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChangeNew, 1, a1);
    void* a2[2] = { &oldValue, &newValue };
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChangeOldNew, 2, a2);
}

void TriggerCallbacks(void* runtimeVar, double val) {
    TriggerCallbacksOldNew(runtimeVar, val, val);
}

void TriggerBoolCallbacksOldNew(void* runtimeVar, bool oldValue, bool newValue) {
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return;
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChange, 0, nullptr);
    void* a1[1] = { &newValue };
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChangeNew, 1, a1);
    void* a2[2] = { &oldValue, &newValue };
    InvokeActionField(runtimeVar, rc, OBF_Variable_onValueChangeOldNew, 2, a2);
}

void TriggerBoolCallbacks(void* runtimeVar, bool val) {
    TriggerBoolCallbacksOldNew(runtimeVar, val, val);
}

bool SafeWriteDouble(void* runtimeVar, double val) { return WriteFieldOnly(runtimeVar, val); }

bool SafeReadBool(void* runtimeVar, bool* out) {
    if (!runtimeVar || !out || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    FieldInfo* f = rc ? FindNumericField(rc, false) : nullptr;
    if (!f) return false;
    il2cpp_field_get_value(runtimeVar, f, out);
    return true;
}

bool SafeReadString(void* runtimeVar, std::string& out) {
    out.clear();
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return false;
    FieldInfo* f = FindStringField(rc);
    if (!f) return false;
    Il2CppString* s = nullptr;
    il2cpp_field_get_value(runtimeVar, f, &s);
    out = Il2CppStringToUtf8(s);
    return true;
}

bool SafeWriteString(void* runtimeVar, void* saveObjPtr, const char* newValue) {
    (void)saveObjPtr;
    if (!runtimeVar || !newValue || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return false;
    // 只按类型找 String 字段，避免把字符串写进非 String 字段破坏对象。
    FieldInfo* valField = FindStringField(rc);
    if (!valField) return false;
    {
        const Il2CppType* ft = il2cpp_field_get_type(valField);
        const char* tn = (ft && il2cpp_type_get_name) ? il2cpp_type_get_name(ft) : nullptr;
        if (!tn || !TypeNameIs(tn, "String")) return false;
    }
    Il2CppString* newStr = il2cpp_string_new(newValue);
    if (!newStr) return false;
    il2cpp_field_set_value(runtimeVar, valField, newStr);
    return true;
}

void QueueStringWrite(const std::string& varName, const std::string& value) {
    if (SkinGuard::RejectIllegalWrite(varName, value)) return;
    std::lock_guard<std::mutex> lk(g_string_write_mutex);
    g_pending_string_writes.push_back({varName, value});
    g_has_pending_string_writes = true;
}

// ── ★ 主线程消费（关键：贴图变量失败时不 fallback 到字段直写） ──
void ProcessPendingStringWrites() {
    std::vector<std::pair<std::string, std::string>> jobs;
    {
        std::lock_guard<std::mutex> lk(g_string_write_mutex);
        if (g_pending_string_writes.empty()) return;
        jobs.swap(g_pending_string_writes);
        g_has_pending_string_writes = false;
    }
    for (auto& job : jobs) {
        void* cur = GetCurrentPartSafe();
        if (!cur) continue;

        // 路径 1：贴图变量 → SkinModule 官方入口
        if (TrySetTextureViaSkinModule(cur, job.first.c_str(), job.second.c_str())) {
            continue;
        }

        // 贴图变量但 SkinModule 失败：★ 直接放弃，绝不 fallback 到字段直写
        // （字段直写绕过 OnXxxTextureChange，会导致 TextureSelector 与
        //  Variable.value 不一致，渲染时崩溃）
        if (IsTextureVarName(job.first.c_str())) {
            continue;
        }

        // 路径 2：非贴图变量（fragment 等）→ 字段直写
        void* stringList = GetVarListObject(cur, OBF_FIELD_STRING_VARS);
        void* runtimeVar = FindRuntimeInSaves(stringList, job.first.c_str());
        if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) {
            AddDebugLog("[Var] %s 变量未找到", job.first.c_str());
            continue;
        }
        if (!SafeWriteString(runtimeVar, nullptr, job.second.c_str())) {
            AddDebugLog("[Var] %s 写入失败", job.first.c_str());
        }
    }
}

bool WriteBoolFieldOnly(void* runtimeVar, bool val) {
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    FieldInfo* f = rc ? FindNumericField(rc, false) : nullptr;
    if (!f) return false;
    il2cpp_field_set_value(runtimeVar, f, &val);
    return true;
}

static std::map<Il2CppClass*, MethodInfo*> s_boolSetterCache;
static std::mutex s_boolSetterMutex;

static MethodInfo* FindBoolSetterCached(Il2CppClass* rc) {
    if (!rc) return nullptr;
    {
        std::lock_guard<std::mutex> lk(s_boolSetterMutex);
        auto it = s_boolSetterCache.find(rc);
        if (it != s_boolSetterCache.end()) return it->second;
    }
    MethodInfo* setter = il2cpp_class_get_method_from_name(rc, OBF_METHOD_SET_VALUE, 1);
    if (setter) {
        if (!ParamIs(setter, 0, "Boolean")) setter = nullptr;
    }
    std::lock_guard<std::mutex> lk(s_boolSetterMutex);
    return s_boolSetterCache[rc] = setter;
}

bool SafeWriteBool(void* runtimeVar, bool val) {
    if (!runtimeVar || !IsUnityObjAlive((Il2CppObject*)runtimeVar)) return false;
    Il2CppClass* rc = il2cpp_object_get_class(runtimeVar);
    if (!rc) return false;
    if (MethodInfo* setter = FindBoolSetterCached(rc)) {
        bool b = val;
        void* args[1] = { &b };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(setter, runtimeVar, args, &ex);
        if (!ex) return true;
    }
    FieldInfo* f = FindNumericField(rc, false);
    if (!f) return false;
    bool oldVal = false;
    il2cpp_field_get_value(runtimeVar, f, &oldVal);
    il2cpp_field_set_value(runtimeVar, f, &val);
    TriggerBoolCallbacksOldNew(runtimeVar, oldVal, val);
    return true;
}

void* FindVarPtr(const std::string& name) {
    std::lock_guard<std::mutex> lk(g_varMutex);
    for (auto& v : g_partVariables)
        if (v.name == name && v.runtimeVarPtr) return v.runtimeVarPtr;
    return nullptr;
}

double FindVarValue(const std::string& name) {
    std::lock_guard<std::mutex> lk(g_varMutex);
    for (auto& v : g_partVariables)
        if (v.name == name) return v.value;
    return 0.0;
}

// ── 变量表重建 ──
namespace {
void* GetSavesList(void* vmi, Il2CppClass* vmc, const char* fieldName) {
    FieldInfo* f = (vmi && vmc) ? il2cpp_class_get_field_from_name(vmc, fieldName) : nullptr;
    if (!f) return nullptr;
    void* vi = nullptr;
    il2cpp_field_get_value(vmi, f, &vi);
    if (!vi) return nullptr;
    Il2CppClass* vc = il2cpp_object_get_class(vi);
    FieldInfo* sf = vc ? il2cpp_class_get_field_from_name(vc, OBF_FIELD_SAVES) : nullptr;
    if (!sf) return nullptr;
    void* si = nullptr;
    il2cpp_field_get_value(vi, sf, &si);
    return si;
}

int GetListSize(void* listObj) {
    if (!listObj) return 0;
    Il2CppClass* lc = il2cpp_object_get_class(listObj);
    FieldInfo* sz = lc ? il2cpp_class_get_field_from_name(lc, "_size") : nullptr;
    if (!sz) return 0;
    int size = 0;
    il2cpp_field_get_value(listObj, sz, &size);
    return (size > 0 && size < 100) ? size : 0;
}

void** GetListItems(void* listObj) {
    if (!listObj) return nullptr;
    Il2CppClass* lc = il2cpp_object_get_class(listObj);
    FieldInfo* it = lc ? il2cpp_class_get_field_from_name(lc, "_items") : nullptr;
    if (!it) return nullptr;
    void* ia = nullptr;
    il2cpp_field_get_value(listObj, it, &ia);
    return ia ? (void**)((uintptr_t)ia + Layout::kArrayData) : nullptr;
}

std::string GetSaveName(void* saveObj) {
    if (!saveObj) return "?";
    Il2CppClass* sc = il2cpp_object_get_class(saveObj);
    FieldInfo* nf = sc ? il2cpp_class_get_field_from_name(sc, OBF_FIELD_NAME) : nullptr;
    if (!nf) return "?";
    Il2CppString* ns = nullptr;
    il2cpp_field_get_value(saveObj, nf, &ns);
    return ns ? Il2CppStringToUtf8(ns) : "?";
}

void* GetSaveRuntime(void* saveObj) {
    if (!saveObj) return nullptr;
    Il2CppClass* sc = il2cpp_object_get_class(saveObj);
    FieldInfo* rf = sc ? il2cpp_class_get_field_from_name(sc, OBF_FIELD_RUNTIME_VAR) : nullptr;
    if (!rf) return nullptr;
    void* ro = nullptr;
    il2cpp_field_get_value(saveObj, rf, &ro);
    return ro;
}

bool IsBoolProtected(const std::string& name, double now) {
    std::lock_guard<std::mutex> lk(g_bool_override_mutex);
    auto it = g_bool_override_until.find(name);
    return it != g_bool_override_until.end() && now < it->second;
}

bool LookupOldBool(const std::vector<BoolVariable>& olds, const std::string& name, bool& out) {
    for (auto& ob : olds) {
        if (ob.name == name) { out = ob.value; return true; }
    }
    return false;
}
} // namespace

void ReadVariableList(void* part, Il2CppClass* pc) {
    std::lock_guard<std::mutex> lock(g_varMutex);
    std::vector<BoolVariable> oldBools = g_boolVariables;
    g_partVariables.clear(); g_boolVariables.clear(); g_textVariables.clear();

    if (!part || !pc || !IsUnityObjAlive((Il2CppObject*)part)) return;
    FieldInfo* vmf = il2cpp_class_get_field_from_name(pc, OBF_FIELD_VARS_MODULE);
    if (!vmf) return;
    void* vmi = nullptr;
    il2cpp_field_get_value(part, vmf, &vmi);
    Il2CppClass* vmc = vmi ? il2cpp_object_get_class(vmi) : nullptr;
    if (!vmc) return;

    if (void* listObj = GetSavesList(vmi, vmc, OBF_FIELD_DOUBLE_VARS)) {
        int size = GetListSize(listObj); void** items = GetListItems(listObj);
        if (items) for (int k = 0; k < size; k++) {
            if (void* so = items[k]) {
                void* ro = GetSaveRuntime(so);
                double vv = 0.0;
                if (ro && IsUnityObjAlive((Il2CppObject*)ro)) SafeReadDouble(ro, &vv);
                g_partVariables.push_back({GetSaveName(so), vv, so, ro});
            }
        }
    }
    if (void* listObj = GetSavesList(vmi, vmc, OBF_FIELD_BOOL_VARS)) {
        int size = GetListSize(listObj); void** items = GetListItems(listObj);
        if (items) {
            double now = GetCurrentTime();
            for (int k = 0; k < size; k++) {
                if (void* so = items[k]) {
                    void* ro = GetSaveRuntime(so);
                    bool bv = false;
                    if (ro && IsUnityObjAlive((Il2CppObject*)ro)) SafeReadBool(ro, &bv);
                    std::string vn = GetSaveName(so);
                    if (IsBoolProtected(vn, now)) LookupOldBool(oldBools, vn, bv);
                    g_boolVariables.push_back({vn, bv, ro, so});
                }
            }
        }
    }
    if (void* listObj = GetSavesList(vmi, vmc, OBF_FIELD_STRING_VARS)) {
        int size = GetListSize(listObj); void** items = GetListItems(listObj);
        if (items) for (int k = 0; k < size; k++) {
            if (void* so = items[k]) {
                void* ro = GetSaveRuntime(so);
                std::string sv;
                if (ro && IsUnityObjAlive((Il2CppObject*)ro)) SafeReadString(ro, sv);
                g_textVariables.push_back({GetSaveName(so), sv, ro, so});
            }
        }
    }
}