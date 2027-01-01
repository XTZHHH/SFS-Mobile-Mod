#include "Common.h"
#include "ObfuscatedNames.h"
#include <cmath>
#include <cstring>
#include <cctype>
#include <vector>
#include <map>
#include <set>
#include <algorithm>
#include <string>
#include <unordered_map>

// ==============================================================================
// DeltaVCalculator.cpp —— 火箭分级 Δv 计算
// ------------------------------------------------------------------------------
// 职责：遍历玩家火箭的所有零件，按“分离器/引擎高度”切分飞行级，逐级用
//       齐奥尔科夫斯基火箭方程算出 Δv、燃烧时间、质量比，写入 g_flightData。
// 在整体流程中的位置：
//   FlightTelemetry 每秒(且质量未突变时)调用 DeltaV_Calculate(rocket)
//   -> 本文件读取零件/引擎/油箱字段 -> 填 g_flightData.dvStageValues 等
//   -> MenuFlightTelemetry 展示“总 Δv”“分级 Δv 明细”。
// 核心公式（每级独立）：
//   Δv = 9.8 · Isp · ln(m0 / m1)
//   其中 Isp 为该级所有发动机按流量加权的等效比冲：
//       Isp_eq = ΣF / Σ(F/Isp)      （F 为该发动机满推力，单位吨力）
//   m0 = 该级点火瞬间的“整枚火箭”质量（含上方所有级）
//   m1 = m0 - 该级燃料质量（本级燃料烧完后的质量）
//   质量比 r = m0 / m1，燃烧时间 t = 燃料质量 / 流量，流量 = ΣF / Isp_eq。
// 为什么分离级要单独算：
//   每次分离都会抛掉下级的干重，剩余火箭的 m0/m1 都变了，Δv 不可简单相加，
//   必须按“从下往上逐级累加初始质量(staticInitialMass)”重新代入方程。
// 单位约定：质量(ton)、推力(tonf，1 tf = 9.8 kN)、Isp(秒)、Δv(m/s)。
// 主要坑：
//   1. 发动机必须按“是否开启/是否有燃料”识别，不能按最低 Y 猜（见 FlightTelemetry）。
//   2. 读到的零件质量总和可能与 Rigidbody 质量不符，需要按比例重标定。
//   3. il2cpp 字段多为包装类，需递归解包；指针随时可能失效，读前要判活。
// ==============================================================================

extern bool IsUnityObjAlive(Il2CppObject* obj);

// ────── 反射缓存：类 / 字段 ──────
// 首次解析后缓存，避免每帧按名字查字段；找不到的字段保持 nullptr，相关功能降级。
static struct {
    Il2CppClass* engine   = nullptr;
    Il2CppClass* resource = nullptr;
    Il2CppClass* resType  = nullptr;
    Il2CppClass* staging  = nullptr;
    Il2CppClass* stage    = nullptr;
    Il2CppClass* part     = nullptr;
    Il2CppClass* sandbox  = nullptr;
    bool inited = false;
} s_cls;

// 字段缓存：发动机(thrust/ISP/source/isVacuum)、油箱(wetMass/dryMassPercent/resourcePercent/mass)、
// 分级(staging.stages / stage.parts)、零件模块表与质量、火箭挂载点、沙盒无限燃料开关。
static struct {
    FieldInfo* e_thrust = nullptr;
    FieldInfo* e_isp = nullptr;
    FieldInfo* e_source = nullptr;
    FieldInfo* e_isVacuum = nullptr;
    FieldInfo* r_wetMass = nullptr;
    FieldInfo* r_dryMassPct = nullptr;
    FieldInfo* r_resourcePct = nullptr;
    FieldInfo* r_mass = nullptr;
    FieldInfo* r_resourceType = nullptr;
    FieldInfo* rt_resourceMass = nullptr;
    FieldInfo* rk_partHolder = nullptr;
    FieldInfo* rk_staging = nullptr;
    FieldInfo* st_stages = nullptr;
    FieldInfo* sg_parts = nullptr;
    FieldInfo* p_modules = nullptr;
    FieldInfo* p_mass = nullptr;
    FieldInfo* sb_main = nullptr;
    FieldInfo* sb_infinite = nullptr;
    bool inited = false;
} s_f;

static std::map<Il2CppClass*, MethodInfo*> s_getValueCache;

// ────── 指针合法性 / 字符串工具 ──────
// IsSafePtr：粗筛一个地址是否像合法的 8 字节对齐堆指针(排除 null、内核段、未对齐)。
// 它能挡掉大部分“已释放对象残留的垃圾指针”，但挡不住所有，所以后面还要配合
// IsUnityObjAlive 再确认。
static inline bool IsSafePtr(const void* p) {
    uintptr_t a = (uintptr_t)p;
    if (a < 0x10000) return false;
    if (a > 0x7FFFFFFFFFFFULL) return false;
    if (a & 0x7) return false;
    return true;
}
static inline bool SafeObjCheck(const void* p) { return IsSafePtr(p); }

// 大小写不敏感的字符串比较：il2cpp 字段名可能大小写不一致，做宽松匹配。
static bool IEquals(const char* a, const char* b) {
    if (!a || !b) return false;
    while (*a && *b) {
        char ca = (*a >= 'A' && *a <= 'Z') ? (char)(*a + 32) : *a;
        char cb = (*b >= 'A' && *b <= 'Z') ? (char)(*b + 32) : *b;
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == 0 && *b == 0;
}

// 在类及其最多 6 层父类中按候选名(可多个)找字段，先精确后忽略大小写匹配。
static FieldInfo* FindFieldAny(Il2CppClass* cls, std::initializer_list<const char*> names) {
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
            for (const char* n : names) if (IEquals(fn, n)) return f;
        }
        k = il2cpp_class_get_parent(k);
    }
    return nullptr;
}

// 按“字段类型名”找字段：用于字段名被混淆/不确定，但类型名可辨认的场景
// （如 SurfaceData、Polygon、List<Surfaces>）。
static FieldInfo* FindFieldByTypeName(Il2CppClass* cls, const char* typeNamePart) {
    if (!cls || !typeNamePart) return nullptr;
    void* iter = nullptr;
    FieldInfo* f = nullptr;
    while ((f = il2cpp_class_get_fields(cls, &iter))) {
        const Il2CppType* t = il2cpp_field_get_type(f);
        const char* tn = t ? il2cpp_type_get_name(t) : nullptr;
        if (tn && strstr(tn, typeNamePart)) return f;
    }
    return nullptr;
}

static FieldInfo* FindSurfaceDataField(Il2CppClass* cls) {
    return FindFieldByTypeName(cls, OBF_Type_SurfaceData);
}

static FieldInfo* FindSurfacesListField(Il2CppClass* cls) {
    if (!cls) return nullptr;
    void* iter = nullptr;
    FieldInfo* f = nullptr;
    while ((f = il2cpp_class_get_fields(cls, &iter))) {
        const Il2CppType* t = il2cpp_field_get_type(f);
        const char* tn = t ? il2cpp_type_get_name(t) : nullptr;
        if (tn && strstr(tn, "List") && strstr(tn, "Surfaces")) return f;
    }
    return nullptr;
}

// get_Value 方法按类缓存：同一包装类的 getter 只需查一次。
static MethodInfo* FindGetValueGetter(Il2CppClass* cls) {
    if (!cls) return nullptr;
    auto it = s_getValueCache.find(cls);
    if (it != s_getValueCache.end()) return it->second;

    MethodInfo* found = nullptr;
    Il2CppClass* k = cls;
    for (int i = 0; k && i < 6; i++) {
        found = il2cpp_class_get_method_from_name(k, OBF_METHOD_GET_VALUE, 0);
        if (found) break;
        k = il2cpp_class_get_parent(k);
    }
    s_getValueCache[cls] = found;
    return found;
}

// 判断字段是否为值类型(如 float/double 的 struct)；值类型直接按偏移读，
// 引用类型(包装类)才需要走 get_Value 解包。
static bool IsFieldValueType(const Il2CppType* t) {
    if (!t) return false;
    if (!il2cpp_class_from_il2cpp_type || !il2cpp_class_is_valuetype) return false;
    Il2CppClass* fc = il2cpp_class_from_il2cpp_type(t);
    if (!fc) return false;
    return il2cpp_class_is_valuetype(fc);
}

// 包装类类型名特征：带 Reference/Local/Composed/Variable 的基本都是“数值包装”。
static bool IsWrapperTypeName(const char* tn) {
    if (!tn) return false;
    return strstr(tn, "Reference") || strstr(tn, "Local") ||
           strstr(tn, "Composed") || strstr(tn, "Variable");
}

// 读取“引用包装”字段的数值：
// 字段 f 本身是对象引用，需取到包装对象后调用 get_Value()，或读其 value 字段。
// 兼容 float(Single) 与 double(Double) 两种返回值；任何异常都返回 0。
static double ReadDoubleRef(void* obj, FieldInfo* f) {
    if (!obj || !f || !SafeObjCheck(obj)) return 0.0;

    void* wrapped = nullptr;
    il2cpp_field_get_value(obj, f, &wrapped);
    if (!SafeObjCheck(wrapped) || !IsUnityObjAlive((Il2CppObject*)wrapped)) return 0.0;

    Il2CppClass* wc = il2cpp_object_get_class(wrapped);
    if (!wc) return 0.0;

    MethodInfo* gm = FindGetValueGetter(wc);
    if (gm) {
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(gm, wrapped, nullptr, &ex);
        if (!ex && boxed) {
            void* raw = il2cpp_object_unbox(boxed);
            if (raw) {
                const Il2CppType* rt = il2cpp_method_get_return_type(gm);
                const char* rtn = rt ? il2cpp_type_get_name(rt) : nullptr;
                double v = 0.0;
                if (rtn && strstr(rtn, "Single")) v = (double)(*(float*)raw);
                else if (rtn && strstr(rtn, "Double")) v = *(double*)raw;
                if (std::isfinite(v)) return v;
            }
        }
    }

    FieldInfo* vf = FindFieldAny(wc, {OBF_FIELD_VALUE, OBF_FIELD_VALUE_CAP, OBF_FIELD_M_VALUE, OBF_FIELD_LOCAL_VALUE});
    if (vf) {
        const Il2CppType* vt = il2cpp_field_get_type(vf);
        const char* vtn = vt ? il2cpp_type_get_name(vt) : nullptr;
        if (vtn) {
            if (strstr(vtn, "Single")) { float v = 0; il2cpp_field_get_value(wrapped, vf, &v); return (double)v; }
            if (strstr(vtn, "Double")) { double v = 0; il2cpp_field_get_value(wrapped, vf, &v); return v; }
        }
    }
    return 0.0;
}

// 稳健的数值字段读取：先看字段真实类型。
//   包装类(引用类型且类型名像 Reference/Local/Composed/Variable) -> ReadDoubleRef 解包
//   Single/Double/Int32/UInt32/Boolean -> 直接按偏移读并转成 double
// 这样同一份代码能适配不同版本/不同模块里“有时是裸 float、有时是包装类”的差异。
static double ReadNumericRobust(void* obj, FieldInfo* f, int depth = 0) {
    if (!obj || !f || depth > 3 || !SafeObjCheck(obj)) return 0.0;

    const Il2CppType* t = il2cpp_field_get_type(f);
    const char* tn = t ? il2cpp_type_get_name(t) : nullptr;
    if (!tn) return 0.0;

    if (!IsFieldValueType(t) && IsWrapperTypeName(tn)) return ReadDoubleRef(obj, f);

    if (strstr(tn, "Single")) { float v = 0; il2cpp_field_get_value(obj, f, &v); return (double)v; }
    if (strstr(tn, "Double")) { double v = 0; il2cpp_field_get_value(obj, f, &v); return v; }
    if (strstr(tn, "Int32") || strstr(tn, "UInt32")) { int32_t v = 0; il2cpp_field_get_value(obj, f, &v); return (double)v; }
    if (strstr(tn, "Boolean")) { bool v = false; il2cpp_field_get_value(obj, f, &v); return v ? 1.0 : 0.0; }
    return 0.0;
}

// ────── 发动机字段/Isp 解析（按实际类缓存）──────
// 1.7 同时存在新版发动机和兼容 1.6 的旧版发动机，它们可能不是同一个类，
// 字段偏移和 Isp 实现都可能不同。绝不能拿 EngineModule 的 FieldInfo 去读
// 旧版发动机对象，否则会读错值——这正是个别引擎 Δv 异常的原因之一。
struct EngineFields {
    FieldInfo* thrust = nullptr;
    FieldInfo* isp = nullptr;
    FieldInfo* isVacuum = nullptr;
};

static std::unordered_map<Il2CppClass*, EngineFields> s_engineFields;

static EngineFields GetEngineFields(void* engine) {
    if (!engine) return {};
    Il2CppClass* cls = il2cpp_object_get_class(engine);
    if (!cls) return {};
    auto it = s_engineFields.find(cls);
    if (it != s_engineFields.end()) return it->second;

    EngineFields f;
    f.thrust   = FindFieldAny(cls, {OBF_FIELD_ENGINE_THRUST});
    f.isp      = FindFieldAny(cls, {OBF_FIELD_ENGINE_ISP});
    f.isVacuum = FindFieldAny(cls, {OBF_FIELD_IS_VACUUM});
    s_engineFields[cls] = f;
    return f;
}

// 普通难度下 EngineModule.Isp == ISP.Value（IspMultiplier = 1），因此直接读
// ISP 字段即可，不再枚举访问器去取含难度乘数的属性值。其他（真实）难度暂不
// 支持，自动发射/转移逻辑都按普通难度设计。
static double ReadEffectiveIsp(void* engine, const EngineFields& fields) {
    if (!engine) return 0.0;
    return fields.isp ? ReadNumericRobust(engine, fields.isp) : 0.0;
}

static bool EngineIsVacuum(void* engine, const EngineFields& fields) {
    if (!engine || !fields.isVacuum) return false;
    bool isVacuum = false;
    il2cpp_field_get_value(engine, fields.isVacuum, &isVacuum);
    return isVacuum;
}

// EngineModule.vacuumMaxPressure = 0.25：环境压力(用密度比近似)低于该值
// 时才允许真空发动机点火。读不到大气数据时保守返回 true，避免把级算成 0。
static bool VacuumEnginesUsableNow() {
    double rho  = g_flightData.currentDensity;
    double rho0 = g_flightData.seaLevelDensity;
    if (!(rho0 > 1e-9) || !std::isfinite(rho) || !std::isfinite(rho0)) return true;
    double ratio = rho / rho0;
    if (!std::isfinite(ratio) || ratio < 0.0) return true;
    return ratio <= 0.25;
}

// ────── 直接按内存布局读取数组 / List / Dictionary ──────
// 为绕过反射开销，这里直接读 il2cpp 容器对象的内存：
//   Il2CppArray：+0x18 为元素个数，+0x20 起为元素数据。
//   List<T>：字段 _items(元素数组) 与 _size(实际元素数)。
//   Dictionary<K,V>：+0x18 指向 entries 数组；每个 entry 24 字节：
//        +0x00 hashCode(int，<0 表示空闲槽)、+0x08 key、+0x10 value、+0x18 next。
// 下面函数都先用 IsSafePtr 粗筛，并限制长度上限(<=5000)防止被垃圾数据撑爆。
static int ReadArrayLen(void* arr) {
    if (!SafeObjCheck(arr)) return 0;
    int n = *(int*)((uintptr_t)arr + Layout::kArrayLength);
    return (n > 0 && n < 5000) ? n : 0;
}
static void** ReadArrayData(void* arr) {
    if (!SafeObjCheck(arr)) return nullptr;
    return (void**)((uintptr_t)arr + Layout::kArrayData);
}
static int ReadListSize(void* list) {
    if (!SafeObjCheck(list)) return 0;
    Il2CppClass* c = il2cpp_object_get_class(list);
    FieldInfo* f = c ? il2cpp_class_get_field_from_name(c, "_size") : nullptr;
    if (!f) return 0;
    int n = 0; il2cpp_field_get_value(list, f, &n);
    return (n > 0 && n < 5000) ? n : 0;
}
static void** ReadListItems(void* list) {
    if (!SafeObjCheck(list)) return nullptr;
    Il2CppClass* c = il2cpp_object_get_class(list);
    FieldInfo* f = c ? il2cpp_class_get_field_from_name(c, "_items") : nullptr;
    if (!f) return nullptr;
    void* arr = nullptr; il2cpp_field_get_value(list, f, &arr);
    return ReadArrayData(arr);
}
static bool IsDictionaryObj(void* obj) {
    if (!SafeObjCheck(obj)) return false;
    Il2CppClass* c = il2cpp_object_get_class(obj);
    if (!c) return false;
    const char* n = il2cpp_class_get_name(c);
    return n && strstr(n, "Dictionary") != nullptr;
}

struct DictPair { Il2CppString* key; void* value; };

static std::vector<DictPair> ReadDictionaryPairs(void* dict) {
    std::vector<DictPair> out;
    if (!SafeObjCheck(dict)) return out;
    uintptr_t entriesAddr = *(uintptr_t*)((uintptr_t)dict + Layout::kDictEntries);
    if (!IsSafePtr((void*)entriesAddr)) return out;
    int len = *(int*)((uintptr_t)entriesAddr + Layout::kArrayLength);
    if (len <= 0 || len > 2000) return out;
    uintptr_t base = entriesAddr + Layout::kArrayData;
    for (int i = 0; i < len; i++) {
        uintptr_t ep = base + (uintptr_t)i * Layout::kDictEntrySize;
        if (*(int*)ep < 0) continue;
        Il2CppString* key = *(Il2CppString**)(ep + Layout::kEntryKey);
        if (!SafeObjCheck(key)) continue;
        void* value = *(void**)(ep + Layout::kEntryValue);
        if (SafeObjCheck(value)) out.push_back({key, value});
    }
    return out;
}

// 判断一个集合是否为“引用元素类型”。ILD 的 _items 若是值类型数组，
// 直接当 void* 指针读会错位，所以这类集合返回空(不参与零件遍历)。
static bool IsElementReferenceType(void* coll) {
    if (!SafeObjCheck(coll)) return false;
    Il2CppClass* c = il2cpp_object_get_class(coll);
    if (!c) return false;
    FieldInfo* it = il2cpp_class_get_field_from_name(c, "_items");
    if (it) {
        const Il2CppType* t = il2cpp_field_get_type(it);
        if (t && !IsFieldValueType(t)) return true;
        return false;
    }
    if (il2cpp_class_get_element_class && il2cpp_class_is_valuetype) {
        Il2CppClass* ec = il2cpp_class_get_element_class(c);
        if (ec) return !il2cpp_class_is_valuetype(ec);
    }
    return true;
}

// 统一的“把集合读成 vector<void*>”入口：自动区分 Dictionary / List / 数组。
// 非引用元素集合会返回空，调用方据此跳过。
static std::vector<void*> ReadCollection(void* coll) {
    std::vector<void*> out;
    if (!SafeObjCheck(coll)) return out;
    if (IsDictionaryObj(coll)) {
        for (auto& p : ReadDictionaryPairs(coll)) out.push_back(p.value);
        return out;
    }
    if (!IsElementReferenceType(coll)) return out;
    Il2CppClass* c = il2cpp_object_get_class(coll);
    if (!c) return out;
    FieldInfo* it = il2cpp_class_get_field_from_name(c, "_items");
    if (it) {
        int n = ReadListSize(coll);
        void** d = ReadListItems(coll);
        if (d) for (int i = 0; i < n; i++) if (SafeObjCheck(d[i])) out.push_back(d[i]);
    } else {
        int n = ReadArrayLen(coll);
        void** d = ReadArrayData(coll);
        if (d) for (int i = 0; i < n; i++) if (SafeObjCheck(d[i])) out.push_back(d[i]);
    }
    return out;
}

// 判断类是否为 PolygonData(或其派生)：零件外形多边形数据，用来求零件上下边界。
static bool IsPolygonDataClass(Il2CppClass* cls) {
    if (!cls) return false;
    Il2CppClass* k = cls;
    for (int i = 0; k && i < 8; i++) {
        const char* n = il2cpp_class_get_name(k);
        if (n && strcmp(n, OBF_PolygonData) == 0) return true;
        k = il2cpp_class_get_parent(k);
    }
    return false;
}

// ────── 初始化：解析类与字段 ──────
// 分两步：先拿类(InitDV)，再拿字段并校验必需字段齐全(InitDVFields)。
// 注意一些类名被混淆(如 staging)，统一走 ObfuscatedNames.h 宏。
static void InitDV() {
    if (s_cls.inited) return;

    s_cls.engine   = FindClassByNameAcrossAssemblies(OBF_EngineModule);
    s_cls.resource = FindClassByNameAcrossAssemblies(OBF_ResourceModule);
    s_cls.resType  = FindClassByNameAcrossAssemblies(OBF_ResourceType);
    s_cls.staging  = FindClassByNameAcrossAssemblies(OBF_Staging);
    s_cls.stage    = FindClassByNameAcrossAssemblies(OBF_Stage);
    s_cls.part     = FindClassByNameAcrossAssemblies(OBF_Part);
    s_cls.sandbox  = FindClassByNameAcrossAssemblies(OBF_SandboxSettings);

    if (s_cls.engine && s_cls.resource && s_cls.staging && s_cls.stage && s_cls.part) {
        s_cls.inited = true;
    }
}

// 解析全部字段并校验必需项；缺一个就不启用，避免带着半套字段算出错误 Δv。
static void InitDVFields() {
    if (s_f.inited) return;
    InitDV();
    if (!s_cls.inited) return;

    if (s_cls.engine) {
        s_f.e_thrust   = FindFieldAny(s_cls.engine, {OBF_FIELD_ENGINE_THRUST});
        s_f.e_isp      = FindFieldAny(s_cls.engine, {OBF_FIELD_ENGINE_ISP});
        s_f.e_source   = FindFieldAny(s_cls.engine, {OBF_FIELD_ENGINE_SOURCE});
        s_f.e_isVacuum = FindFieldAny(s_cls.engine, {OBF_FIELD_IS_VACUUM});
    }

    if (s_cls.resource) {
        s_f.r_wetMass      = FindFieldAny(s_cls.resource, {OBF_FIELD_RESOURCE_WET_MASS});
        s_f.r_dryMassPct   = FindFieldAny(s_cls.resource, {OBF_FIELD_RESOURCE_DRY_PCT});
        s_f.r_resourcePct  = FindFieldAny(s_cls.resource, {OBF_FIELD_RESOURCE_PERCENT});
        s_f.r_mass         = FindFieldAny(s_cls.resource, {OBF_FIELD_MASS});
        s_f.r_resourceType = FindFieldAny(s_cls.resource, {OBF_FIELD_RESOURCE_TYPE});
    }

    if (s_cls.resType) {
        s_f.rt_resourceMass = FindFieldAny(s_cls.resType, {OBF_FIELD_RESOURCE_MASS});
    }

    if (s_cls.staging) s_f.st_stages = FindFieldAny(s_cls.staging, {OBF_FIELD_STAGES});
    if (s_cls.stage)   s_f.sg_parts  = FindFieldAny(s_cls.stage, {OBF_FIELD_PARTS});

    if (s_cls.part) {
        s_f.p_modules = FindFieldAny(s_cls.part, {OBF_Part_modules});
        s_f.p_mass    = FindFieldAny(s_cls.part, {OBF_FIELD_MASS});
    }

    Il2CppClass* rocketCls = FindClassByNameAcrossAssemblies(OBF_Rocket);
    if (rocketCls) {
        s_f.rk_partHolder = FindFieldAny(rocketCls, {OBF_FIELD_PART_HOLDER});
        s_f.rk_staging    = FindFieldAny(rocketCls, {OBF_FIELD_STAGING});
    }

    if (s_cls.sandbox) {
        s_f.sb_main     = FindFieldAny(s_cls.sandbox, {OBF_FIELD_MAIN});
        s_f.sb_infinite = FindFieldAny(s_cls.sandbox, {OBF_FIELD_INFINITE_FUEL});
    }

    bool ok = s_f.e_thrust && s_f.e_isp && s_f.e_source
           && s_f.r_wetMass && s_f.r_dryMassPct && s_f.r_resourcePct
           && s_f.st_stages && s_f.sg_parts
           && s_f.p_modules && s_f.p_mass
           && s_f.rk_partHolder;
    if (ok) {
        s_f.inited = true;
    }
}

// ────── ResourceModule 属性访问器 ──────
// PC 源码与手机 dump 中 double 无参属性的顺序一致：
//   0 DryMassMultiplier
//   1 DryMassPercent
//   2 TotalResourceCapacity
//   3 ResourceAmount          <- 当前资源量（已含干重/难度修正）
//   4 ResourceSpace
// 直接用 ResourceAmount · resourceMass 得到真实燃料质量，避免满油时
// 反解干重比例退化为估算。取到后会用 capacity·resourcePercent 交叉校验，
// 顺序若在未来版本变化则自动回退旧算法。
struct ResourceAccessors {
    const MethodInfo* capacity = nullptr;
    const MethodInfo* amount = nullptr;
};
static std::unordered_map<Il2CppClass*, ResourceAccessors> s_resourceAccessors;

static double InvokeDoubleGetter(const MethodInfo* m, void* obj) {
    if (!m || !obj) return -1.0;
    Il2CppException* ex = nullptr;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m, obj, nullptr, &ex);
    if (ex || !boxed) return -1.0;
    void* raw = il2cpp_object_unbox(boxed);
    if (!raw) return -1.0;
    double v = *(double*)raw;
    return std::isfinite(v) ? v : -1.0;
}

static ResourceAccessors GetResourceAccessors(void* tank) {
    if (!tank) return {};
    Il2CppClass* cls = il2cpp_object_get_class(tank);
    if (!cls) return {};
    auto it = s_resourceAccessors.find(cls);
    if (it != s_resourceAccessors.end()) return it->second;

    const MethodInfo* getters[8] = {};
    int n = 0;
    void* iter = nullptr;
    const MethodInfo* m = nullptr;
    while ((m = il2cpp_class_get_methods(cls, &iter)) && n < 8) {
        if (!il2cpp_method_get_param_count || il2cpp_method_get_param_count(m) != 0) continue;
        const Il2CppType* rt = il2cpp_method_get_return_type
                             ? il2cpp_method_get_return_type(m) : nullptr;
        const char* tn = (rt && il2cpp_type_get_name) ? il2cpp_type_get_name(rt) : nullptr;
        if (!tn || !strstr(tn, "Double")) continue;
        getters[n++] = m;
    }

    ResourceAccessors acc;
    if (n >= 4) {
        acc.capacity = getters[2];
        acc.amount = getters[3];
    }
    s_resourceAccessors[cls] = acc;
    return acc;
}

// ────── 资源单位质量 ──────
// ResourceType.resourceMass：每单位资源的质量。多数燃料为 1，但 1.7 新增
// 资源/模组燃料可能不同，不能用“单位数 = 吨数”硬算。
static double ReadResourceMassPerUnit(void* tank) {
    if (!SafeObjCheck(tank) || !s_f.r_resourceType || !s_f.rt_resourceMass) return 1.0;
    void* resType = nullptr;
    il2cpp_field_get_value(tank, s_f.r_resourceType, &resType);
    if (!SafeObjCheck(resType)) return 1.0;
    double m = ReadNumericRobust(resType, s_f.rt_resourceMass);
    return (std::isfinite(m) && m > 0.0) ? m : 1.0;
}

// ────── 油箱可用燃料质量 ──────
// 首选直接调用 ResourceModule.ResourceAmount：游戏已经算好当前资源量，
// 再乘 ResourceType.resourceMass 即为真实燃料质量，满油也不会退化成估算。
// 若属性顺序在未来版本变化，交叉校验失败后回退到 mass 反解/干重公式。
// 1.7 PC 源码 ResourceModule.RecalculateMass：
//   mass = DryMassPercent·wetMass + ResourceAmount·resourceMass
//   ResourceAmount = (1 - DryMassPercent)·wetMass·resourcePercent
static double ReadTankFuelMass(void* tank) {
    if (!SafeObjCheck(tank)) return 0.0;
    double wetMass = s_f.r_wetMass ? ReadNumericRobust(tank, s_f.r_wetMass) : 0.0;
    double dryPct  = s_f.r_dryMassPct ? ReadNumericRobust(tank, s_f.r_dryMassPct) : 0.0;
    double resPct  = s_f.r_resourcePct ? ReadNumericRobust(tank, s_f.r_resourcePct) : 0.0;

    if (wetMass <= 0.0) return 0.0;
    if (dryPct < 0.0) dryPct = 0.0;
    if (dryPct > 1.0) dryPct = 1.0;
    if (resPct < 0.0) resPct = 0.0;
    if (resPct > 1.0) resPct = 1.0;

    double resMass = ReadResourceMassPerUnit(tank);

    // 首选：直接读游戏 ResourceAmount（满油/半油都精确，包含难度干重修正）。
    ResourceAccessors acc = GetResourceAccessors(tank);
    if (acc.amount) {
        double amount = InvokeDoubleGetter(acc.amount, tank);
        double capacity = acc.capacity ? InvokeDoubleGetter(acc.capacity, tank) : -1.0;
        if (amount >= 0.0) {
            bool valid = false;
            if (capacity > 0.0) {
                double expected = capacity * resPct;
                double tol = std::max(1e-4, capacity * 0.02);
                valid = std::fabs(amount - expected) <= tol;
            } else {
                valid = amount <= wetMass * 1.01 + 1e-6;
            }
            if (valid) {
                double fuel = amount * resMass;
                return (std::isfinite(fuel) && fuel > 0.0) ? fuel : 0.0;
            }
        }
    }

    double pr = resPct * resMass;

    // 次选：用游戏实时算出的 mass 反解，自动包含难度系数与资源单位质量。
    double massCur = s_f.r_mass ? ReadNumericRobust(tank, s_f.r_mass) : 0.0;
    if (massCur > 1e-9 && pr < 1.0 - 1e-6) {
        double d = (massCur / wetMass - pr) / (1.0 - pr);
        if (std::isfinite(d) && d >= 0.0 && d <= 1.0) {
            double fuel = (1.0 - d) * wetMass * pr;
            if (std::isfinite(fuel) && fuel > 0.0) return fuel;
        }
    }

    // 兜底：mass 字段还没初始化时按公式估算。
    double fuel = wetMass * (1.0 - dryPct) * resPct * resMass;
    return (std::isfinite(fuel) && fuel > 0.0) ? fuel : 0.0;
}

static bool IsSeparatorModuleKey(const std::string& key) {
    return key == "DetachModule" ||
           key == "SplitModule" ||
           key == "DockingPortModule";
}

// 分离器判定：恢复上一版逻辑，按 DetachModule / SplitModule / DockingPortModule
// 模块键划分级；分离面只用于尽量求接缝位置，读取失败时退回零件中心 Y。
static bool IsSeparatorPart(void* part) {
    if (!SafeObjCheck(part) || !s_f.p_modules) return false;
    void* dict = nullptr;
    il2cpp_field_get_value(part, s_f.p_modules, &dict);
    if (!SafeObjCheck(dict)) return false;

    for (auto& pr : ReadDictionaryPairs(dict)) {
        if (IsSeparatorModuleKey(Il2CppStringToUtf8(pr.key))) return true;
    }
    return false;
}

// 找到分离器的“分离面”对象：不同分离器模块用不同字段名
// (separationSurface/occupationSurface/surface/fairingSurface)，逐个尝试；
// 都失败再按类型名找 SurfaceData 字段。找不到返回 false，调用方退回零件中心 Y。
static bool FindSeparatorSurfaceObj(void* part, void*& outSurfaceObj) {
    outSurfaceObj = nullptr;
    if (!SafeObjCheck(part) || !s_f.p_modules) return false;

    void* dict = nullptr;
    il2cpp_field_get_value(part, s_f.p_modules, &dict);
    if (!SafeObjCheck(dict)) return false;

    for (auto& pr : ReadDictionaryPairs(dict)) {
        std::string key = Il2CppStringToUtf8(pr.key);
        if (!IsSeparatorModuleKey(key)) continue;

        auto modList = ReadCollection(pr.value);
        for (void* mod : modList) {
            if (!SafeObjCheck(mod) || !IsUnityObjAlive((Il2CppObject*)mod)) continue;
            Il2CppClass* mc = il2cpp_object_get_class(mod);
            if (!mc) continue;

            const char* fieldNames[] = {
                "separationSurface", "occupationSurface", "surface", "fairingSurface"
            };
            for (const char* fn : fieldNames) {
                FieldInfo* f = il2cpp_class_get_field_from_name(mc, fn);
                if (!f) continue;
                void* surf = nullptr;
                il2cpp_field_get_value(mod, f, &surf);
                if (SafeObjCheck(surf) && IsUnityObjAlive((Il2CppObject*)surf)) {
                    outSurfaceObj = surf;
                    return true;
                }
            }

            FieldInfo* fType = FindSurfaceDataField(mc);
            if (fType) {
                void* surf = nullptr;
                il2cpp_field_get_value(mod, fType, &surf);
                if (SafeObjCheck(surf) && IsUnityObjAlive((Il2CppObject*)surf)) {
                    outSurfaceObj = surf;
                    return true;
                }
            }
        }
    }
    return false;
}

static void* GetTransformFromMonoBehaviour(void* mb) {
    if (!mb || !SafeObjCheck(mb)) return nullptr;
    Il2CppClass* mc = il2cpp_object_get_class(mb);
    if (!mc) return nullptr;
    MethodInfo* gtm = il2cpp_class_get_method_from_name(mc, "get_transform", 0);
    if (!gtm) return nullptr;
    Il2CppException* ex = nullptr;
    void* tr = il2cpp_runtime_invoke(gtm, mb, nullptr, &ex);
    return ex ? nullptr : tr;
}

// 世界坐标 -> 零件挂载点(partHolder)局部 Y，用以把所有零件放到同一纵向坐标系比较。
static float WorldPointToLocalY(void* partHolderTransform, float worldX, float worldY) {
    if (!partHolderTransform) return worldY;
    Il2CppClass* tc = il2cpp_object_get_class(partHolderTransform);
    if (!tc) return worldY;
    MethodInfo* mInv = il2cpp_class_get_method_from_name(tc, "InverseTransformPoint", 1);
    if (!mInv) return worldY;

    Vector3 wp = { worldX, worldY, 0.0f };
    void* args[1] = { &wp };
    Il2CppException* ex = nullptr;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(mInv, partHolderTransform, args, &ex);
    if (ex || !boxed) return worldY;
    Vector3* lp = (Vector3*)il2cpp_object_unbox(boxed);
    return lp ? lp->y : worldY;
}

// 求分离器“接缝”的局部 Y：取分离面各线段端点的世界坐标，转局部后求平均。
// 用接缝而非零件中心，能更准地把上下两级沿真实的分离位置切开。
static bool GetSeparatorSeamLocalY(void* part, void* partHolderTransform, float& outY) {
    outY = 0.0f;
    void* surfaceObj = nullptr;
    if (!FindSeparatorSurfaceObj(part, surfaceObj)) return false;

    Il2CppClass* sc = il2cpp_object_get_class(surfaceObj);
    if (!sc) return false;

    FieldInfo* fSurfaces = il2cpp_class_get_field_from_name(sc, OBF_FIELD_SURFACES);
    if (!fSurfaces) fSurfaces = FindSurfacesListField(sc);
    if (!fSurfaces) return false;

    void* surfacesColl = nullptr;
    il2cpp_field_get_value(surfaceObj, fSurfaces, &surfacesColl);
    if (!SafeObjCheck(surfacesColl)) return false;

    double sumY = 0.0;
    int count = 0;

    auto surfacesList = ReadCollection(surfacesColl);
    for (void* surf : surfacesList) {
        if (!SafeObjCheck(surf)) continue;
        Il2CppClass* ssc = il2cpp_object_get_class(surf);
        if (!ssc) continue;

        MethodInfo* mGetWorld = il2cpp_class_get_method_from_name(ssc, OBF_METHOD_GET_SURFACES_WORLD, 0);
        if (!mGetWorld) continue;

        Il2CppException* ex = nullptr;
        Il2CppObject* lineArr = (Il2CppObject*)il2cpp_runtime_invoke(mGetWorld, surf, nullptr, &ex);
        if (ex || !lineArr) continue;

        int len = *(int*)((uintptr_t)lineArr + Layout::kArrayLength);
        if (len <= 0 || len > 1000) continue;

        float* data = (float*)((uintptr_t)lineArr + Layout::kArrayData);
        for (int i = 0; i < len; i++) {
            float sx = data[i*4 + 0];
            float sy = data[i*4 + 1];
            float ex2 = data[i*4 + 2];
            float ey = data[i*4 + 3];

            if (std::isfinite(sy)) {
                sumY += WorldPointToLocalY(partHolderTransform, sx, sy);
                count++;
            }
            if (std::isfinite(ey)) {
                sumY += WorldPointToLocalY(partHolderTransform, ex2, ey);
                count++;
            }
        }
    }

    if (count == 0) return false;
    outY = (float)(sumY / count);
    return true;
}

// 零件局部 Y（transform.m_LocalPosition.y）；拿不到时返回 0。
static float GetPartLocalY(void* part) {
    if (!SafeObjCheck(part)) return 0.0f;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return 0.0f;
    MethodInfo* gtm = il2cpp_class_get_method_from_name(pc, "get_transform", 0);
    if (!gtm) return 0.0f;
    void* tr = il2cpp_runtime_invoke(gtm, part, nullptr, nullptr);
    if (!SafeObjCheck(tr)) return 0.0f;
    Il2CppClass* tc = il2cpp_object_get_class(tr);
    if (!tc) return 0.0f;
    FieldInfo* posF = il2cpp_class_get_field_from_name(tc, "m_LocalPosition");
    if (posF) {
        Vector3 pos;
        il2cpp_field_get_value(tr, posF, &pos);
        return pos.y;
    }
    MethodInfo* glp = il2cpp_class_get_method_from_name(tc, "get_localPosition", 0);
    if (glp) {
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(glp, tr, nullptr, nullptr);
        if (boxed) {
            Vector3* v = (Vector3*)il2cpp_object_unbox(boxed);
            if (v) return v->y;
        }
    }
    return 0.0f;
}

// 求零件的纵向上下边界(局部 Y 的 min/max)：遍历零件所有 PolygonData 的顶点，
// 世界坐标经 InverseTransformPoint 转到挂载点局部系后取极值。
// 用“零件几何底边”而不是中心，能把不同直径/助推器的引擎归到正确的级。
static bool GetPartBottomTopY(void* part, void* partHolderTransform, float& outBottomY, float& outTopY) {
    outBottomY = 0.0f;
    outTopY = 0.0f;
    if (!SafeObjCheck(part) || !s_f.p_modules || !partHolderTransform) return false;

    void* dict = nullptr;
    il2cpp_field_get_value(part, s_f.p_modules, &dict);
    if (!SafeObjCheck(dict)) return false;

    double minY = 1e30, maxY = -1e30;
    bool found = false;

    for (auto& pr : ReadDictionaryPairs(dict)) {
        auto items = ReadCollection(pr.value);
        for (void* item : items) {
            if (!SafeObjCheck(item) || !IsUnityObjAlive((Il2CppObject*)item)) continue;
            Il2CppClass* ic = il2cpp_object_get_class(item);
            if (!ic) continue;
            if (!IsPolygonDataClass(ic)) continue;

            FieldInfo* fPolygon = il2cpp_class_get_field_from_name(ic, OBF_FIELD_POLYGON);
            if (!fPolygon) fPolygon = FindFieldByTypeName(ic, OBF_Type_Polygon);
            if (!fPolygon) continue;

            void* polygonObj = nullptr;
            il2cpp_field_get_value(item, fPolygon, &polygonObj);
            if (!SafeObjCheck(polygonObj)) continue;

            Il2CppClass* pc = il2cpp_object_get_class(polygonObj);
            if (!pc) continue;

            MethodInfo* mGetWorld = il2cpp_class_get_method_from_name(pc, OBF_METHOD_GET_VERTICES_WORLD, 1);
            if (!mGetWorld) continue;

            MethodInfo* gtm = il2cpp_class_get_method_from_name(ic, "get_transform", 0);
            if (!gtm) continue;
            Il2CppException* ex = nullptr;
            void* tr = il2cpp_runtime_invoke(gtm, item, nullptr, &ex);
            if (ex || !SafeObjCheck(tr)) continue;

            void* args[1] = { tr };
            ex = nullptr;
            Il2CppObject* arrObj = (Il2CppObject*)il2cpp_runtime_invoke(mGetWorld, polygonObj, args, &ex);
            if (ex || !arrObj) continue;

            int len = *(int*)((uintptr_t)arrObj + Layout::kArrayLength);
            if (len <= 0 || len > 1000) continue;

            float* data = (float*)((uintptr_t)arrObj + Layout::kArrayData);
            for (int i = 0; i < len; i++) {
                float wx = data[i*2 + 0];
                float wy = data[i*2 + 1];
                if (!std::isfinite(wy)) continue;

                float localY = WorldPointToLocalY(partHolderTransform, wx, wy);
                if (!std::isfinite(localY)) continue;
                if (localY < minY) minY = localY;
                if (localY > maxY) maxY = localY;
                found = true;
            }
        }
    }

    if (!found) return false;
    outBottomY = (float)minY;
    outTopY = (float)maxY;
    return true;
}

// 根据纵向坐标 y 落在哪两个分离面之间，返回级下标(0 = 最底部/先燃烧)。
static int FindLevelIndex(float y, const std::vector<float>& separatorsY) {
    int idx = 0;
    for (size_t i = 0; i < separatorsY.size(); i++) {
        if (y > separatorsY[i]) idx = (int)i + 1;
        else break;
    }
    return idx;
}

// 用零件底边 bottomY 判级：让跨在分离面附近的零件也尽量归到下方所属级。
static int FindLevelIndexBottom(float bottomY, const std::vector<float>& separatorsY) {
    int idx = 0;
    for (size_t i = 0; i < separatorsY.size(); i++) {
        if (bottomY >= separatorsY[i]) idx = (int)i + 1;
        else break;
    }
    return idx;
}

static void CollectEnginesFromPart(void* part, std::vector<void*>& outEngines) {
    if (!SafeObjCheck(part) || !s_f.p_modules) return;
    void* dict = nullptr;
    il2cpp_field_get_value(part, s_f.p_modules, &dict);
    if (!SafeObjCheck(dict)) return;

    for (auto& p : ReadDictionaryPairs(dict)) {
        std::string key = Il2CppStringToUtf8(p.key);
        // 1.7 除了 EngineModule，还加入了兼容 1.6 的旧版发动机类；
        // 模块键名可能带后缀。用字段校验代替死匹配类名。
        if (key.find(OBF_MODULE_KEY_ENGINE) == std::string::npos) continue;
        for (void* e : ReadCollection(p.value)) {
            if (!SafeObjCheck(e)) continue;
            EngineFields ef = GetEngineFields(e);
            if (ef.thrust && ef.isp) outEngines.push_back(e);
        }
    }
}

// 一个飞行级(级)的聚合信息。
// staticInitialMass = 该级点火时整枚火箭的质量 = 本级质量 + 上方所有级质量之和。
// 这是火箭方程里真正该用的 m0（不是“本级质量”）。燃料耗尽后 m1 = m0 - fuelMass。
struct LevelInfo {
    std::vector<void*> originalParts;
    std::vector<void*> engines;
    double totalMass = 0.0;
    double fuelMass = 0.0;
    double dryMass = 0.0;
    double staticInitialMass = 0.0;
};

// ────── 分级 Δv 主算法 ──────
// 步骤：
//   1. 收集所有带引擎零件的底边 Y，作为“级”的分界候选。
//   2. 收集所有分离器的接缝 Y，过滤/合并成真正的级分界(下方必须有引擎)。
//   3. 把每个零件按纵向位置分配到一个级，引擎跟随其零件所在级。
//   4. 没有引擎的级向上合并；剔除空级。
//   5. 统计每级总质量、燃料质量、干重。
//   6. 用 Rigidbody 实际质量对“零件质量求和”做整体比例重标定(修字段误差)。
//   7. 从最上级往下累加，得到每级点火时的整箭质量 staticInitialMass。
//   8. 逐级套火箭方程算 Δv / 燃烧时间 / 质量比，累加总 Δv。
// 返回 false 表示无法解析(字段缺失/无零件)。
static bool TryStagedCalculation(void* rocket, double& outTotalDV, double& outTotalBurnTime, int& outStages) {
    outTotalDV = 0; outTotalBurnTime = 0; outStages = 0;

    if (!SafeObjCheck(rocket)) return false;
    if (!s_f.rk_partHolder || !s_f.p_modules || !s_f.p_mass) return false;

    // 用 gchandle 钉住火箭，保证整段遍历期间对象不被 GC 回收。
    Il2CppGCHandle rocketHandle = il2cpp_gchandle_new((Il2CppObject*)rocket, true);

    void* partHolder = nullptr;
    il2cpp_field_get_value(rocket, s_f.rk_partHolder, &partHolder);
    if (!SafeObjCheck(partHolder)) { il2cpp_gchandle_free(rocketHandle); return false; }

    Il2CppClass* phc = il2cpp_object_get_class(partHolder);
    FieldInfo* partsListF = phc ? il2cpp_class_get_field_from_name(phc, OBF_FIELD_PARTS) : nullptr;
    if (!partsListF) { il2cpp_gchandle_free(rocketHandle); return false; }

    void* partsColl = nullptr;
    il2cpp_field_get_value(partHolder, partsListF, &partsColl);
    auto allParts = ReadCollection(partsColl);

    if (allParts.empty()) { il2cpp_gchandle_free(rocketHandle); return false; }

    void* phTransform = GetTransformFromMonoBehaviour(partHolder);

    // ---------- 1. 收集引擎Y（用零件底边，兼容助推器/不同直径发动机） ----------
    // 引擎位置取零件几何底边；得不到几何信息时退回零件中心 Y。
    // 排序后把相距 <1.0 的 Y 合并，避免同一层引擎因制造误差被拆成两级。
    std::vector<float> engineYs;
    for (void* p : allParts) {
        std::vector<void*> engs;
        CollectEnginesFromPart(p, engs);
        if (!engs.empty()) {
            float bottomY = 0.0f, topY = 0.0f;
            if (GetPartBottomTopY(p, phTransform, bottomY, topY)) engineYs.push_back(bottomY);
            else engineYs.push_back(GetPartLocalY(p));
        }
    }
    std::sort(engineYs.begin(), engineYs.end());
    engineYs.erase(std::unique(engineYs.begin(), engineYs.end(),
        [](float a, float b) { return std::fabs(a - b) < 1.0f; }), engineYs.end());

    // ---------- 2. 收集分离器分界 ----------
    // 每个分离器给一个接缝 Y；先按“分界下方必须有引擎”过滤(否则这个分离器
    // 没意义)，再把“相邻分界之间没有引擎”的合并，防止空级产生。
    // 最多保留 7 个分界 => 最多 8 级（g_flightData 的分级数组固定为 8）。
    std::unordered_map<void*, float> sepPartSeamY;
    std::vector<float> rawSepY;

    for (void* p : allParts) {
        if (!IsSeparatorPart(p)) continue;
        float seamY = 0.0f;
        if (!GetSeparatorSeamLocalY(p, phTransform, seamY)) seamY = GetPartLocalY(p);
        sepPartSeamY[p] = seamY;
        rawSepY.push_back(seamY);
    }
    std::sort(rawSepY.begin(), rawSepY.end());

    // 过滤：分界下方必须有引擎
    std::vector<float> filteredRaw;
    for (float y : rawSepY) {
        bool hasEngineBelow = false;
        for (float ey : engineYs) {
            if (ey < y) { hasEngineBelow = true; break; }
        }
        if (hasEngineBelow) filteredRaw.push_back(y);
    }

    // 合并：相邻分界之间无引擎则合并
    std::vector<float> separatorsY;
    for (size_t i = 0; i < filteredRaw.size(); i++) {
        float y = filteredRaw[i];
        if (separatorsY.empty()) {
            separatorsY.push_back(y);
        } else {
            float lastY = separatorsY.back();
            bool hasEngineBetween = false;
            for (float ey : engineYs) {
                if (ey > lastY && ey < y) { hasEngineBetween = true; break; }
            }
            if (hasEngineBetween) separatorsY.push_back(y);
        }
    }
    if (separatorsY.size() > 7) separatorsY.resize(7);

    // 1.7 的模块字典带有大量空占位键，rawSepY 可能来自普通油箱/发动机的中心，
    // 不能直接作为质量分界。保留上面得到的真实分级数量，但把每个分界对齐到
    // 下一层发动机的底边：发动机及其上方油箱属于新级，发动机下方的分离器和
    // 下一级油箱仍属于下面一级。这样不会把下面一级的一只油箱划给上面一级。
    size_t boundaryCount = 0;
    if (engineYs.size() > 1) {
        boundaryCount = std::min(separatorsY.size(), engineYs.size() - 1);
    }
    separatorsY.clear();
    for (size_t i = 1; i <= boundaryCount; i++) {
        separatorsY.push_back(engineYs[i]);
    }

    // ---------- 3. 分配零件到级 ----------
    // 所有零件统一按几何底边判级。不能再对“看起来像分离器”的零件改用中心 Y，
    // 因为占位键会让普通零件也走那条分支，造成油箱和分离器跨级。
    int numLevels = (int)separatorsY.size() + 1;
    std::vector<LevelInfo> levels(numLevels);
    std::set<void*> enginesUsed;

    for (void* p : allParts) {
        float bottomY = 0.0f, topY = 0.0f;
        int li;
        if (GetPartBottomTopY(p, phTransform, bottomY, topY)) {
            li = FindLevelIndexBottom(bottomY, separatorsY);
        } else {
            li = FindLevelIndexBottom(GetPartLocalY(p), separatorsY);
        }
        if (li < 0 || li >= numLevels) li = 0;
        levels[li].originalParts.push_back(p);

        std::vector<void*> engs;
        CollectEnginesFromPart(p, engs);
        for (void* e : engs) {
            if (enginesUsed.count(e)) continue;
            enginesUsed.insert(e);
            // ★ 引擎跟随所属零件所在级，避免不同高度/不同直径发动机被分错级
            levels[li].engines.push_back(e);
        }
    }

    // ---------- 4. 无引擎级向上合并 ----------
    // 没有引擎的级本身不能产生 Δv，把它的零件并入上一级(更靠上、后燃烧)。
    // 最顶级的零件若没引擎，则合并到下面最近的有引擎级。
    for (int i = 0; i < numLevels - 1; i++) {
        if (levels[i].engines.empty() && !levels[i].originalParts.empty()) {
            for (void* p : levels[i].originalParts) levels[i+1].originalParts.push_back(p);
            levels[i].originalParts.clear();
        }
    }
    if (levels[numLevels-1].engines.empty()) {
        for (int i = numLevels - 2; i >= 0; i--) {
            if (!levels[i].engines.empty()) {
                for (void* p : levels[numLevels-1].originalParts) levels[i].originalParts.push_back(p);
                levels[numLevels-1].originalParts.clear();
                break;
            }
        }
    }

    // ---------- 5. 剔除空级 ----------
    // 合并后可能留下零件被清空的级，直接丢掉，得到最终级序列。
    std::vector<LevelInfo> finalLevels;
    for (auto& lv : levels) {
        if (lv.originalParts.empty()) continue;
        finalLevels.push_back(lv);
    }
    if (finalLevels.empty()) { il2cpp_gchandle_free(rocketHandle); return false; }

    // ---------- 6. 每级质量 + 燃料 ----------
    // 该级总质量 = Σ 零件 mass；燃料 = Σ 各 ResourceModule 的可烧质量(见 ReadTankFuelMass)；
    // 干重 = 总质量 - 燃料(小于 0 时截断为 0，防御字段异常)。
    double computedTotalMass = 0;

    for (auto& info : finalLevels) {
        for (void* p : info.originalParts) {
            double partWetMass = s_f.p_mass ? ReadNumericRobust(p, s_f.p_mass) : 0;
            info.totalMass += partWetMass;
            computedTotalMass += partWetMass;

            void* dict = nullptr;
            il2cpp_field_get_value(p, s_f.p_modules, &dict);
            if (SafeObjCheck(dict)) {
                for (auto& pr : ReadDictionaryPairs(dict)) {
                    if (Il2CppStringToUtf8(pr.key) == "ResourceModule") {
                        for (void* tank : ReadCollection(pr.value)) {
                            info.fuelMass += ReadTankFuelMass(tank);
                        }
                    }
                }
            }
        }
        info.dryMass = info.totalMass - info.fuelMass;
        if (info.dryMass < 0) info.dryMass = 0;
    }

    // ---------- 7. 按 Rigidbody 质量重标定结构质量 ----------
    // 用 Rigidbody.get_mass 作为整箭总质量真值，只校准结构质量；
    // 燃料质量来自 ResourceModule 的实时 mass，必须保持原值。
    double rocketMass = (double)g_flightData.mass;
    if (rocketMass <= 0.01) rocketMass = computedTotalMass;

    // 只缩放“结构质量”，燃料质量保持物理值。旧算法把燃料也按整体比例缩放，
    // 一旦零件 mass 与 Rigidbody 质量口径不同（新零件/难度系数），燃料会被
    // 一起放大或缩小，Δv 就会随燃油量/难度出现巨大偏差。
    double sumFuel = 0.0;
    for (auto& info : finalLevels) sumFuel += info.fuelMass;

    // 判断 Part.mass 是湿重还是干重：
    //   湿重：ΣPart.mass ≈ Rigidbody 质量；结构 = ΣPart.mass - 燃料
    //   干重：ΣPart.mass + 燃料 ≈ Rigidbody 质量；结构 = ΣPart.mass
    double tol = std::max(0.5, rocketMass * 0.02);
    bool partMassIsDry = false;
    if (std::fabs(computedTotalMass - rocketMass) > tol &&
        std::fabs(computedTotalMass + sumFuel - rocketMass) <= tol) {
        partMassIsDry = true;
    }

    double sumStructure = 0.0;
    for (auto& info : finalLevels) {
        double structure = partMassIsDry ? info.totalMass : (info.totalMass - info.fuelMass);
        if (structure < 0.0) structure = 0.0;
        info.dryMass = structure;
        sumStructure += structure;
    }

    double targetStructure = rocketMass - sumFuel;
    if (targetStructure < 0.0) targetStructure = 0.0;
    double structureScale = 1.0;
    if (sumStructure > 1e-6 && targetStructure > 1e-6) {
        structureScale = targetStructure / sumStructure;
        if (!std::isfinite(structureScale) || structureScale <= 0.0) structureScale = 1.0;
    }
    for (auto& info : finalLevels) {
        info.dryMass *= structureScale;
        info.totalMass = info.dryMass + info.fuelMass;
    }

    // ---------- 8. staticInitialMass ----------
    // 从最上级(索引最大, 最后点火)向下累加：
    //   staticInitialMass[i] = 上方所有级质量 + 本级总质量 = 本级点火瞬间的整箭质量 m0
    // 这正是火箭方程需要的初始质量(下面级烧完后，上面级点火时火箭已经变轻)。
    double massAbove = 0;
    for (int i = (int)finalLevels.size() - 1; i >= 0; i--) {
        finalLevels[i].staticInitialMass = massAbove + finalLevels[i].totalMass;
        massAbove = finalLevels[i].staticInitialMass;
    }

    // ---------- 9. 逐级 DV ----------
    // 每级按 齐奥尔科夫斯基: Δv = 9.8·Isp_eq·ln(m0/m1)。
    // Isp_eq 用“流量加权”等效：多台不同 Isp 发动机并联时，
    //   总流量 = Σ(F_i / Isp_i)，等效 Isp = ΣF_i / 总流量。
    // m0 = staticInitialMass（绝对最后一级改用 Rigidbody 实测总质量，最准）。
    // m1 = m0 - 本级燃料质量。
    // 当前级是否还在大气层：只有当前级(index 0)的真空发动机不能点火，
    // 上面级以后会在真空中点火，仍要计入。
    bool vacuumNow = VacuumEnginesUsableNow();

    for (size_t i = 0; i < finalLevels.size(); i++) {
        auto& info = finalLevels[i];
        if (info.engines.empty()) continue;

        // 累加该级所有发动机的满推力 F 与流量 F/Isp。
        // F<=0 或 Isp<=0 的引擎(未配置/读取失败)不参与，避免污染等效 Isp。
        double stageThrust = 0, stageConsumption = 0;
        for (void* e : info.engines) {
            if (!SafeObjCheck(e) || !IsUnityObjAlive((Il2CppObject*)e)) continue;

            // 旧版发动机可能是不同的类，字段必须按实际类解析。
            EngineFields ef = GetEngineFields(e);

            // 1.7：真空发动机在低空无法点火，当前级里不能把它算进 Δv。
            if (i == 0 && !vacuumNow && EngineIsVacuum(e, ef)) continue;

            double t = ef.thrust ? ReadNumericRobust(e, ef.thrust) : 0;
            double isp = ReadEffectiveIsp(e, ef);

            // ★ 精度修复：ISP 读成浮点会有 289.9999，接近整数时 round
            // 游戏 Isp 基本都是整数秒，四舍五入可消除浮点误差，避免 Δv 抖动。
            if (std::isfinite(isp) && std::fabs(isp - std::round(isp)) < 0.01) {
                isp = std::round(isp);
            }

            if (t <= 0 || isp <= 0) continue;
            stageThrust += t;
            stageConsumption += t / isp;
        }

        // 无推力/无燃料的级：Δv 记 0，燃烧时间 0，质量比 1.0(跳过级约定)，
        // 级数仍然占位，保证 UI 里“第几级”与火箭真实级序对应。
        if (stageConsumption <= 1e-12 || info.fuelMass <= 0.001) {
            if (outStages < 8) {
                g_flightData.dvStageValues[outStages] = 0.0f;
                g_flightData.dvStageBurnTime[outStages] = 0.0f;
                g_flightData.dvStageMassRatio[outStages] = 1.0f;
            }
            outStages++;
            continue;
        }

        // 流量加权的等效比冲：Isp_eq = ΣF / Σ(F/Isp)。
        // 例：一台 300s/100tf + 一台 200s/50tf => (150)/(100/300+50/200) ≈ 257s。
        double stageIsp = stageThrust / stageConsumption;
        // m0 取该级点火瞬间的整箭质量；最底级(索引0)直接用实测总质量，最准。
        double stageInitialMass = info.staticInitialMass;
        if (i == 0) stageInitialMass = rocketMass;

        // m1 = m0 - 本级燃料质量。若算出 <=0(燃料字段异常)，给 5% 兜底防止 log 出错。
        double stageFinalMass = stageInitialMass - info.fuelMass;
        if (stageFinalMass <= 0) stageFinalMass = stageInitialMass * 0.05;

        // 齐奥尔科夫斯基火箭方程：Δv = 9.8 · Isp_eq · ln(m0/m1)  [m/s]
        // 燃烧时间 t = 燃料质量 / 总流量  [s]
        double dv = 9.8 * stageIsp * log(stageInitialMass / stageFinalMass);
        if (!std::isfinite(dv)) dv = 0;
        double burnTime = info.fuelMass / stageConsumption;

        // ★ 质量比 m0/m1：配合火箭方程，可从燃烧时间反解任意部分 Δv 所需的精确点火时长
        //   由 Δv = 9.8·Isp·ln(r) 可反推 r = e^(Δv/(9.8·Isp))，再结合流量求时间。
        //   r < 1 说明数据异常(燃料比总质量还大)，按 1.0 处理避免负数 log。
        float massRatio = (stageFinalMass > 1e-9)
                          ? (float)(stageInitialMass / stageFinalMass) : 1.0f;
        if (!std::isfinite(massRatio) || massRatio < 1.0f) massRatio = 1.0f;

        if (outStages < 8) {
            g_flightData.dvStageValues[outStages] = (float)dv;
            g_flightData.dvStageBurnTime[outStages] = (float)burnTime;
            g_flightData.dvStageMassRatio[outStages] = massRatio;
        }
        outTotalDV += dv;
        outTotalBurnTime += burnTime;
        outStages++;
    }

    il2cpp_gchandle_free(rocketHandle);
    return outStages > 0;
}

// ────── Δv 计算入口 ──────
// 先检查沙盒“无限燃料”：开启时 Δv 无意义，置 dvInfinite 并返回 -1。
// 否则调用分级算法，把总 Δv/燃烧时间/级数/质量写回 g_flightData。
// 返回总 Δv(m/s)，失败返回 -1；调用方(FlightTelemetry)通常忽略返回值。
static double DeltaV_Calculate_Impl(Il2CppObject* rocket) {
    InitDVFields();
    if (!s_f.inited) return -1.0;

    if (!SafeObjCheck(rocket)) {
        g_flightData.dvValid = false;
        return -1.0;
    }

    // 沙盒无限燃料开关：SandboxSettings.main.infiniteFuel。
    // 开启时“燃料永远烧不完”，火箭方程不适用，标记为无限并跳过计算。
    if (s_cls.sandbox && s_f.sb_main && s_f.sb_infinite) {
        void* sbMain = nullptr;
        il2cpp_field_static_get_value(s_f.sb_main, &sbMain);
        if (SafeObjCheck(sbMain)) {
            bool inf = false;
            il2cpp_field_get_value(sbMain, s_f.sb_infinite, &inf);
            if (inf) {
                g_flightData.dvInfinite = true;
                g_flightData.dvValid = false;
                return -1.0;
            }
        }
    }

    double rocketMass = (double)g_flightData.mass;
    double totalDV = 0, totalBurn = 0;
    int stages = 0;

    // 算不出来就标记无效(UI 显示“--”），避免沿用过期数值误导用户。
    bool ok = TryStagedCalculation(rocket, totalDV, totalBurn, stages);

    if (!ok) {
        g_flightData.dvValid = false;
        return -1.0;
    }

    // 写入结果。dvInitialMass/dvFinalMass 此处都填当前实测质量，
    // 真正的“分级初始/末端质量”在各 dvStageValues 里已隐含(质量比)。
    g_flightData.dvValid = true;
    g_flightData.dvInfinite = false;
    g_flightData.dvTotal = (float)totalDV;
    g_flightData.dvBurnTime = (float)totalBurn;
    g_flightData.dvInitialMass = (float)rocketMass;
    g_flightData.dvFinalMass = (float)rocketMass;
    g_flightData.dvStageCount = stages;

    return totalDV;
}

// 对外唯一入口（FlightTelemetry 前置声明并调用它）。
double DeltaV_Calculate(Il2CppObject* rocket) {
    return DeltaV_Calculate_Impl(rocket);
}