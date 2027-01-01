// ============================================================================
// PartOps.cpp —— 零件对象读写层
// ============================================================================
#include "PartOps.h"
#include "Variables.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "GCGuard.h"
#include <cmath>
#include <limits>
#include <cstring>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <mutex>
#include <vector>
#include <string>
#include <utility>
#include <unistd.h>

extern "C" void DobbyHook(void *address, void *replace, void **origin);
extern void ShowToast(const char* text, double seconds);
extern double GetCurrentTime();
extern bool IsUnityObjAlive(Il2CppObject* obj);

static std::mutex s_burn_handle_mutex;
static std::vector<Il2CppGCHandle> s_burn_gchandles;

static uintptr_t GetMethodPtr(const MethodInfo* m) {
    if (!m) return 0;
    return *(const uintptr_t*)m;
}

Il2CppClass* FindClassByNameAcrossAssemblies(const char* targetName) {
    if (!gameDomain || !targetName) return nullptr;
    size_t asmCount = 0;
    const Il2CppAssembly** asms = il2cpp_domain_get_assemblies(gameDomain, &asmCount);
    if (!asms) return nullptr;
    for (size_t a = 0; a < asmCount; a++) {
        Il2CppImage* img = il2cpp_assembly_get_image(asms[a]);
        if (!img) continue;
        size_t cc = il2cpp_image_get_class_count(img);
        for (size_t j = 0; j < cc; j++) {
            Il2CppClass* k = il2cpp_image_get_class(img, j);
            if (!k) continue;
            const char* n = il2cpp_class_get_name(k);
            if (n && strcmp(n, targetName) == 0) return k;
        }
    }
    return nullptr;
}

static Il2CppClass* s_cachedBuildStateClass = nullptr;

Il2CppClass* FindBuildStateClass() {
    if (s_cachedBuildStateClass) return s_cachedBuildStateClass;
    if (cachedBuildManagerClass) {
        s_cachedBuildStateClass = cachedBuildManagerClass;
        return s_cachedBuildStateClass;
    }
    Il2CppClass* k = FindClassByNameAcrossAssemblies(OBF_BuildState);
    if (k) s_cachedBuildStateClass = k;
    return k;
}

namespace {
struct LockKey {
    void* part; int wIdx;
    bool operator<(const LockKey& o) const {
        if (part != o.part) return (uintptr_t)part < (uintptr_t)o.part;
        return wIdx < o.wIdx;
    }
};
std::map<LockKey, double> g_locked_w;
std::mutex g_lock_mutex;
}

// ────── orientation 链解析 ──────
namespace {
struct OrientRefs {
    void* part = nullptr;
    Il2CppClass *pc = nullptr, *omc = nullptr, *olc = nullptr, *oc = nullptr;
    void *om = nullptr, *ol = nullptr, *orient = nullptr;
    FieldInfo *xf = nullptr, *yf = nullptr, *zf = nullptr, *vf = nullptr;
};

// 检查字段 offset 是否在合法范围：Il2CppObject 头 0x10 之后、0x200 之内。
// offset=0 说明泛型字段偏移没解析出来，读写会踩到对象头（klass 指针）。
static bool FieldOffsetOK(FieldInfo* f) {
    if (!f) return false;
    size_t off = il2cpp_field_get_offset ? il2cpp_field_get_offset(f) : 0;
    return off != 0 && off <= 0x200;
}

bool ResolveOrient(void* part, OrientRefs& r) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return false;
    r.part = part;
    r.pc = il2cpp_object_get_class(part);
    if (!r.pc) return false;

    auto of = FindFieldInHierarchy(r.pc, OBF_FIELD_ORIENTATION);
    if (!of) return false;
    il2cpp_field_get_value(part, of, &r.om);
    if (!r.om) return false;

    r.omc = il2cpp_object_get_class(r.om);
    if (!r.omc) return false;
    auto olf = il2cpp_class_get_field_from_name(r.omc, OBF_FIELD_ORIENTATION);
    if (!olf) return false;
    il2cpp_field_get_value(r.om, olf, &r.ol);
    if (!r.ol) return false;

    r.olc = il2cpp_object_get_class(r.ol);
    if (!r.olc) return false;

    auto parent = il2cpp_class_get_parent ? il2cpp_class_get_parent(r.olc) : nullptr;
    if (!parent) return false;

    r.vf = il2cpp_class_get_field_from_name(parent, OBF_FIELD_VALUE);
    if (!r.vf) return false;
    if (!FieldOffsetOK(r.vf)) return false;

    il2cpp_field_get_value(r.ol, r.vf, &r.orient);
    if (!r.orient) return false;

    r.oc = il2cpp_object_get_class(r.orient);
    if (!r.oc) return false;   // 悬空指针保护：r.orient 已被 GC 回收

    r.xf = il2cpp_class_get_field_from_name(r.oc, "x");
    r.yf = il2cpp_class_get_field_from_name(r.oc, "y");
    r.zf = il2cpp_class_get_field_from_name(r.oc, "z");
    if (!r.xf || !r.yf) return false;
    if (!FieldOffsetOK(r.xf)) return false;
    if (!FieldOffsetOK(r.yf)) return false;

    return true;
}

void ReadOrientXYZ(const OrientRefs& r, float& x, float& y, float& z) {
    x = 1.0f; y = 1.0f; z = 0.0f;
    if (r.xf) il2cpp_field_get_value(r.orient, r.xf, &x);
    if (r.yf) il2cpp_field_get_value(r.orient, r.yf, &y);
    if (r.zf) il2cpp_field_get_value(r.orient, r.zf, &z);

    if (!std::isfinite(x)) x = 1.0f;
    if (!std::isfinite(y)) y = 1.0f;
    if (!std::isfinite(z)) z = 0.0f;
}

void CallApplyOrientation(const OrientRefs& r) {
    if (!IsUnityObjAlive((Il2CppObject*)r.om)) return;
    MethodInfo* m = il2cpp_class_get_method_from_name(r.omc, OBF_METHOD_APPLY_ORIENTATION, 0);
    if (!m) return;
    if (GetMethodPtr(m) < 0x1000) return;
    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(m, r.om, nullptr, &ex);
}

float NormalizeAngle180(float a) {
    while (a > 180.0f) a -= 360.0f;
    while (a <= -180.0f) a += 360.0f;
    return a;
}
bool NearlyZero(float v) { return fabsf(v) < 0.001f; }

// in-place 修改现有 Orientation 对象的 x/y/z。
// il2cpp_field_set_value 写引用字段不走 GC write barrier，创建新对象会被回收。
// 直接改现有对象的 float 字段是值类型写入，无 GC 影响。
bool WriteOrientAndApply(OrientRefs& r, float x, float y, float z) {
    if (!r.ol || !r.olc || !r.oc || !r.vf) return false;
    if (!r.orient) return false;
    if (!IsUnityObjAlive((Il2CppObject*)r.orient)) return false;

    if (r.xf) il2cpp_field_set_value(r.orient, r.xf, &x);
    if (r.yf) il2cpp_field_set_value(r.orient, r.yf, &y);
    if (r.zf) il2cpp_field_set_value(r.orient, r.zf, &z);

    CallApplyOrientation(r);
    return true;
}
}

void ApplyScaleWrite(const std::string& name, double newValue) {
    if (!std::isfinite(newValue)) {
        ShowToast("无效的缩放值", 2.0);
        g_skip_refresh_once = true;
        return;
    }
    if (newValue <= 0.05 || newValue > 100.0) {
        ShowToast("缩放范围 0.05 ~ 100", 2.0);
        g_skip_refresh_once = true;
        return;
    }
    if (NearlyZero((float)newValue)) {
        ShowToast("缩放不能为 0", 2.0);
        g_skip_refresh_once = true;
        return;
    }

    OrientRefs r;
    if (!ResolveOrient(GetCurrentPartSafe(), r)) {
        g_skip_refresh_once = true;
        return;
    }
    float x, y, z;
    ReadOrientXYZ(r, x, y, z);
    if (name == "@scale_x") x = (float)newValue; else y = (float)newValue;

    if (!std::isfinite(x) || !std::isfinite(y) ||
        x <= 0.05f || x > 100.0f || y <= 0.05f || y > 100.0f) {
        ShowToast("缩放数据异常", 2.0);
        g_skip_refresh_once = true;
        return;
    }

    WriteOrientAndApply(r, x, y, z);
    g_skip_refresh_once = true;
}

void ApplyPosWrite(const std::string& name, double newValue) {
    void* part = GetCurrentPartSafe();
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return;
    MethodInfo* gtm = il2cpp_class_get_method_from_name(pc, "get_transform", 0);
    if (!gtm) return;
    void* tr = il2cpp_runtime_invoke(gtm, part, nullptr, nullptr);
    if (!tr || !IsUnityObjAlive((Il2CppObject*)tr)) return;
    Il2CppClass* tc = il2cpp_object_get_class(tr);
    if (!tc) return;
    bool useLocal = (g_pos_method == 2);
    const char* getter = useLocal ? "get_localPosition" : "get_position";
    const char* setter = useLocal ? "set_localPosition" : "set_position";
    MethodInfo* gm = il2cpp_class_get_method_from_name(tc, getter, 0);
    if (!gm) return;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(gm, tr, nullptr, nullptr);
    if (!boxed) return;
    Vector3* v = (Vector3*)il2cpp_object_unbox(boxed);
    if (!v) return;
    Vector3 cur = *v;
    if (name == "@pos_x") cur.x = (float)newValue;
    else if (name == "@pos_y") cur.y = (float)newValue;
    else return;
    MethodInfo* sm = il2cpp_class_get_method_from_name(tc, setter, 1);
    if (!sm) return;
    void* args[1] = { &cur };
    il2cpp_runtime_invoke(sm, tr, args, nullptr);
}

void ApplyRotWrite(const std::string& name, double newValue) {
    if (name != "@rot_z") return;
    if (!std::isfinite(newValue)) {
        ShowToast("无效的角度", 2.0);
        return;
    }

    OrientRefs r;
    if (!ResolveOrient(GetCurrentPartSafe(), r)) return;
    float x, y, z;
    ReadOrientXYZ(r, x, y, z);
    z = (float)newValue;
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
        ShowToast("角度数据异常", 2.0);
        return;
    }

    WriteOrientAndApply(r, x, y, z);
}

void* FindRuntimeVarInList(void* listObj, const char* targetName) {
    if (!listObj) return nullptr;
    Il2CppClass* lc = il2cpp_object_get_class(listObj);
    if (!lc) return nullptr;

    FieldInfo* szf = il2cpp_class_get_field_from_name(lc, "_size");
    FieldInfo* itf = il2cpp_class_get_field_from_name(lc, "_items");
    if (!szf || !itf) return nullptr;

    int size = 0;
    il2cpp_field_get_value(listObj, szf, &size);
    if (size <= 0 || size > 100) return nullptr;

    void* items = nullptr;
    il2cpp_field_get_value(listObj, itf, &items);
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
        if (!ns || Il2CppStringToUtf8(ns) != targetName) continue;

        FieldInfo* rf = il2cpp_class_get_field_from_name(sc, OBF_FIELD_RUNTIME_VAR);
        if (!rf) return nullptr;

        void* ro = nullptr;
        il2cpp_field_get_value(saveObj, rf, &ro);
        return ro;
    }
    return nullptr;
}

void* GetSavesListFromPart(void* part, const char* moduleField, const char* listField) {
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return nullptr;

    FieldInfo* vmf = il2cpp_class_get_field_from_name(pc, moduleField);
    if (!vmf) return nullptr;

    void* vmi = nullptr;
    il2cpp_field_get_value(part, vmf, &vmi);
    if (!vmi) return nullptr;

    Il2CppClass* vmc = il2cpp_object_get_class(vmi);
    if (!vmc) return nullptr;

    FieldInfo* dvf = il2cpp_class_get_field_from_name(vmc, listField);
    if (!dvf) return nullptr;

    void* dvi = nullptr;
    il2cpp_field_get_value(vmi, dvf, &dvi);
    if (!dvi) return nullptr;

    Il2CppClass* dvc = il2cpp_object_get_class(dvi);
    if (!dvc) return nullptr;

    FieldInfo* sf = il2cpp_class_get_field_from_name(dvc, OBF_FIELD_SAVES);
    if (!sf) return nullptr;

    void* listObj = nullptr;
    il2cpp_field_get_value(dvi, sf, &listObj);
    return listObj;
}

void* FindRuntimeInPartByName(void* part, const char* targetName) {
    if (!part || !targetName || !IsUnityObjAlive((Il2CppObject*)part)) return nullptr;
    void* listObj = GetSavesListFromPart(part, "variablesModule", "doubleVariables");
    return FindRuntimeVarInList(listObj, targetName);
}

void* FindWidthRuntimeRobust(void* part, int wIdx) {
    void* rt = FindWidthRuntimeByPart(part, wIdx);
    if (rt) return rt;
    if (part == GetCurrentPartSafe()) return GetWidthWByIndex(wIdx);
    return nullptr;
}

void WriteWidthOriginal(double newValue) {
    void* part = GetCurrentPartSafe();
    if (!part) return;

    void* p = FindWidthRuntimeRobust(part, 0);
    if (p) {
        double cur = 0;
        if (SafeReadDouble(p, &cur) && fabs(cur - newValue) < 0.0001) return;
    }

    ClearLocksOfPart(part);

    bool viaList = false;
    static const char* widthNames[] = { "width_original", "width_a", "width_b", "width" };
    for (const char* n : widthNames)
        if (SetPartDoubleVar(part, n, newValue)) viaList = true;
    if (viaList) return;

    auto apply_val = [&](int idx) {
        if (void* ptr = FindWidthRuntimeRobust(part, idx)) WriteFieldOnly(ptr, newValue);
    };

    apply_val(0); apply_val(1); apply_val(2);

    if (void* pw = FindRuntimeInPartByName(part, "width")) {
        WriteFieldOnly(pw, newValue);
    }
}

void WriteHeight(double newValue) {
    void* part = GetCurrentPartSafe();
    if (!part) return;

    void* hp = FindRuntimeInPartByName(part, "height");
    if (!hp) hp = FindVarPtr("height");
    if (hp) {
        double cur = 0;
        if (SafeReadDouble(hp, &cur) && fabs(cur - newValue) < 0.0001) return;
    }

    if (SetPartDoubleVar(part, "height", newValue)) return;
    if (hp) SafeWriteDouble(hp, newValue);
}

void WriteSingleVar(const std::string& name, double newValue) {
    void* part = GetCurrentPartSafe();
    if (part && SetPartDoubleVar(part, name.c_str(), newValue)) return;
    if (void* p = FindVarPtr(name)) SafeWriteDouble(p, newValue);
}

float ReadPartTemperature(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return 0.0f;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return 0.0f;
    FieldInfo* f = FindFieldInHierarchy(pc, OBF_FIELD_TEMPERATURE);
    if (!f) return 0.0f;
    float v = 0.0f;
    il2cpp_field_get_value(part, f, &v);
    return v;
}

void ApplyTempWrite(const std::string& name, double newValue) {
    (void)newValue;
    void* part = GetCurrentPartSafe();
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    if (!pc) return;
    bool isNaN = (name == "@temp_nan");
    bool isInf = (name == "@temp_inf");
    if (!isNaN && !isInf) return;
    float fv = isNaN ? std::numeric_limits<float>::quiet_NaN() : -std::numeric_limits<float>::infinity();
    double dv = isNaN ? std::numeric_limits<double>::quiet_NaN() : -std::numeric_limits<double>::infinity();
    int wroteCount = 0;
    FieldInfo* tempField = FindFieldInHierarchy(pc, OBF_FIELD_TEMPERATURE);
    if (tempField) {
        il2cpp_field_set_value(part, tempField, &fv);
        float rv = 0;
        il2cpp_field_get_value(part, tempField, &rv);
        g_current_temp = rv;
        wroteCount++;
    }
    for (const char* n : { OBF_FIELD_TEMPERATURE, "t" })
        if (SetPartDoubleVar(part, n, dv)) wroteCount++;

    std::vector<void*> tempVars;
    {
        std::lock_guard<std::mutex> lk(g_varMutex);
        for (auto& v : g_partVariables) {
            if ((v.name == OBF_FIELD_TEMPERATURE || v.name == "t") && v.runtimeVarPtr)
                tempVars.push_back(v.runtimeVarPtr);
        }
    }
    if (wroteCount == 0) {
        for (void* p : tempVars) {
            WriteFieldOnly(p, dv);
            wroteCount++;
        }
    }
    {
        std::lock_guard<std::mutex> lk(g_varMutex);
        for (auto& v : g_partVariables)
            if (v.name == OBF_FIELD_TEMPERATURE || v.name == "t") v.value = dv;
    }
    if (wroteCount == 0) { ShowToast("此零件没有温度字段", 2.0); return; }
    g_skip_refresh_once = true;
}

void ApplyBoolWrite(const std::string& varName, bool val) {
    bool written = false;

    if (void* part = GetCurrentPartSafe())
        written = SetPartBoolVar(part, varName.c_str(), val);

    if (!written) {
        void* ptr = nullptr;
        {
            std::lock_guard<std::mutex> lk(g_varMutex);
            for (auto& b : g_boolVariables) {
                if (b.name == varName && b.runtimeVarPtr) { ptr = b.runtimeVarPtr; break; }
            }
        }
        if (!ptr || !IsUnityObjAlive((Il2CppObject*)ptr)) return;
        written = SafeWriteBool(ptr, val);
    }
    if (!written) return;

    {
        std::lock_guard<std::mutex> lk(g_varMutex);
        for (auto& b : g_boolVariables) {
            if (b.name == varName) { b.value = val; break; }
        }
    }
    {
        std::lock_guard<std::mutex> lk(g_bool_override_mutex);
        g_bool_override_until[varName] = GetCurrentTime() + 2.0;
    }
}

void* GetWidthWByIndex(int idx) {
    static const char* names[] = { "width_original", "width_a", "width_b" };
    if (idx < 0 || idx > 2) return nullptr;
    std::lock_guard<std::mutex> lk(g_varMutex);
    for (auto& v : g_partVariables) {
        if (v.name == names[idx]) return v.runtimeVarPtr;
    }
    return nullptr;
}

void* FindWidthRuntimeByPart(void* part, int wIdx) {
    if (!part || wIdx < 0 || wIdx > 2) return nullptr;
    void* listObj = GetSavesListFromPart(part, "variablesModule", "doubleVariables");
    static const char* names[] = { "width_original", "width_a", "width_b" };
    return FindRuntimeVarInList(listObj, names[wIdx]);
}

void LockWidthOfPart(void* part, int wIdx, double value) {
    if (!part || wIdx < 0) return;
    std::lock_guard<std::mutex> lk(g_lock_mutex);
    g_locked_w[LockKey{part, wIdx}] = value;
}

void ClearLocksOfPart(void* part) {
    std::lock_guard<std::mutex> lk(g_lock_mutex);
    for (auto it = g_locked_w.begin(); it != g_locked_w.end(); ) {
        if (it->first.part == part) it = g_locked_w.erase(it);
        else ++it;
    }
}

void ClearAllLocks() {
    std::lock_guard<std::mutex> lk(g_lock_mutex);
    g_locked_w.clear();
}

bool CheckAndRelockWidthsOfPart(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return false;
    bool needRefresh = false;
    std::lock_guard<std::mutex> lk(g_lock_mutex);
    for (auto& kv : g_locked_w) {
        if (kv.first.part != part) continue;
        void* rt = FindWidthRuntimeByPart(part, kv.first.wIdx);
        if (!rt) continue;
        double cur = 0;
        if (!SafeReadDouble(rt, &cur)) continue;
        if (fabs(cur - kv.second) > 0.001) {
            SafeWriteDouble(rt, kv.second);
            needRefresh = true;
        }
    }
    return needRefresh;
}

namespace {
typedef void (*PartCallback)(void* part);
void ForEachPartInGridImpl(void* partGrid, PartCallback fn) {
    if (!partGrid || !fn) return;
    Il2CppClass* gc = il2cpp_object_get_class(partGrid);
    if (!gc) return;
    FieldInfo* phf = il2cpp_class_get_field_from_name(gc, OBF_FIELD_PARTS_HOLDER);
    if (!phf) return;
    void* ph = nullptr;
    il2cpp_field_get_value(partGrid, phf, &ph);
    if (!ph) return;
    Il2CppClass* phc = il2cpp_object_get_class(ph);
    if (!phc) return;
    MethodInfo* gam = il2cpp_class_get_method_from_name(phc, OBF_METHOD_GET_ARRAY, 0);
    if (!gam) return;
    void* arrObj = il2cpp_runtime_invoke(gam, ph, nullptr, nullptr);
    if (!arrObj) return;
    int len = *(int*)((uintptr_t)arrObj + Layout::kArrayLength);
    if (len <= 0 || len > 200) return;
    void** data = (void**)((uintptr_t)arrObj + Layout::kArrayData);
    for (int i = 0; i < len; i++) {
        if (data[i] && IsUnityObjAlive((Il2CppObject*)data[i])) fn(data[i]);
    }
}

void AutoLockSinglePart(void* part) {
    if (!part) return;
    FixWidthSinglePart(part);

    void* pa = FindWidthRuntimeByPart(part, 1);
    void* pb = FindWidthRuntimeByPart(part, 2);
    if (!pa && !pb) return;

    double av = 0, bv = 0;
    if (pa) SafeReadDouble(pa, &av);
    if (pb) SafeReadDouble(pb, &bv);

    if (pa && pb && fabs(av - bv) > 0.001) {
        std::lock_guard<std::mutex> lk(g_lock_mutex);
        g_locked_w[LockKey{part, 1}] = av;
        g_locked_w[LockKey{part, 2}] = bv;
    }
}

void CB_Relock(void* p)   { CheckAndRelockWidthsOfPart(p); }
void CB_AutoLock(void* p) { AutoLockSinglePart(p); }
}

void RestoreLocksOfGrid(void* partGrid)  { ForEachPartInGridImpl(partGrid, CB_Relock); }
void AutoLockIfTrapezoid(void* partGrid) { ForEachPartInGridImpl(partGrid, CB_AutoLock); }
void InitNewPartsWidth(void* partGrid)   { }

void FixWidthSinglePart(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return;
    void* po = FindWidthRuntimeByPart(part, 0);
    if (!po) return;

    bool changed = false;
    double ov = 0;
    if (!SafeReadDouble(po, &ov)) return;

    void* pa = FindWidthRuntimeByPart(part, 1);
    void* pb = FindWidthRuntimeByPart(part, 2);
    if (pa && pb) {
        double av = 0, bv = 0;
        if (SafeReadDouble(pa, &av) && SafeReadDouble(pb, &bv)) {
            if (fabs(av - 1.0) < 0.001 && fabs(bv - 1.0) < 0.001 && fabs(ov - 1.0) > 0.001) {
                SafeWriteDouble(pa, ov);
                SafeWriteDouble(pb, ov);
                changed = true;
            } else if (fabs(av - bv) < 0.001 && fabs(av - ov) > 0.001) {
                SafeWriteDouble(po, av);
                changed = true;
            }
        }
    }

    if (void* pw = FindRuntimeInPartByName(part, "width")) {
        double wv = 0;
        if (SafeReadDouble(pw, &wv) && fabs(wv - 1.0) < 0.001 && fabs(ov - 1.0) > 0.001) {
            SafeWriteDouble(pw, ov);
            changed = true;
        }
    }

    if (changed) DoRefresh(part, il2cpp_object_get_class(part), false);
}

void FixWidthsForGrid(void* partGrid) {
    ForEachPartInGridImpl(partGrid, FixWidthSinglePart);
}

void WriteSingleWidth(int wIdx, const char* tag, double newValue) {
    if (void* part = GetCurrentPartSafe()) {
        if (tag && SetPartDoubleVar(part, tag, newValue)) {
            LockWidthOfPart(part, wIdx, newValue);
            return;
        }
        if (void* rt = FindWidthRuntimeRobust(part, wIdx)) {
            SafeWriteDouble(rt, newValue);
            LockWidthOfPart(part, wIdx, newValue);
        }
    }
}

void DoRefresh(void* part, Il2CppClass* pc, bool includeInitialize) {
    if (!part || !pc || !IsUnityObjAlive((Il2CppObject*)part)) return;
    if (MethodInfo* m1 = il2cpp_class_get_method_from_name(pc, OBF_METHOD_REGENERATE_MESH, 0))
        il2cpp_runtime_invoke(m1, part, nullptr, nullptr);
    if (!includeInitialize) return;
    if (MethodInfo* m2 = il2cpp_class_get_method_from_name(pc, OBF_METHOD_INITIALIZE_PART, 0))
        il2cpp_runtime_invoke(m2, part, nullptr, nullptr);
}

namespace {
bool ReadViaMethod(void* tr, Il2CppClass* tc, const char* methodName, int methodKind) {
    if (!tr || !tc || !IsUnityObjAlive((Il2CppObject*)tr)) return false;
    MethodInfo* m = il2cpp_class_get_method_from_name(tc, methodName, 0);
    if (!m) return false;
    Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m, tr, nullptr, nullptr);
    if (!boxed) return false;
    Vector3* v = (Vector3*)il2cpp_object_unbox(boxed);
    if (!v) return false;
    g_pos_x = v->x; g_pos_y = v->y; g_pos_z = v->z;
    g_pos_method = methodKind;
    return true;
}
}

bool TryReadPartPos(void* part, Il2CppClass* pc, void* tr, Il2CppClass* tc) {
    (void)part; (void)pc;
    if (!tr || !tc) return false;
    if (ReadViaMethod(tr, tc, "get_position", 1)) return true;
    if (ReadViaMethod(tr, tc, "get_localPosition", 2)) return true;
    FieldInfo* pf = il2cpp_class_get_field_from_name(tc, "m_LocalPosition");
    if (!pf) return false;
    Vector3 v = { 0, 0, 0 };
    il2cpp_field_get_value(tr, pf, &v);
    g_pos_x = v.x; g_pos_y = v.y; g_pos_z = v.z;
    g_pos_method = 2;
    return true;
}

bool TryReadPartOrientation(void* part, Il2CppClass* pc) {
    (void)pc;
    OrientRefs r;
    if (!ResolveOrient(part, r)) return false;
    float x, y, z;
    ReadOrientXYZ(r, x, y, z);
    g_scale_x = x; g_scale_y = y; g_scale_z = 1.0f;
    g_rot_z = NormalizeAngle180(z);
    return true;
}

void TryInstallSplitHook() {}
void FragmentMainThreadTick() {}

void QueueFragmentWrite(const std::string& value) {
    std::lock_guard<std::mutex> lk(g_fragment_write_mutex);
    g_pending_fragment_writes.push_back(value);
    g_has_pending_fragment_writes = true;
}

void ProcessPendingFragmentWrites() {
    std::lock_guard<std::mutex> lk(g_fragment_write_mutex);
    g_pending_fragment_writes.clear();
    g_has_pending_fragment_writes = false;
}

namespace {
Il2CppClass* FindBurnSaveClassCached() {
    static Il2CppClass* cached = nullptr;
    if (cached) return cached;
    return cached = FindClassByNameAcrossAssemblies(OBF_BurnSave);
}

void SetBurnFloat(void* obj, Il2CppClass* c, const char* name, float v) {
    FieldInfo* f = il2cpp_class_get_field_from_name(c, name);
    if (f && il2cpp_field_get_offset) {
        size_t off = il2cpp_field_get_offset(f);
        if (off > 0 && off <= 0x100) memcpy((char*)obj + off, &v, sizeof(float));
    }
}

void SetBurnString(void* obj, Il2CppClass* c, const char* name, const char* value) {
    FieldInfo* f = il2cpp_class_get_field_from_name(c, name);
    if (f && il2cpp_field_get_offset) {
        size_t off = il2cpp_field_get_offset(f);
        if (off > 0 && off <= 0x100) {
            if (Il2CppString* s = il2cpp_string_new(value)) {
                LocalGcRoot pin(s);
                *(Il2CppString**)((char*)obj + off) = s;
            }
        }
    }
}

void* NewBurnSave() {
    Il2CppClass* c = FindBurnSaveClassCached();
    if (!c) return nullptr;
    Il2CppObject* obj = il2cpp_object_new(c);
    if (!obj) return nullptr;
    LocalGcRoot pin(obj);
    if (MethodInfo* ctor = il2cpp_class_get_method_from_name(c, ".ctor", 0))
        il2cpp_runtime_invoke(ctor, obj, nullptr, nullptr);
    SetBurnFloat(obj, c, "angle",     g_burn_angle);
    SetBurnFloat(obj, c, "intensity", g_burn_intensity);
    SetBurnFloat(obj, c, "x",         g_burn_x);
    SetBurnString(obj, c, "top", "");
    SetBurnString(obj, c, "bottom", "");
    return obj;
}
}

bool ApplyBurnsToPartSave(void* partSave) {
    if (!partSave || !IsUnityObjAlive((Il2CppObject*)partSave)) return false;
    if (void* burnSave = NewBurnSave()) {
        {
            std::lock_guard<std::mutex> lk(s_burn_handle_mutex);
            s_burn_gchandles.push_back(il2cpp_gchandle_new((Il2CppObject*)burnSave, true));
        }
        *(void**)((uintptr_t)partSave + Layout::kPartSaveBurns) = burnSave;
    }
    return true;
}

void RemoveBurnsFromPartSave(void* partSave) {
    if (partSave && IsUnityObjAlive((Il2CppObject*)partSave)) {
        *(void**)((uintptr_t)partSave + Layout::kPartSaveBurns) = nullptr;
    }
}

void ApplyBurnParamsToPart(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return;
    Il2CppClass* pc = il2cpp_object_get_class(part);
    FieldInfo* bmf = il2cpp_class_get_field_from_name(pc, OBF_FIELD_BURN_MARK);
    if (!bmf) { ShowToast("此零件没有 burnMark 字段", 2.0); return; }

    void* bm = nullptr;
    il2cpp_field_get_value(part, bmf, &bm);
    if (!bm) { ShowToast("请先添加烧痕", 2.5); return; }
    if (!IsUnityObjAlive((Il2CppObject*)bm)) return;

    Il2CppClass* bmc = il2cpp_object_get_class(bm);
    FieldInfo* bf = il2cpp_class_get_field_from_name(bmc, OBF_FIELD_BURN);
    if (!bf) { ShowToast("BurnMark.burn 字段不存在", 2.0); return; }

    void* burn = nullptr;
    il2cpp_field_get_value(bm, bf, &burn);
    if (!burn) { ShowToast("burn 对象为空", 2.5); return; }
    if (!IsUnityObjAlive((Il2CppObject*)burn)) return;

    Il2CppClass* bc = il2cpp_object_get_class(burn);
    auto set_val = [&](const char* fieldName, float val) {
        if (FieldInfo* f = il2cpp_class_get_field_from_name(bc, fieldName))
            il2cpp_field_set_value(burn, f, &val);
    };

    set_val("angle", g_burn_angle);
    set_val("intensity", g_burn_intensity);
    set_val("x", g_burn_x);

    MethodInfo* apply = il2cpp_class_get_method_from_name(bmc, OBF_METHOD_APPLY_EVERYTHING, 0);
    if (!apply) { ShowToast("刷新失败", 2.0); return; }

    Il2CppException* ex = nullptr;
    il2cpp_runtime_invoke(apply, bm, nullptr, &ex);
    if (ex) ShowToast("刷新失败", 2.0);
}

namespace {
std::mutex g_main_write_mutex;
std::vector<std::pair<std::string, double>> g_main_writes;
bool g_main_writes_pending = false;
}

void QueueMainWrite(const std::string& name, double value) {
    std::lock_guard<std::mutex> lk(g_main_write_mutex);
    g_main_writes.emplace_back(name, value);
    g_main_writes_pending = true;
}

void DrainMainWrites() {
    bool stringsPending = false;
    {
        std::lock_guard<std::mutex> lk(g_string_write_mutex);
        stringsPending = g_has_pending_string_writes;
    }

    std::vector<std::pair<std::string, double>> jobs;
    {
        std::lock_guard<std::mutex> lk(g_main_write_mutex);
        if (!stringsPending && !g_main_writes_pending) return;
        jobs.swap(g_main_writes);
        g_main_writes_pending = false;
    }

    if (stringsPending) ProcessPendingStringWrites();

    bool textureSkip = g_texture_write_skip_refresh;
    g_texture_write_skip_refresh = false;

    void* part = GetCurrentPartSafe();
    g_skip_refresh_once = false;
    for (auto& kv : jobs) {
        ApplyWriteWithDependencies(kv.first, kv.second);
    }

    if (!textureSkip && (stringsPending || !g_skip_refresh_once) &&
        part && IsUnityObjAlive((Il2CppObject*)part)) {
        DoRefresh(part, il2cpp_object_get_class(part), false);
    }
    g_skip_refresh_once = false;
}

void ApplyWriteWithDependencies(const std::string& name, double newValue) {
    if (name.size() > 2 && name[0] == 'b' && name[1] == ':') {
        ApplyBoolWrite(name.substr(2), newValue != 0.0);
        return;
    }

    if (!name.empty() && name[0] == '@') {
        if (name == "@scale_x" || name == "@scale_y")   { ApplyScaleWrite(name, newValue); return; }
        if (name == "@pos_x"   || name == "@pos_y")     { ApplyPosWrite(name, newValue);   return; }
        if (name == "@rot_z")                           { ApplyRotWrite(name, newValue);   return; }
        if (name == "@temp_nan" || name == "@temp_inf") { ApplyTempWrite(name, newValue);  return; }

        if (name == "@burn_intensity")                  { g_burn_intensity.store((float)newValue); g_pending_burn_apply = true; return; }
        if (name == "@burn_angle")                      { g_burn_angle.store((float)newValue);     g_pending_burn_apply = true; return; }
        if (name == "@burn_x")                          { g_burn_x.store((float)newValue);         g_pending_burn_apply = true; return; }

        if (name == "@burn_params") {
            ApplyBurnParamsToPart(GetCurrentPartSafe());
            g_skip_refresh_once = true;
            return;
        }
        if (name == "@refresh_mesh")                    { g_skip_refresh_once = false; return; }
        return;
    }

    if (name == "width_original" || name == "w") { WriteWidthOriginal(newValue); return; }
    if (name == "width_a") { WriteSingleWidth(1, "width_a", newValue); return; }
    if (name == "width_b") { WriteSingleWidth(2, "width_b", newValue); return; }
    if (name == "height")  { WriteHeight(newValue); return; }
    WriteSingleVar(name, newValue);
}

void ForceAlignWidthsSinglePart(void* part) {
    if (!part || !IsUnityObjAlive((Il2CppObject*)part)) return;
    void* po = FindWidthRuntimeByPart(part, 0);
    if (!po) return;
    double ov = 0;
    if (!SafeReadDouble(po, &ov)) return;

    void* pa = FindWidthRuntimeByPart(part, 1);
    void* pb = FindWidthRuntimeByPart(part, 2);
    bool changed = false;
    if (pa) {
        double av = 0;
        if (SafeReadDouble(pa, &av) && fabs(av - ov) > 0.001) {
            SafeWriteDouble(pa, ov);
            changed = true;
        }
    }
    if (pb) {
        double bv = 0;
        if (SafeReadDouble(pb, &bv) && fabs(bv - ov) > 0.001) {
            SafeWriteDouble(pb, ov);
            changed = true;
        }
    }
    if (changed) {
        DoRefresh(part, il2cpp_object_get_class(part), false);
    }
}

void ForceAlignWidthsForGrid(void* partGrid) {
    ForEachPartInGridImpl(partGrid, ForceAlignWidthsSinglePart);
}