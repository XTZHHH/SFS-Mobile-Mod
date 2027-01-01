// =============================================================================
// OrbitDataAccess.cpp —— 只读轨道数据访问层
// -----------------------------------------------------------------------------
// 数据来源全部按 1.7 手机版 dump 的真实字段读取（Orbit.cs / Location.cs /
// Trajectory.cs / OSUWCFIWBKVSSZXT.cs）：
//   Rocket.location (Location) -> time / planet / position / velocity
//   Location.planet (Planet)   -> codeName / mass(μ) / SOI / parentBody
//   MapNavigation.target       -> 选中的星体对象
//   星体对象上的 Planet 字段   -> 目标天体
//   Planet.orbit (Orbit)       -> 目标天体绕母星的轨道根数
//   Orbit 的 sma/ecc/arg/meanMotion/...  -> 本地开普勒求解任意时刻位置
//
// 为什么不再依赖 MapNavigation.window：
//   window 只在原版地图打开并每帧调用 DrawNavigation() 时才有值，
//   而且它只是“当前预测”的快照；用 Orbit 根数本地求相位，任何时刻都能算。
//
// 本层只读：不写任何游戏字段，不做任何控制。
// =============================================================================
#include "Common.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "Il2CppUtils.h"
#include "OrbitDataAccess.h"
#include <algorithm>
#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <utility>
#include <vector>

extern bool IsUnityObjAlive(Il2CppObject* obj);

namespace {
constexpr double kPi = 3.14159265358979323846;

std::mutex s_snapshotMutex;
OrbitDataSnapshot s_snapshot;
bool s_inited = false;
uint64_t s_serial = 0;
uint64_t s_lastProbeKey = 0;
// 目标卫星在菜单里直接选择：g_transfer_target_name 非空时完全忽略地图选中，
// 也不再走“最大卫星”兜底。空字符串 = 跟随地图选中 / 自动兜底。

Il2CppClass* s_rocketCls = nullptr;
Il2CppClass* s_mapCls = nullptr;
Il2CppClass* s_mapNavCls = nullptr;
Il2CppClass* s_orbitCls = nullptr;      // 明文类名 "Orbit"
FieldInfo* f_rk_location = nullptr;
FieldInfo* f_rk_trajectory = nullptr;
MethodInfo* m_rk_getTrajectory = nullptr;
FieldInfo* f_map_navigation = nullptr;
FieldInfo* f_mapNav_window = nullptr;
FieldInfo* f_mapNav_target = nullptr;

Il2CppClass* s_locCls = nullptr;
FieldInfo* f_loc_velocity = nullptr;
FieldInfo* f_loc_position = nullptr;
FieldInfo* f_loc_time = nullptr;
FieldInfo* f_loc_planet = nullptr;

Il2CppClass* s_planetCls = nullptr;
FieldInfo* f_planet_codeName = nullptr;
FieldInfo* f_planet_mass = nullptr;
FieldInfo* f_planet_soi = nullptr;
FieldInfo* f_planet_data = nullptr;
FieldInfo* f_planet_parent = nullptr;
FieldInfo* f_planet_orbit = nullptr;
FieldInfo* f_planet_trajectory = nullptr;
FieldInfo* f_planet_satellites = nullptr;
Il2CppClass* s_planetDataCls = nullptr;
Il2CppClass* s_planetBasicsCls = nullptr;
FieldInfo* f_planetData_basics = nullptr;
FieldInfo* f_planetBasics_radius = nullptr;

Il2CppClass* s_orbitBoundCls = nullptr;
FieldInfo* f_o_sma = nullptr;
FieldInfo* f_o_ecc = nullptr;
FieldInfo* f_o_slr = nullptr;
FieldInfo* f_o_arg = nullptr;
FieldInfo* f_o_meanMotion = nullptr;
FieldInfo* f_o_period = nullptr;
FieldInfo* f_o_direction = nullptr;
FieldInfo* f_o_passageTime = nullptr;
FieldInfo* f_o_startTime = nullptr;
FieldInfo* f_o_endTime = nullptr;
FieldInfo* f_o_pathType = nullptr;
FieldInfo* f_o_planet = nullptr;
FieldInfo* f_o_nextPlanet = nullptr;
FieldInfo* f_traj_paths = nullptr;
Il2CppClass* s_trajPathsCls = nullptr;

struct LocationView {
    OrbitVec2View position{};
    OrbitVec2View velocity{};
    double time = 0.0;
    void* planet = nullptr;
    bool hasPosition = false;
    bool hasVelocity = false;
    bool hasTime = false;
};

struct PlanetInfo {
    double mass = 0.0;
    double soi = 0.0;
    double radius = 0.0;
    void* parent = nullptr;
    char name[64]{};
};

MethodInfo* FindMethodInHierarchy(Il2CppClass* cls, const char* name, int args) {
    for (Il2CppClass* k = cls; k; k = il2cpp_class_get_parent(k)) {
        MethodInfo* m = il2cpp_class_get_method_from_name(k, name, args);
        if (m) return m;
    }
    return nullptr;
}

bool AliveObject(void* p) {
    return p && IsSafePtr(p) && IsUnityObjAlive((Il2CppObject*)p);
}

// 在类层级里找“类型正好是 typeCls”的实例字段。用于绕开字段改名：
// MapPlanet.planet、Planet.orbit 都可能改名，但类型（Planet/Orbit）不会变。
FieldInfo* FindFieldByTypeClass(Il2CppClass* cls, Il2CppClass* typeCls) {
    if (!cls || !typeCls) return nullptr;
    for (Il2CppClass* k = cls; k; k = il2cpp_class_get_parent(k)) {
        void* iter = nullptr;
        FieldInfo* f = nullptr;
        while ((f = il2cpp_class_get_fields(k, &iter))) {
            if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;
            const Il2CppType* t = il2cpp_field_get_type(f);
            if (!t) continue;
            if (il2cpp_class_from_il2cpp_type(t) == typeCls) return f;
        }
    }
    return nullptr;
}

void BindLocation(Il2CppClass* cls) {
    if (!cls || cls == s_locCls) return;
    s_locCls = cls;
    f_loc_velocity = FindFieldInHierarchy(cls, OBF_FIELD_VELOCITY);
    f_loc_position = FindFieldInHierarchy(cls, OBF_FIELD_POSITION);
    f_loc_time = FindFieldInHierarchy(cls, OBF_FIELD_TIME);
    f_loc_planet = FindFieldInHierarchy(cls, OBF_FIELD_PLANET);
}

bool ReadLocation(void* loc, LocationView& out, Il2CppClass* knownCls = nullptr) {
    if (!loc || !IsSafePtr(loc)) return false;
    Il2CppClass* cls = knownCls ? knownCls : il2cpp_object_get_class(loc);
    if (!cls) return false;
    BindLocation(cls);
    if (f_loc_position) {
        il2cpp_field_get_value(loc, f_loc_position, &out.position);
        out.hasPosition = std::isfinite(out.position.x) && std::isfinite(out.position.y);
    }
    if (f_loc_velocity) {
        il2cpp_field_get_value(loc, f_loc_velocity, &out.velocity);
        out.hasVelocity = std::isfinite(out.velocity.x) && std::isfinite(out.velocity.y);
    }
    if (f_loc_time) {
        il2cpp_field_get_value(loc, f_loc_time, &out.time);
        out.hasTime = std::isfinite(out.time) && out.time > 0.0;
    }
    if (f_loc_planet) il2cpp_field_get_value(loc, f_loc_planet, &out.planet);
    return out.hasPosition || out.hasVelocity || out.hasTime;
}

void* UnwrapLocation(void* wrapped) {
    if (!AliveObject(wrapped)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(wrapped);
    MethodInfo* getValue = FindMethodInHierarchy(cls, OBF_METHOD_GET_VALUE, 0);
    if (getValue) {
        Il2CppException* ex = nullptr;
        Il2CppObject* value = (Il2CppObject*)il2cpp_runtime_invoke(getValue, wrapped, nullptr, &ex);
        if (!ex && value && IsSafePtr(value)) return value;
    }
    return wrapped;
}

void BindPlanet(Il2CppClass* cls) {
    if (!cls) return;
    if (cls != s_planetCls) {
        s_planetCls = cls;
        f_planet_codeName = FindFieldInHierarchy(cls, OBF_FIELD_CODE_NAME);
        f_planet_mass = FindFieldInHierarchy(cls, OBF_FIELD_MASS);
        f_planet_soi = FindFieldInHierarchy(cls, OBF_FIELD_SOI);
        f_planet_data = FindFieldInHierarchy(cls, OBF_FIELD_DATA);
        f_planet_parent = FindFieldInHierarchy(cls, OBF_FIELD_PARENT_BODY);
        f_planet_orbit = FindFieldInHierarchy(cls, OBF_FIELD_PLANET_ORBIT);
        f_planet_trajectory = FindFieldInHierarchy(cls, OBF_FIELD_PLANET_TRAJECTORY);
        f_planet_satellites = FindFieldInHierarchy(cls, OBF_FIELD_SATELLITES);
    }
    // satellites 若改名：找“元素类型是 Planet 的数组字段”
    if (!f_planet_satellites) {
        for (Il2CppClass* k = cls; k && !f_planet_satellites; k = il2cpp_class_get_parent(k)) {
            void* iter = nullptr;
            FieldInfo* f = nullptr;
            while ((f = il2cpp_class_get_fields(k, &iter))) {
                if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;
                const Il2CppType* t = il2cpp_field_get_type(f);
                if (!t) continue;
                Il2CppClass* fc = il2cpp_class_from_il2cpp_type(t);
                if (!fc) continue;
                const char* cn = il2cpp_class_get_name(fc);
                if (cn && std::strstr(cn, "[]") && il2cpp_class_get_element_class(fc) == s_planetCls) {
                    f_planet_satellites = f;
                    break;
                }
            }
        }
    }
    // Planet.orbit 若改名，用“字段类型 == Orbit”兜底（Orbit 类名未混淆）
    if (!f_planet_orbit && s_orbitCls) f_planet_orbit = FindFieldByTypeClass(cls, s_orbitCls);
    if (!f_planet_trajectory) {
        Il2CppClass* trajCls = FindClassByNameAcrossAssemblies(OBF_Type_Trajectory);
        if (trajCls) f_planet_trajectory = FindFieldByTypeClass(cls, trajCls);
    }
}

bool ReadPlanetInfo(void* planet, PlanetInfo& out) {
    if (!AliveObject(planet)) return false;
    Il2CppClass* cls = il2cpp_object_get_class(planet);
    if (!cls) return false;
    BindPlanet(cls);
    if (f_planet_codeName) {
        Il2CppString* str = nullptr;
        il2cpp_field_get_value(planet, f_planet_codeName, &str);
        if (str) {
            std::string utf8 = Il2CppStringToUtf8(str);
            snprintf(out.name, sizeof(out.name), "%s", utf8.c_str());
        }
    }
    if (f_planet_mass) il2cpp_field_get_value(planet, f_planet_mass, &out.mass);
    if (f_planet_soi) il2cpp_field_get_value(planet, f_planet_soi, &out.soi);
    // 近月点高度需要月球真实半径。与 FlightTelemetry 相同，沿
    // Planet.data -> PlanetData.basics -> Basics.radius 读取，避免写死游戏参数。
    void* data = nullptr;
    if (f_planet_data) il2cpp_field_get_value(planet, f_planet_data, &data);
    if (AliveObject(data)) {
        Il2CppClass* dataCls = il2cpp_object_get_class(data);
        if (dataCls != s_planetDataCls) {
            s_planetDataCls = dataCls;
            f_planetData_basics = FindFieldInHierarchy(dataCls, OBF_FIELD_BASICS);
        }
        void* basics = nullptr;
        if (f_planetData_basics) il2cpp_field_get_value(data, f_planetData_basics, &basics);
        if (AliveObject(basics)) {
            Il2CppClass* basicsCls = il2cpp_object_get_class(basics);
            if (basicsCls != s_planetBasicsCls) {
                s_planetBasicsCls = basicsCls;
                f_planetBasics_radius = FindFieldInHierarchy(basicsCls, OBF_FIELD_RADIUS);
            }
            if (f_planetBasics_radius) {
                il2cpp_field_get_value(basics, f_planetBasics_radius, &out.radius);
            }
        }
    }
    if (f_planet_parent) il2cpp_field_get_value(planet, f_planet_parent, &out.parent);
    return out.name[0] != 0;
}

// ── Orbit 根数读取 ────────────────────────────────────────────
void BindOrbitElements(Il2CppClass* cls) {
    if (!cls || cls == s_orbitBoundCls) return;
    s_orbitBoundCls = cls;
    f_o_sma = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_SMA);
    f_o_ecc = FindFieldInHierarchy(cls, OBF_FIELD_ECC);
    f_o_slr = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_SLR);
    f_o_arg = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_ARG);
    f_o_meanMotion = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_MEAN_MOTION);
    f_o_period = FindFieldInHierarchy(cls, OBF_FIELD_PERIOD);
    f_o_direction = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_DIRECTION);
    f_o_passageTime = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_PASSAGE_TIME);
    f_o_startTime = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_START_TIME);
    f_o_endTime = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_END_TIME);
    f_o_pathType = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_PATH_TYPE);
    f_o_planet = FindFieldAny(cls, {OBF_FIELD_ORBIT_PLANET, OBF_FIELD_PLANET});
    f_o_nextPlanet = FindFieldInHierarchy(cls, OBF_FIELD_ORBIT_NEXT_PLANET);
}

bool EvalOrbitPosition(const OrbitElementsView& o, double t, OrbitVec2View& out);

bool ReadOrbitElements(void* orbit, OrbitElementsView& out, double parentMu = 0.0) {
    if (!AliveObject(orbit)) return false;
    Il2CppClass* cls = il2cpp_object_get_class(orbit);
    BindOrbitElements(cls);
    if (!f_o_sma) return false;

    il2cpp_field_get_value(orbit, f_o_sma, &out.sma);
    if (f_o_ecc) il2cpp_field_get_value(orbit, f_o_ecc, &out.ecc);
    if (f_o_slr) il2cpp_field_get_value(orbit, f_o_slr, &out.slr);
    if (f_o_arg) il2cpp_field_get_value(orbit, f_o_arg, &out.arg);
    if (f_o_meanMotion) il2cpp_field_get_value(orbit, f_o_meanMotion, &out.meanMotion);
    if (f_o_period) il2cpp_field_get_value(orbit, f_o_period, &out.period);
    if (f_o_direction) il2cpp_field_get_value(orbit, f_o_direction, &out.direction);
    out.rawDirection = (out.direction == 0) ? 1 : out.direction;
    if (f_o_passageTime) il2cpp_field_get_value(orbit, f_o_passageTime, &out.periapsisPassageTime);
    if (f_o_startTime) il2cpp_field_get_value(orbit, f_o_startTime, &out.orbitStartTime);
    if (f_o_endTime) il2cpp_field_get_value(orbit, f_o_endTime, &out.orbitEndTime);
    if (f_o_pathType) il2cpp_field_get_value(orbit, f_o_pathType, &out.pathType);

    // 部分天体轨道可能没算 meanMotion：用周期或 μ 反推。
    if (!(out.meanMotion > 0.0) && std::isfinite(out.meanMotion)) {
        if (out.period > 0.0) out.meanMotion = 2.0 * kPi / out.period;
        else if (parentMu > 0.0 && out.sma > 0.0) {
            out.meanMotion = std::sqrt(parentMu / (out.sma * out.sma * out.sma));
        }
    }
    out.valid = std::isfinite(out.sma) && out.sma > 0.0 &&
                std::isfinite(out.ecc) && out.ecc >= 0.0 && out.ecc < 1.0 &&
                std::isfinite(out.meanMotion) && out.meanMotion > 0.0 &&
                std::isfinite(out.periapsisPassageTime);
    if (out.direction == 0) out.direction = 1;
    // direction 字段在手机版的符号约定和预期可能相反（实机读到月球为 -1）。
    // 这里不信任符号，直接按根数采样两个时刻的位置，用叉积确定它在世界坐标里的
    // 真实转向（+1 逆时针 / -1 顺时针）。相位求解时会再按飞船手性镜像。
    if (out.valid) {
        OrbitElementsView probe = out;
        OrbitVec2View a{}, b{};
        if (EvalOrbitPosition(probe, 0.0, a) && EvalOrbitPosition(probe, 10.0, b)) {
            double cross = a.x * b.y - a.y * b.x;
            out.direction = (cross >= 0.0) ? 1 : -1;
        }
    }
    return out.valid;
}

// 开普勒方程 M = E - e·sinE，牛顿迭代。
bool SolveKepler(double M, double e, double& E) {
    double m = std::fmod(M + kPi, 2.0 * kPi);
    if (m < 0.0) m += 2.0 * kPi;
    m -= kPi;
    E = (e < 0.8) ? m : m + e * std::sin(m);
    for (int i = 0; i < 12; i++) {
        double f = E - e * std::sin(E) - m;
        double fp = 1.0 - e * std::cos(E);
        if (std::fabs(fp) < 1e-12) break;
        double d = f / fp;
        E -= d;
        if (std::fabs(d) < 1e-12) break;
    }
    return std::isfinite(E);
}

// 由轨道根数求 t 时刻相对母星的位置（开普勒解析解）。
bool EvalOrbitPosition(const OrbitElementsView& o, double t, OrbitVec2View& out) {
    if (!o.valid) return false;
    double M = o.meanMotion * (t - o.periapsisPassageTime) * (double)o.direction;
    double E = 0.0;
    if (!SolveKepler(M, o.ecc, E)) return false;
    double cosE = std::cos(E), sinE = std::sin(E);
    double x = o.sma * (cosE - o.ecc);
    double y = o.sma * std::sqrt(std::max(0.0, 1.0 - o.ecc * o.ecc)) * sinE;
    double ca = std::cos(o.arg), sa = std::sin(o.arg);
    out.x = ca * x - sa * y;
    out.y = sa * x + ca * y;
    return std::isfinite(out.x) && std::isfinite(out.y);
}

void* GetPaths(void* trajectory) {
    if (!AliveObject(trajectory)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(trajectory);
    if (cls != s_trajPathsCls) {
        s_trajPathsCls = cls;
        f_traj_paths = FindFieldInHierarchy(cls, OBF_FIELD_PATHS);
        if (!f_traj_paths) f_traj_paths = FindFieldAny(cls, {OBF_FIELD_PATHS_PLAIN, OBF_FIELD_PATHS});
    }
    void* paths = nullptr;
    if (f_traj_paths) il2cpp_field_get_value(trajectory, f_traj_paths, &paths);
    return paths;
}

void* GetObjectTrajectory(void* object, bool rocket) {
    if (!AliveObject(object)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(object);
    FieldInfo* f = rocket ? f_rk_trajectory
                          : FindFieldAny(cls, {OBF_FIELD_TARGET_TRAJECTORY, OBF_FIELD_TRAJECTORY});
    void* trajectory = nullptr;
    if (f) il2cpp_field_get_value(object, f, &trajectory);
    if (AliveObject(trajectory)) return trajectory;

    MethodInfo* m = rocket ? m_rk_getTrajectory : FindMethodInHierarchy(cls, OBF_METHOD_GET_TRAJECTORY_PROP, 0);
    if (!m && rocket) m = FindMethodInHierarchy(cls, OBF_METHOD_GET_TRAJECTORY_PROP, 0);
    if (m) {
        Il2CppException* ex = nullptr;
        trajectory = il2cpp_runtime_invoke(m, object, nullptr, &ex);
        if (ex) trajectory = nullptr;
    }
    return AliveObject(trajectory) ? trajectory : nullptr;
}

// ── 地图 UI 预测轨迹（MapPlayer.Trajectory）────────────────────────────
// MapManager.DrawTrajectories() 绘制的是
//   PlayerController.main.player.Value.mapPlayer.Trajectory
// 而不是 Rocket.trajectory。实测物理(1x)状态下 Rocket.trajectory 常为空，
// 地图预测却一直存在，所以闭环必须读这一份。
Il2CppClass* s_pcMapCls = nullptr;
Il2CppClass* s_playerMapCls = nullptr;
Il2CppClass* s_mapPlayerBaseCls = nullptr;
Il2CppClass* s_selectableCls = nullptr;
FieldInfo* f_pcMap_main = nullptr;
FieldInfo* f_pcMap_player = nullptr;
FieldInfo* f_player_mapPlayer = nullptr;
FieldInfo* f_selectable_mapObjects = nullptr;
MethodInfo* m_mapPlayer_trajectory = nullptr;
bool s_mapChainBound = false;

// 把 Obs<T> / Local<T> 之类的包装对象解成真正的 T。
// 先试 get_Value()，再退回到常见字段名，最后原样返回。
void* UnwrapValueObject(void* wrapper) {
    if (!AliveObject(wrapper)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(wrapper);
    if (!cls) return wrapper;
    if (s_mapPlayerBaseCls && il2cpp_class_is_assignable_from &&
        il2cpp_class_is_assignable_from(s_mapPlayerBaseCls, cls)) {
        return wrapper;   // 本身已是 MapPlayer，不拆
    }
    MethodInfo* getValue = FindMethodInHierarchy(cls, OBF_METHOD_GET_VALUE, 0);
    if (getValue) {
        Il2CppException* ex = nullptr;
        Il2CppObject* value = (Il2CppObject*)il2cpp_runtime_invoke(getValue, wrapper, nullptr, &ex);
        if (!ex && value && IsSafePtr(value)) return value;
    }
    FieldInfo* f = FindFieldAny(cls, {OBF_FIELD_VALUE, OBF_FIELD_LOCAL_VALUE,
                                     OBF_FIELD_VALUE_CAP, OBF_FIELD_VALUE_LOWER});
    if (f) {
        const Il2CppType* t = il2cpp_field_get_type(f);
        Il2CppClass* fc = t ? il2cpp_class_from_il2cpp_type(t) : nullptr;
        if (fc && il2cpp_class_is_valuetype && !il2cpp_class_is_valuetype(fc)) {
            void* v = nullptr;
            il2cpp_field_get_value(wrapper, f, &v);
            if (AliveObject(v)) return v;
        }
    }
    return wrapper;
}

void BindMapPlayerChain() {
    if (s_mapChainBound) return;
    s_mapChainBound = true;
    s_pcMapCls = FindClassByNameAcrossAssemblies(OBF_PlayerController);
    if (s_pcMapCls) {
        f_pcMap_main = FindFieldInHierarchy(s_pcMapCls, OBF_FIELD_MAIN);
        f_pcMap_player = FindFieldInHierarchy(s_pcMapCls, OBF_FIELD_PLAYER);
    }
    s_mapPlayerBaseCls = FindClassByNameAcrossAssemblies(OBF_MapPlayer);
    s_playerMapCls = FindClassByNameAcrossAssemblies(OBF_Player);
    s_selectableCls = FindClassByNameAcrossAssemblies(OBF_SelectableObject);
    if (!s_selectableCls) s_selectableCls = FindClassByNameAcrossAssemblies(OBF_Type_SelectableObjectPlain);
    if (s_mapPlayerBaseCls) {
        m_mapPlayer_trajectory = FindMethodInHierarchy(s_mapPlayerBaseCls,
                                                      OBF_MapPlayer_Trajectory, 0);
        if (!m_mapPlayer_trajectory) {
            m_mapPlayer_trajectory = FindMethodInHierarchy(s_mapPlayerBaseCls, OBF_METHOD_GET_TRAJECTORY_PROP, 0);
        }
    }
    // Player.mapPlayer 若被改名：按“字段类型可赋值给 MapPlayer 基类”兜底。
    if (!f_player_mapPlayer && s_playerMapCls && s_mapPlayerBaseCls &&
        il2cpp_class_is_assignable_from) {
        for (Il2CppClass* k = s_playerMapCls; k; k = il2cpp_class_get_parent(k)) {
            void* iter = nullptr;
            FieldInfo* f = nullptr;
            while ((f = il2cpp_class_get_fields(k, &iter))) {
                if (il2cpp_field_get_flags(f) & Layout::kFieldFlagStatic) continue;
                const Il2CppType* t = il2cpp_field_get_type(f);
                if (!t) continue;
                Il2CppClass* fc = il2cpp_class_from_il2cpp_type(t);
                if (fc && il2cpp_class_is_assignable_from(s_mapPlayerBaseCls, fc)) {
                    f_player_mapPlayer = f;
                    break;
                }
            }
            if (f_player_mapPlayer) break;
        }
    }
    if (!f_selectable_mapObjects && s_selectableCls) {
        f_selectable_mapObjects = il2cpp_class_get_field_from_name(s_selectableCls, OBF_FIELD_MAP_OBJECTS);
    }
}

// 按“返回类型类名”找无参方法。MapPlayer 的 Trajectory 属性若被改名，
// 这是最后一个不依赖名字的兜底。
MethodInfo* FindMethodReturningType(Il2CppClass* cls, const char* typeName) {
    if (!cls || !il2cpp_method_get_return_type || !il2cpp_class_from_il2cpp_type) return nullptr;
    for (Il2CppClass* k = cls; k; k = il2cpp_class_get_parent(k)) {
        void* iter = nullptr;
        const MethodInfo* m = nullptr;
        while ((m = il2cpp_class_get_methods(k, &iter))) {
            if (il2cpp_method_get_param_count(m) != 0) continue;
            const Il2CppType* rt = il2cpp_method_get_return_type(m);
            Il2CppClass* rc = rt ? il2cpp_class_from_il2cpp_type(rt) : nullptr;
            const char* n = rc ? il2cpp_class_get_name(rc) : nullptr;
            if (n && std::strcmp(n, typeName) == 0) return (MethodInfo*)m;
        }
    }
    return nullptr;
}

// 调用 MapPlayer.Trajectory（虚属性）。
// 关键：LCNMNCDLDBA 在基类上是 abstract，直接 invoke 抽象方法指针会是空的，
// 必须先经 il2cpp_object_get_virtual_method 拿到子类实现。
void* InvokeMapPlayerTrajectory(void* mapPlayer) {
    if (!AliveObject(mapPlayer)) return nullptr;
    Il2CppClass* instCls = il2cpp_object_get_class(mapPlayer);
    MethodInfo* m = nullptr;
    if (instCls) {
        m = il2cpp_class_get_method_from_name(instCls, OBF_MapPlayer_Trajectory, 0);
    }
    if (!m) m = m_mapPlayer_trajectory;
    if (!m) m = FindMethodReturningType(instCls, OBF_Type_Trajectory);
    if (!m) return nullptr;
    if (il2cpp_object_get_virtual_method) {
        MethodInfo* v = il2cpp_object_get_virtual_method((Il2CppObject*)mapPlayer, m);
        if (v) m = v;
    }
    Il2CppException* ex = nullptr;
    void* traj = il2cpp_runtime_invoke(m, mapPlayer, nullptr, &ex);
    if (ex || !AliveObject(traj)) return nullptr;
    return traj;
}

// SelectableObject.mapObjects 里的 MapPlayer：正常只有玩家一个。
void* FindMapPlayerFromObjects() {
    if (!f_selectable_mapObjects || !s_mapPlayerBaseCls) return nullptr;
    void* arr = nullptr;
    il2cpp_field_static_get_value(f_selectable_mapObjects, &arr);
    if (!arr || !IsSafePtr(arr)) return nullptr;
    for (void* obj : ReadCollection(arr)) {
        if (!AliveObject(obj)) continue;
        Il2CppClass* cls = il2cpp_object_get_class(obj);
        if (!cls) continue;
        if (!il2cpp_class_is_assignable_from ||
            !il2cpp_class_is_assignable_from(s_mapPlayerBaseCls, cls)) {
            continue;
        }
        return obj;
    }
    return nullptr;
}

void* GetMapPlayerObject() {
    BindMapPlayerChain();
    if (f_pcMap_main && f_pcMap_player) {
        void* pc = nullptr;
        il2cpp_field_static_get_value(f_pcMap_main, &pc);
        if (AliveObject(pc)) {
            void* wrap = nullptr;
            il2cpp_field_get_value(pc, f_pcMap_player, &wrap);
            void* player = UnwrapValueObject(wrap);
            if (AliveObject(player) && f_player_mapPlayer) {
                void* mapPlayer = nullptr;
                il2cpp_field_get_value(player, f_player_mapPlayer, &mapPlayer);
                if (AliveObject(mapPlayer)) return mapPlayer;
            }
        }
    }
    return FindMapPlayerFromObjects();
}

void* GetMapPlayerTrajectory() {
    void* mapPlayer = GetMapPlayerObject();
    return mapPlayer ? InvokeMapPlayerTrajectory(mapPlayer) : nullptr;
}

// 一次性诊断：把玩家→地图→Trajectory→paths 每一步都打出来。
// 只在前几次读不到时输出，避免刷屏，但足够定位是“取不到对象”还是“paths 为空”。
void LogMapChainDiagnostic() {
    static int s_diagCount = 0;
    if (s_diagCount >= 3) return;
    s_diagCount++;
    BindMapPlayerChain();
    const char* pcClsName = s_pcMapCls ? il2cpp_class_get_name(s_pcMapCls) : "null";
    void* pc = nullptr;
    if (f_pcMap_main) il2cpp_field_static_get_value(f_pcMap_main, &pc);
    void* wrap = nullptr;
    if (AliveObject(pc) && f_pcMap_player) il2cpp_field_get_value(pc, f_pcMap_player, &wrap);
    void* player = UnwrapValueObject(wrap);
    const char* playerClsName = AliveObject(player)
        ? il2cpp_class_get_name(il2cpp_object_get_class(player)) : "null";
    void* mapPlayer = GetMapPlayerObject();
    const char* mpClsName = AliveObject(mapPlayer)
        ? il2cpp_class_get_name(il2cpp_object_get_class(mapPlayer)) : "null";
    void* traj = mapPlayer ? InvokeMapPlayerTrajectory(mapPlayer) : nullptr;
    const char* trajClsName = AliveObject(traj)
        ? il2cpp_class_get_name(il2cpp_object_get_class(traj)) : "null";
    int pathCount = -1;
    if (AliveObject(traj)) {
        void* paths = GetPaths(traj);
        if (paths) pathCount = (int)ReadCollection(paths).size();
    }
    AddDebugLog("[OrbitPrediction] 链路 PC=%s main=%d playerField=%d player=%s mapPlayerField=%d mapPlayer=%s trajGetter=%d traj=%s paths=%d",
                pcClsName, f_pcMap_main ? 1 : 0, f_pcMap_player ? 1 : 0, playerClsName,
                f_player_mapPlayer ? 1 : 0, mpClsName, m_mapPlayer_trajectory ? 1 : 0,
                trajClsName, pathCount);
}

void* PrimaryOrbit(void* trajectory, int& pathCount) {
    pathCount = 0;
    void* paths = GetPaths(trajectory);
    if (!paths) return nullptr;
    std::vector<void*> items = ReadCollection(paths);
    pathCount = (int)std::min<size_t>(items.size(), 64);
    return items.empty() ? nullptr : items[0];
}

// 目标天体（MapPlanet）上的 Planet 字段：先按名字，再按“类型 == Planet”兜底。
FieldInfo* FindPlanetFieldOn(Il2CppClass* cls) {
    FieldInfo* f = FindFieldInHierarchy(cls, OBF_FIELD_MAP_PLANET);
    if (f) return f;
    if (s_planetCls) return FindFieldByTypeClass(cls, s_planetCls);
    return nullptr;
}

// 目标天体绕母星的轨道：优先 Planet.orbit，其次 Planet.trajectory.paths[0]。
void* FindPlanetOrbit(void* planet) {
    if (!AliveObject(planet)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(planet);
    BindPlanet(cls);
    void* orbit = nullptr;
    if (f_planet_orbit) il2cpp_field_get_value(planet, f_planet_orbit, &orbit);
    if (AliveObject(orbit)) return orbit;

    if (f_planet_trajectory) {
        void* traj = nullptr;
        il2cpp_field_get_value(planet, f_planet_trajectory, &traj);
        void* paths = GetPaths(traj);
        if (paths) {
            std::vector<void*> items = ReadCollection(paths);
            if (!items.empty() && AliveObject(items[0])) return items[0];
        }
    }
    return nullptr;
}

void ReadWindow(OrbitDataSnapshot& out) {
    if (!f_map_navigation || !f_mapNav_window) return;
    void* nav = nullptr;
    il2cpp_field_static_get_value(f_map_navigation, &nav);
    if (!AliveObject(nav)) return;
    uint8_t raw[32]{};
    il2cpp_field_get_value(nav, f_mapNav_window, raw);
    bool hasFuture = *(bool*)(raw + Layout::kWindowHasFuture);
    void* future = *(void**)(raw + Layout::kWindowLocation);
    if (!hasFuture || !AliveObject(future)) return;
    LocationView loc;
    if (ReadLocation(future, loc) && loc.hasTime) {
        out.departureTime = loc.time;
        out.windowValid = true;
    }
}

bool NameIsMoon(const char* name);

// 收集当前天体的卫星，按半径降序排列（下标稳定，供手动切换与兜底共用）。
// 只看 satellites 数组：parent 字段可能为 null，也可能指向另一个 Planet 实例。
size_t CollectSatellites(const OrbitDataSnapshot& out,
                         std::vector<std::pair<void*, PlanetInfo>>& list) {
    list.clear();
    if (!AliveObject(out.currentPlanet)) return 0;
    Il2CppClass* cls = il2cpp_object_get_class(out.currentPlanet);
    BindPlanet(cls);
    if (!f_planet_satellites) return 0;
    void* arr = nullptr;
    il2cpp_field_get_value(out.currentPlanet, f_planet_satellites, &arr);
    if (!arr || !IsSafePtr(arr)) return 0;
    for (void* sat : ReadArray(arr)) {
        if (!AliveObject(sat)) continue;
        PlanetInfo info;
        if (!ReadPlanetInfo(sat, info)) continue;
        list.emplace_back(sat, info);
    }
    std::sort(list.begin(), list.end(),
              [](const std::pair<void*, PlanetInfo>& a,
                 const std::pair<void*, PlanetInfo>& b) {
                  return a.second.radius > b.second.radius;
              });
    return list.size();
}

// 判断某天体是否是“当前所在天体”的卫星。
// 先比指针，再比 parent 的 codeName，最后看它是否出现在 satellites 数组里——
// 游戏里同一个行星可能有多个 Planet 实例，parent 也可能为 null，单比指针会漏。
bool IsSatelliteOfCurrent(const OrbitDataSnapshot& out, void* body, const PlanetInfo& info) {
    if (!out.currentPlanet || !body) return false;
    if (body == out.currentPlanet) return false;
    if (info.parent) {
        if (info.parent == out.currentPlanet) return true;
        if (out.currentBody[0]) {
            PlanetInfo pinfo;
            if (ReadPlanetInfo(info.parent, pinfo) &&
                std::strcmp(pinfo.name, out.currentBody) == 0) return true;
        }
    }
    std::vector<std::pair<void*, PlanetInfo>> list;
    if (CollectSatellites(out, list) == 0) return false;
    for (auto& e : list) {
        if (e.first == body) return true;
        if (out.currentBody[0] && std::strcmp(e.second.name, info.name) == 0) return true;
    }
    return false;
}

bool NameIsMoon(const char* name) {
    if (!name || !name[0]) return false;
    const char* k = OBF_BODY_MOON_LOWER;
    size_t n = std::strlen(name);
    for (size_t i = 0; i + 4 <= n; i++) {
        bool same = true;
        for (size_t j = 0; j < 4; j++) {
            char c = name[i + j];
            if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
            if (c != k[j]) { same = false; break; }
        }
        if (same) return true;
    }
    return false;
}

// 没有可用的地图选中时的目标选择：手动指定的下标优先，否则取半径最大的一颗
// （地球只有月球，行为与以前完全一致）。这样火星→火卫、木星→木卫等都能用，
// 也可以在面板里明确指定去哪颗卫星。
void DetectSatelliteFallback(OrbitDataSnapshot& out) {
    // 地图已经选中了当前天体的卫星就直接用，不要再被“最大卫星”覆盖。
    if (out.targetValid) return;

    std::vector<std::pair<void*, PlanetInfo>> list;
    if (CollectSatellites(out, list) == 0) return;
    // 菜单里指定了卫星名就按名字找；找不到（换了个行星）才退回最大卫星。
    int idx = 0;
    if (g_transfer_target_name[0]) {
        int found = -1;
        for (size_t i = 0; i < list.size(); i++) {
            if (std::strcmp(list[i].second.name, g_transfer_target_name) == 0) {
                found = (int)i;
                break;
            }
        }
        if (found >= 0) {
            idx = found;
        } else {
            static double s_lastMissLog = 0.0;
            if (out.time - s_lastMissLog > 30.0) {
                s_lastMissLog = out.time;
                AddDebugLog("[OrbitProbe] 菜单目标 %s 不是 %s 的卫星，改用最大卫星 %s",
                            g_transfer_target_name, out.currentBody, list[0].second.name);
            }
        }
    }
    void* best = list[idx].first;
    PlanetInfo bestInfo = list[idx].second;

    out.targetValid = true;
    out.targetPlanet = best;
    out.targetParent = bestInfo.parent;
    out.targetSOI = bestInfo.soi;
    out.targetMu = bestInfo.mass;
    out.targetRadius = bestInfo.radius;
    snprintf(out.targetBody, sizeof(out.targetBody), "%s", bestInfo.name);

    void* orbit = FindPlanetOrbit(best);
    if (!orbit) return;
    OrbitElementsView e;
    if (!ReadOrbitElements(orbit, e, out.currentMu)) return;
    out.targetElements = e;
    OrbitVec2View p{};
    double r = e.sma;
    double at = out.windowValid ? out.departureTime : out.time;
    if (EvalOrbitPosition(e, at, p)) {
        double rp = std::hypot(p.x, p.y);
        if (std::isfinite(rp) && rp > 0.0) r = rp;
    }
    out.targetOrbitRadius = r;
    out.targetOrbitValid = std::isfinite(r) && r > 0.0;
}

void ReadPrediction(void* rocket, OrbitDataSnapshot& out) {
    // ① 首选地图 UI 实际绘制的那份预测（物理状态下也可用）。
    std::vector<void*> items;
    void* trajectory = nullptr;
    void* mapTrajectory = GetMapPlayerTrajectory();
    if (mapTrajectory) {
        void* mapPaths = GetPaths(mapTrajectory);
        if (mapPaths) items = ReadCollection(mapPaths);
        if (!items.empty()) {
            trajectory = mapTrajectory;
            out.predictionFromMapPlayer = true;
        }
    }
    // ② 地图预测不可用时，退回 Rocket.trajectory / GetTrajectory()。
    if (items.empty()) {
        trajectory = GetObjectTrajectory(rocket, true);
        if (trajectory) {
            void* paths = GetPaths(trajectory);
            if (paths) items = ReadCollection(paths);
        }
        if (items.empty() && m_rk_getTrajectory) {
            Il2CppException* ex = nullptr;
            void* methodTraj = il2cpp_runtime_invoke(m_rk_getTrajectory, rocket, nullptr, &ex);
            if (!ex && AliveObject(methodTraj) && methodTraj != trajectory) {
                void* p = GetPaths(methodTraj);
                if (p) {
                    std::vector<void*> v = ReadCollection(p);
                    if (!v.empty()) { trajectory = methodTraj; items = v; }
                }
            }
        }
    }
    if (items.empty()) {
        static bool s_loggedEmptyOnce = false;
        if (!s_loggedEmptyOnce) {
            s_loggedEmptyOnce = true;
            AddDebugLog("[OrbitPrediction] 无可用预测轨迹 rocketTraj=%d", trajectory ? 1 : 0);
        }
        LogMapChainDiagnostic();
        return;
    }
    out.currentPathCount = (int)std::min<size_t>(items.size(), 64);
    out.predictionValid = true;

    // 游戏地图画出的每一段都是 Orbit。月心段的 Planet 直接等于目标月球；
    // 某些版本只在上一段标 nextPlanet=月球，此时月心段就是它的下一段。
    // 不能复用 targetElements 的 valid 判断：捕获/飞掠通常是 e>1 的双曲线，
    // ReadOrbitElements 此时会返回 false，但 slr/ecc/sma/direction 已经成功读出。
    auto ReadCapturePath = [&](void* path, int index, bool requireOwner) -> bool {
        if (!AliveObject(path)) return false;
        Il2CppClass* cls = il2cpp_object_get_class(path);
        BindOrbitElements(cls);
        if (requireOwner) {
            if (!f_o_planet) return false;
            void* owner = nullptr;
            il2cpp_field_get_value(path, f_o_planet, &owner);
            if (!out.targetPlanet || owner != out.targetPlanet) return false;
        } else if (f_o_planet) {
            void* owner = nullptr;
            il2cpp_field_get_value(path, f_o_planet, &owner);
            if (owner && out.targetPlanet && owner != out.targetPlanet) return false;
        }

        OrbitElementsView e;
        ReadOrbitElements(path, e, out.targetMu); // 双曲线时返回值可忽略，根数仍有效
        double rp = 0.0;
        if (std::isfinite(e.slr) && e.slr > 0.0 && std::isfinite(e.ecc) && e.ecc >= 0.0) {
            rp = e.slr / (1.0 + e.ecc); // 椭圆/双曲线通用
        } else if (std::isfinite(e.sma) && std::isfinite(e.ecc) && e.ecc >= 0.0) {
            if (e.ecc < 1.0 && e.sma > 0.0) rp = e.sma * (1.0 - e.ecc);
            else if (e.ecc > 1.0) rp = std::fabs(e.sma) * (e.ecc - 1.0);
        }
        if (!(rp > 0.0) || !std::isfinite(rp) || !(out.targetRadius > 0.0)) return false;

        out.predictedCaptureValid = true;
        out.predictedPeriapsisHeight = rp - out.targetRadius;
        out.predictedCaptureEcc = e.ecc;
        out.predictedCapturePathIndex = index;
        out.predictedCaptureStartTime = e.orbitStartTime;
        out.predictedCaptureEndTime = e.orbitEndTime;
        out.predictedCaptureDirection =
            (e.rawDirection == out.targetElements.rawDirection) ? 1 : -1;
        out.encountersTarget = true;
        if (!(out.encounterTime > 0.0) && e.orbitStartTime > 0.0) {
            out.encounterTime = e.orbitStartTime;
        }
        return true;
    };

    size_t count = std::min<size_t>(items.size(), 64);
    // ★ 不能“谁先命中就用谁”：燃烧中游戏会重算轨迹，列表里可能同时出现
    //   “眼下这趟交会”和“几十小时后的下一圈交会”。实测后者被选中时给出
    //   近月点 23.22km（区间起点比当前晚 275000s），于是燃烧在还差 100km
    //   就被提前掐断。这里统一挑选“起始时间最早、且在 26 小时窗口内”的那一段。
    double nowT = out.time;
    int bestIdx = -1;
    double bestStart = 0.0;
    bool bestOwner = false;
    for (size_t i = 0; i < count; i++) {
        void* path = items[i];
        if (!AliveObject(path)) continue;
        BindOrbitElements(il2cpp_object_get_class(path));

        bool ownerMoon = false;
        if (f_o_planet) {
            void* owner = nullptr;
            il2cpp_field_get_value(path, f_o_planet, &owner);
            ownerMoon = out.targetPlanet && owner == out.targetPlanet;
        }
        bool nextMoon = false;
        if (f_o_nextPlanet) {
            void* next = nullptr;
            il2cpp_field_get_value(path, f_o_nextPlanet, &next);
            nextMoon = out.targetPlanet && next == out.targetPlanet;
        }
        if (!ownerMoon && !nextMoon) continue;

        double st = 0.0;
        if (f_o_startTime) il2cpp_field_get_value(path, f_o_startTime, &st);
        if (!std::isfinite(st)) st = 0.0;
        if (st > 0.0 && nowT > 0.0 && st > nowT + 26.0 * 3600.0) continue;
        if (bestIdx < 0 || (st > 0.0 && (bestStart <= 0.0 || st < bestStart))) {
            bestIdx = (int)i;
            bestStart = st;
            bestOwner = ownerMoon;
        }
    }
    if (bestIdx >= 0) {
        if (bestOwner) {
            // 直接属于月球的段，就是地图实际显示的月心轨道。
            ReadCapturePath(items[bestIdx], bestIdx, true);
        } else {
            out.encountersTarget = true;
            double endTime = 0.0;
            if (f_o_endTime) il2cpp_field_get_value(items[bestIdx], f_o_endTime, &endTime);
            if ((!std::isfinite(endTime) || endTime <= 0.0) && f_o_startTime) {
                il2cpp_field_get_value(items[bestIdx], f_o_startTime, &endTime);
            }
            out.encounterTime = std::isfinite(endTime) ? endTime : 0.0;
            // Encounter 段之后的 Orbit 才是进入月球 SOI 后显示的轨道。
            if (bestIdx + 1 < (int)count) {
                ReadCapturePath(items[bestIdx + 1], bestIdx + 1, false);
            }
        }
    }

    static int s_lastPathCount = -1;
    static int s_lastCaptureIndex = -2;
    if (s_lastPathCount != out.currentPathCount ||
        s_lastCaptureIndex != out.predictedCapturePathIndex) {
        s_lastPathCount = out.currentPathCount;
        s_lastCaptureIndex = out.predictedCapturePathIndex;
        AddDebugLog("[OrbitPrediction] paths=%d captureIndex=%d ownerField=%d nextField=%d valid=%d",
                    out.currentPathCount, out.predictedCapturePathIndex,
                    f_o_planet ? 1 : 0, f_o_nextPlanet ? 1 : 0,
                    out.predictedCaptureValid ? 1 : 0);
    }
}

void UpdateStatus(OrbitDataSnapshot& out) {
    const char* status = "等待飞行数据";
    if (out.locationValid && !out.targetValid) status = "请在原版地图选中月球";
    else if (out.targetValid && !out.targetOrbitValid) status = "已选目标，但读不到目标轨道根数";
    else if (out.targetOrbitValid) status = "轨道根数完整，可计算转移窗口";
    snprintf(out.status, sizeof(out.status), "%s", status);
}

void Publish(OrbitDataSnapshot& out) {
    out.serial = ++s_serial;
    UpdateStatus(out);
    {
        std::lock_guard<std::mutex> lock(s_snapshotMutex);
        s_snapshot = out;
    }
    uint64_t caps = (out.locationValid ? 1ULL : 0ULL) | (out.windowValid ? 2ULL : 0ULL) |
                    (out.targetValid ? 4ULL : 0ULL) | (out.targetOrbitValid ? 8ULL : 0ULL) |
                    (out.predictionValid ? 16ULL : 0ULL) | (out.encountersTarget ? 32ULL : 0ULL) |
                    (out.predictedCaptureValid ? 64ULL : 0ULL);
    uint64_t key = (uint64_t)(uintptr_t)out.currentPlanet ^ ((uint64_t)(uintptr_t)out.targetPlanet << 1) ^ (caps << 48);
    if (out.targetValid && key != s_lastProbeKey) {
        s_lastProbeKey = key;
        AddDebugLog("[OrbitProbe] %s -> %s 来源=%s r=%.1fkm r2=%.1fkm e=%.4f n=%.3e dir=%d SOI=%.1fkm mu=%.3g R=%.1fkm paths=%d/%d encounter=%d",
                    out.currentBody, out.targetBody,
                    g_transfer_target_name[0] ? "菜单指定"
                                               : "自动兜底(最大卫星)",
                    out.currentRadius / 1000.0,
                    out.targetOrbitRadius / 1000.0, out.targetElements.ecc,
                    out.targetElements.meanMotion, out.targetElements.direction,
                    out.targetSOI / 1000.0, out.targetMu, out.targetRadius / 1000.0,
                    out.currentPathCount, out.targetPathCount, out.encountersTarget ? 1 : 0);
    }
}
} // namespace

void OrbitData_Init() {
    if (s_inited || !il2cpp_ready) return;
    s_orbitCls = FindClassByNameAcrossAssemblies(OBF_Type_Orbit);
    s_rocketCls = FindClassByNameAcrossAssemblies(OBF_Rocket);
    if (s_rocketCls) {
        f_rk_location = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_LOCATION);
        f_rk_trajectory = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_TRAJECTORY);
        m_rk_getTrajectory = FindMethodInHierarchy(s_rocketCls, OBF_METHOD_GET_TRAJECTORY, 0);
    }
    s_mapCls = FindClassByNameAcrossAssemblies(OBF_Map);
    if (s_mapCls) f_map_navigation = FindFieldInHierarchy(s_mapCls, OBF_FIELD_MAP_NAVIGATION);
    s_mapNavCls = FindClassByNameAcrossAssemblies(OBF_MapNavigation);
    if (s_mapNavCls) {
        f_mapNav_window = FindFieldInHierarchy(s_mapNavCls, OBF_FIELD_MAP_WINDOW);
        f_mapNav_target = FindFieldInHierarchy(s_mapNavCls, OBF_FIELD_MAP_TARGET);
    }
    s_inited = f_rk_location && s_orbitCls;
    if (!s_inited) AddDebugLog("[OrbitProbe] 初始化失败：缺少 Rocket.location 或 Orbit 类");
}

void OrbitData_Tick(void* rocket) {
    OrbitDataSnapshot out;
    if (!AliveObject(rocket)) {
        Publish(out);
        return;
    }
    OrbitData_Init();
    if (!f_rk_location) {
        Publish(out);
        return;
    }
    void* wrapped = nullptr;
    il2cpp_field_get_value(rocket, f_rk_location, &wrapped);
    void* loc = UnwrapLocation(wrapped);
    LocationView current;
    if (ReadLocation(loc, current)) {
        out.position = current.position;
        out.velocity = current.velocity;
        out.time = current.time;
        out.locationValid = current.hasPosition && current.hasVelocity && current.hasTime;
        out.currentPlanet = current.planet;
        out.currentRadius = std::hypot(current.position.x, current.position.y);
        if (out.currentRadius > 1.0) {
            double h = current.position.x * current.velocity.y - current.position.y * current.velocity.x;
            out.currentAngularRate = h / (out.currentRadius * out.currentRadius);
        }
        PlanetInfo info;
        if (ReadPlanetInfo(current.planet, info)) {
            snprintf(out.currentBody, sizeof(out.currentBody), "%s", info.name);
            out.currentMu = info.mass;
            out.currentSOI = info.soi;
            out.currentParent = info.parent;
        }
    }
    ReadWindow(out);
    // 目标卫星只认菜单选择（g_transfer_target_name），不再读地图 target
    // 字段——实测该字段不会跟随点选更新，永远停在旧目标上。
    DetectSatelliteFallback(out);
    ReadPrediction(rocket, out);
    Publish(out);
}

OrbitDataSnapshot OrbitData_GetSnapshot() {
    std::lock_guard<std::mutex> lock(s_snapshotMutex);
    return s_snapshot;
}

bool OrbitData_EvalTargetPosition(double worldTime, OrbitVec2View& outPosition) {
    OrbitElementsView e;
    {
        std::lock_guard<std::mutex> lock(s_snapshotMutex);
        e = s_snapshot.targetElements;
    }
    return EvalOrbitPosition(e, worldTime, outPosition);
}

// ── 手动目标卫星选择 ────────────────────────────────────────────────────────
// 面板按钮：跟随地图 → 最大卫星 → 第二大 → … → 回到跟随地图。
int OrbitData_GetSatelliteNames(char out[][64], int max) {
    if (!out || max <= 0) return 0;
    OrbitDataSnapshot snap = OrbitData_GetSnapshot();
    std::vector<std::pair<void*, PlanetInfo>> list;
    size_t n = CollectSatellites(snap, list);
    int cnt = (int)std::min<size_t>(n, (size_t)max);
    for (int i = 0; i < cnt; i++) snprintf(out[i], 64, "%s", list[i].second.name);
    return cnt;
}

int OrbitData_GetSatelliteCount() {
    OrbitDataSnapshot snap = OrbitData_GetSnapshot();
    std::vector<std::pair<void*, PlanetInfo>> list;
    return (int)CollectSatellites(snap, list);
}
