// =============================================================================
// AutoControl.cpp —— 游戏侧执行器：写油门 + 自动分级
//
// 作用：把 AutoLaunch 给出的“意图”（目标油门、是否自动分级）真正写进游戏对象。
//       它直接操作 il2cpp 字段/方法，因此是整个自动控制链路里最贴近游戏的一层。
//
// 在整体流程中的位置：
//   AutoLaunch.cpp 只设置 g_auto_throttle_target / g_auto_enabled /
//   g_auto_staging_enabled；真正的写入发生在本文件的 AutoControl_Tick()，
//   由主循环每帧调用一次。菜单里的开关也直接改这几个 atomic 变量。
//
// 两条独立通道（互不依赖，可单独开关）：
//   1) 油门：Rocket.throttle.throttlePercent（一个 Float 包装类）→ set_Value/value。
//   2) 分级：调用 StagingDrawer.main 上参数类型为 Stage 的方法（UseStage），
//      触发与玩家点“分级”按钮完全相同的原始逻辑。
//      分级前必须把界面的 staging 同步成火箭当前的 staging，否则游戏会按旧级操作。
//
// 自动分级原理：
//   遍历所有 Part 的 modules 字典，取 "EngineModule"，再沿
//   engine.source → FlowModule.sources[] → flow.state 读燃料状态：
//     1 = 耗尽，3 = 有燃料，4 = 有燃料但不可流动。
//   只要油门开着且存在“已耗尽”的引擎，就累计持续时间；超过 kDeadTimeThreshold
//   才真正分离，避免点火瞬间的瞬时断油误触发。分级后冷却 2 秒。
//
// 坑：
//   · 所有版本敏感的类/字段/方法名统一在 AutoUpdate.h 维护。
//   · StagingDrawer.main 是静态字段，场景切换后可能变，所以每次触发前重读。
//   · 包装类字段可能是 value 或 m_Value，需要逐级父类查找。
// =============================================================================
#include "AutoControl.h"
#include "Log.h"
#include "ObfuscatedNames.h"
#include "Il2CppUtils.h"
#include <cmath>
#include <vector>
#include <string>
#include <atomic>
#include <unordered_map>

extern bool IsUnityObjAlive(Il2CppObject* obj);

// ────── 全局“意图”开关（由 UI 和 AutoLaunch 写入，本文件消费） ──────
// 用 atomic 是因为游戏逻辑线程与模组 UI/渲染线程可能同时读写同一个值，
// 普通 bool/float 在跨线程时会读到撕裂值（例如 0.5 读成 0.4999…）。
// g_auto_throttle_target 为 0~1 的归一化油门；负值在这里统一钳到 0。
std::atomic<bool>  g_auto_enabled{false};
std::atomic<bool>  g_auto_staging_enabled{true};
std::atomic<bool>  g_manual_stage_request{false};
std::atomic<float> g_auto_throttle_target{0.0f};

// ─────────────────────────────────────────────────────────────
// 字段缓存
// ─────────────────────────────────────────────────────────────
static Il2CppClass* s_rocketCls = nullptr;
static FieldInfo* f_rk_partHolder = nullptr;
static FieldInfo* f_rk_staging = nullptr;
static FieldInfo* f_rk_throttle = nullptr;
static FieldInfo* f_sd_main = nullptr;
static FieldInfo* f_pc_main = nullptr;
static FieldInfo* f_pc_hasControl = nullptr;

static Il2CppClass* s_partHolderCls = nullptr;
static MethodInfo* m_getArray = nullptr;

static FieldInfo* f_p_modules = nullptr;
static FieldInfo* f_e_source = nullptr;
static FieldInfo* f_flow_module_sources = nullptr;
static FieldInfo* f_flow_state = nullptr;

static FieldInfo* f_throttleOn = nullptr;
static FieldInfo* f_throttlePercent = nullptr;
static FieldInfo* f_outputThrottle = nullptr;

static Il2CppClass* s_stagingDrawerCls = nullptr;
static void* s_stagingDrawerMain = nullptr;
static FieldInfo* f_stagingLocal = nullptr;
static MethodInfo* m_useStage = nullptr;
static MethodInfo* m_getValue = nullptr;
static MethodInfo* m_setValue = nullptr;

static bool s_auto_inited = false;
static bool s_init_warned = false;
static bool s_fuel_warning_shown = false;

// 时间制冷却
static double s_engine_dead_start_time = 0.0;
static double s_stage_cooldown_until = 0.0;
static const double kDeadTimeThreshold = 0.01;
static const double kStageCooldownSec = 2.0;

// 引擎状态读取失败的警告只打一次
static bool s_engine_read_warned = false;

// ────── 包装类读写（字段名混淆，必须两种路径都试） ──────
// 游戏的 bool/float 常被包成 “ValueWrapper”：既可能是 public 属性 get_Value，
// 也可能是一个名为 value / m_Value 的字段，且字段可能声明在父类里。
// 所以先尝试方法，再逐级父类找字段；都失败就按安全默认值处理。
static bool ReadBoolWrapper(void* boolObj) {
    if (!boolObj || !IsSafePtr(boolObj)) return false;
    Il2CppClass* c = il2cpp_object_get_class(boolObj);
    if (!c) return false;

    for (Il2CppClass* k = c; k; k = il2cpp_class_get_parent(k)) {
        MethodInfo* m = il2cpp_class_get_method_from_name(k, OBF_METHOD_GET_VALUE, 0);
        if (!m) continue;
        Il2CppException* ex = nullptr;
        Il2CppObject* boxed = (Il2CppObject*)il2cpp_runtime_invoke(m, boolObj, nullptr, &ex);
        if (!ex && boxed) {
            void* raw = il2cpp_object_unbox(boxed);
            if (raw) return *(bool*)raw;
        }
    }

    FieldInfo* f = FindFieldAny(c, {OBF_FIELD_VALUE, OBF_FIELD_M_VALUE, OBF_FIELD_LOCAL_VALUE});
    if (f) {
        bool v = false;
        il2cpp_field_get_value(boolObj, f, &v);
        return v;
    }
    return false;
}

// 返回是否确实写入；UseStage 前需要临时恢复玩家控制权，调用后立即还原。
static bool WriteBoolWrapper(void* boolObj, bool val) {
    if (!boolObj || !IsSafePtr(boolObj)) return false;
    Il2CppClass* c = il2cpp_object_get_class(boolObj);
    if (!c) return false;

    for (Il2CppClass* k = c; k; k = il2cpp_class_get_parent(k)) {
        MethodInfo* m = il2cpp_class_get_method_from_name(k, OBF_METHOD_SET_VALUE_PLAIN, 1);
        if (!m) m = il2cpp_class_get_method_from_name(k, OBF_METHOD_SET_VALUE_LOWER, 1);
        if (!m) continue;
        void* args[1] = { &val };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(m, boolObj, args, &ex);
        if (!ex) return true;
    }

    FieldInfo* f = FindFieldAny(c, {OBF_FIELD_VALUE, OBF_FIELD_M_VALUE, OBF_FIELD_LOCAL_VALUE});
    if (!f) return false;
    il2cpp_field_set_value(boolObj, f, &val);
    return true;
}

// 写 Float 包装：同样先试 set_Value/set_value，再退回直接写 value 字段。
// 直接写字段可以绕开属性 setter 里的额外逻辑（例如限幅），对“油门百分比”这种
// 已经是 0~1 的值是安全的，而且比 invoke 更快。
static void WriteFloatWrapper(void* floatObj, float val) {
    if (!floatObj || !IsSafePtr(floatObj)) return;
    Il2CppClass* c = il2cpp_object_get_class(floatObj);
    if (!c) return;

    MethodInfo* m = il2cpp_class_get_method_from_name(c, OBF_METHOD_SET_VALUE_PLAIN, 1);
    if (!m) m = il2cpp_class_get_method_from_name(c, OBF_METHOD_SET_VALUE_LOWER, 1);
    if (m) {
        void* args[1] = { &val };
        Il2CppException* ex = nullptr;
        il2cpp_runtime_invoke(m, floatObj, args, &ex);
        if (!ex) return;
    }
    Il2CppClass* k = c;
    while (k) {
        FieldInfo* f = il2cpp_class_get_field_from_name(k, OBF_FIELD_VALUE);
        if (!f) f = il2cpp_class_get_field_from_name(k, OBF_FIELD_M_VALUE);
        if (f) {
            il2cpp_field_set_value(floatObj, f, &val);
            return;
        }
        k = il2cpp_class_get_parent(k);
    }
}

// ────── 读取引擎燃料状态 ──────
// 数据路径：EngineModule.source（FlowModule）→ sources（数组）→ 每个 flow.state。
// 之所以要走到 FlowModule：引擎是否“有油”不是看库存，而是看推进剂能否流动。
// 返回值：
//   1 = 已耗尽（正常应分离）
//   3 = 有燃料
//   4 = 有燃料但当前不可流动（例如被禁用/进气不足，不能算耗尽）
//  -1 = 任一环节读不到（字段失效/对象为空），调用方会跳过该引擎。
static int ReadEngineFuelState(void* engine) {
    if (!engine || !IsSafePtr(engine) || !f_flow_module_sources || !f_flow_state) return -1;

    // 1.7 的新旧发动机不是同一个类，不能拿 EngineModule 的 FieldInfo 读所有实例。
    static std::unordered_map<Il2CppClass*, FieldInfo*> sourceFields;
    Il2CppClass* engineCls = il2cpp_object_get_class(engine);
    if (!engineCls) return -1;
    auto it = sourceFields.find(engineCls);
    if (it == sourceFields.end()) {
        it = sourceFields.emplace(engineCls, FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_SOURCE)).first;
    }
    FieldInfo* sourceField = it->second;
    if (!sourceField) return -1;

    void* flowModule = nullptr;
    il2cpp_field_get_value(engine, sourceField, &flowModule);
    if (!flowModule || !IsSafePtr(flowModule)) return -1;

    void* flowsArr = nullptr;
    il2cpp_field_get_value(flowModule, f_flow_module_sources, &flowsArr);
    if (!flowsArr || !IsSafePtr(flowsArr)) return -1;

    auto flows = ReadCollection(flowsArr);
    if (flows.empty()) return -1;

    for (void* flow : flows) {
        if (!flow || !IsSafePtr(flow)) continue;
        void* stateObj = nullptr;
        il2cpp_field_get_value(flow, f_flow_state, &stateObj);
        if (!stateObj || !IsSafePtr(stateObj)) continue;

        Il2CppClass* slCls = il2cpp_object_get_class(stateObj);
        FieldInfo* f_val = FindFieldAny(slCls, {OBF_FIELD_VALUE});
        if (f_val) {
            int st = 0;
            il2cpp_field_get_value(stateObj, f_val, &st);
            return st;
        }
    }
    return -1;
}

// StagingDrawer.main 是 static 字段，切场景/回主菜单后对象会被重建，
// 缓存一次可能在下次进飞行时已经失效。每次触发前重读并做存活检查最稳。
static void* RefreshStagingDrawerMain() {
    if (!f_sd_main) return nullptr;
    void* main = nullptr;
    il2cpp_field_static_get_value(f_sd_main, &main);
    s_stagingDrawerMain = (main && IsUnityObjAlive((Il2CppObject*)main)) ? main : nullptr;
    return s_stagingDrawerMain;
}

// ────── 触发一次原始分级 ──────
// 不能自己改 staging 字段了事：游戏的分级还要处理分离力、整流罩、事件通知等。
// 正确做法是调用 StagingDrawer.main 上参数为 Stage 的方法（原版 UI 的点击回调）。
// 调用前先把 StagingDrawer 的“当前选中级”同步成火箭的 staging，
// 否则它会按旧级执行，表现为“点了分级但分离的是错的级/毫无反应”。
static void TriggerStaging(void* rocket) {
    if (!s_auto_inited) return;

    void* main = RefreshStagingDrawerMain();
    if (!main || !m_useStage) return;

    void* stagingObj = nullptr;
    if (f_rk_staging) il2cpp_field_get_value(rocket, f_rk_staging, &stagingObj);
    if (!stagingObj) return;

    // 同步 StagingDrawer 当前 staging
    if (f_stagingLocal && m_getValue && m_setValue) {
        void* stagingLocalObj = nullptr;
        il2cpp_field_get_value(main, f_stagingLocal, &stagingLocalObj);
        if (stagingLocalObj && IsSafePtr(stagingLocalObj)) {
            void* currentStaging = il2cpp_runtime_invoke(m_getValue, stagingLocalObj, nullptr, nullptr);
            if (currentStaging != stagingObj) {
                void* args[1] = { stagingObj };
                il2cpp_runtime_invoke(m_setValue, stagingLocalObj, args, nullptr);
            }
        }
    }

    Il2CppClass* stgCls = il2cpp_object_get_class(stagingObj);
    if (!stgCls) return;
    FieldInfo* f_st_stages = il2cpp_class_get_field_from_name(stgCls, OBF_FIELD_STAGES);
    if (!f_st_stages) return;

    void* stagesList = nullptr;
    il2cpp_field_get_value(stagingObj, f_st_stages, &stagesList);
    int stageCount = 0;
    void** stagesData = nullptr;
    if (ReadList(stagesList, stageCount, stagesData) && stageCount > 0) {
        void* firstStage = stagesData[0];
        if (firstStage) {
            // UseStage 会检查 PlayerController.hasControl；自动发射或菜单打开时
            // 该值可能为 false。与原版自动飞行模组一致，调用期间临时放行并立即还原。
            void* controlObj = nullptr;
            bool oldControl = false;
            bool controlOverridden = false;
            if (f_pc_main && f_pc_hasControl) {
                void* pc = nullptr;
                il2cpp_field_static_get_value(f_pc_main, &pc);
                if (pc && IsUnityObjAlive((Il2CppObject*)pc)) {
                    il2cpp_field_get_value(pc, f_pc_hasControl, &controlObj);
                    if (controlObj && IsSafePtr(controlObj)) {
                        oldControl = ReadBoolWrapper(controlObj);
                        controlOverridden = WriteBoolWrapper(controlObj, true);
                    }
                }
            }

            void* args[1] = { firstStage };
            Il2CppException* ex = nullptr;
            il2cpp_runtime_invoke(m_useStage, main, args, &ex);
            if (controlOverridden) WriteBoolWrapper(controlObj, oldControl);

            if (!ex) {
                s_stage_cooldown_until = GetCurrentTime() + kStageCooldownSec;
                s_engine_dead_start_time = 0.0;
            } else {
                AddDebugLog("[AutoControl] 分级调用失败。");
            }
        }
    }
}

// ────── 初始化：一次性缓存所有字段/方法 ──────
// 查找顺序是“类 → 字段/方法”，全部带混淆名。初始化只在 il2cpp_ready 后执行一次，
// 失败时不置 s_auto_inited，之后每帧 Tick 会直接返回，直到重启模组再试。
// UseStage 使用 1.7 dump 已确认的混淆名，不再按 Stage 参数猜测（会误选 DestroyStage_UI）。
void AutoControl_Init() {
    if (s_auto_inited) return;
    if (!il2cpp_ready) return;

    s_rocketCls = FindClassByNameAcrossAssemblies(OBF_Rocket);
    if (s_rocketCls) {
        f_rk_partHolder = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_PART_HOLDER);
        f_rk_staging    = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_STAGING);
        f_rk_throttle   = FindFieldInHierarchy(s_rocketCls, OBF_FIELD_THROTTLE);
    }

    s_partHolderCls = FindClassByNameAcrossAssemblies(OBF_PartHolder);
    if (s_partHolderCls) m_getArray = il2cpp_class_get_method_from_name(s_partHolderCls, OBF_METHOD_GET_ARRAY, 0);

    Il2CppClass* partCls = FindClassByNameAcrossAssemblies(OBF_Part);
    if (partCls) f_p_modules = FindFieldInHierarchy(partCls, OBF_Part_modules);

    Il2CppClass* engineCls = FindClassByNameAcrossAssemblies(OBF_EngineModule);
    if (engineCls) f_e_source = FindFieldInHierarchy(engineCls, OBF_FIELD_ENGINE_SOURCE);

    Il2CppClass* flowModuleCls = FindClassByNameAcrossAssemblies(OBF_FlowModule);
    if (flowModuleCls && il2cpp_class_from_il2cpp_type && il2cpp_class_get_element_class) {
        f_flow_module_sources = il2cpp_class_get_field_from_name(flowModuleCls, OBF_FIELD_FLOW_SOURCES);
        if (f_flow_module_sources) {
            const Il2CppType* ft = il2cpp_field_get_type(f_flow_module_sources);
            if (ft) {
                Il2CppClass* arrayCls = il2cpp_class_from_il2cpp_type(ft);
                if (arrayCls) {
                    Il2CppClass* flowCls = il2cpp_class_get_element_class(arrayCls);
                    if (flowCls) f_flow_state = il2cpp_class_get_field_from_name(flowCls, OBF_FIELD_FLOW_STATE);
                }
            }
        }
    }

    Il2CppClass* throttleCls = FindClassByNameAcrossAssemblies(OBF_Throttle);
    if (throttleCls) {
        f_throttleOn      = il2cpp_class_get_field_from_name(throttleCls, OBF_FIELD_THROTTLE_ON);
        f_throttlePercent = il2cpp_class_get_field_from_name(throttleCls, OBF_FIELD_THROTTLE_PERCENT);
        f_outputThrottle  = il2cpp_class_get_field_from_name(throttleCls, OBF_FIELD_OUTPUT_THROTTLE);
    }

    Il2CppClass* playerControllerCls = FindClassByNameAcrossAssemblies(OBF_PlayerController);
    if (playerControllerCls) {
        f_pc_main = FindFieldInHierarchy(playerControllerCls, OBF_FIELD_MAIN);
        f_pc_hasControl = FindFieldInHierarchy(playerControllerCls, OBF_FIELD_HAS_CONTROL);
    }

    s_stagingDrawerCls = FindClassByNameAcrossAssemblies(OBF_StagingDrawer);
    if (s_stagingDrawerCls) {
        f_sd_main = il2cpp_class_get_field_from_name(s_stagingDrawerCls, OBF_FIELD_MAIN);
        if (f_sd_main) il2cpp_field_static_get_value(f_sd_main, &s_stagingDrawerMain);

        f_stagingLocal = il2cpp_class_get_field_from_name(s_stagingDrawerCls, OBF_StagingDrawer_staging);

        // StagingDrawer 还有另一个接收 Stage 的方法（DestroyStage_UI）。
        // 绝不能按参数签名猜：调错会只删除分级 UI，完全不执行 Rocket.UseParts。
        // 1.7 的真实 UseStage 混淆名由 AutoUpdate.h 提供；找不到时宁可初始化失败。
        m_useStage = il2cpp_class_get_method_from_name(s_stagingDrawerCls, OBF_StagingDrawer_UseStage, 1);

        if (f_stagingLocal && il2cpp_class_from_il2cpp_type) {
            Il2CppClass* slCls = il2cpp_class_from_il2cpp_type(il2cpp_field_get_type(f_stagingLocal));
            if (slCls) {
                m_getValue = il2cpp_class_get_method_from_name(slCls, OBF_METHOD_GET_VALUE, 0);
                m_setValue = il2cpp_class_get_method_from_name(slCls, OBF_METHOD_SET_VALUE_PLAIN, 1);
                if (!m_setValue) m_setValue = il2cpp_class_get_method_from_name(slCls, OBF_METHOD_SET_VALUE_LOWER, 1);
            }
        }
    }

    bool ok = f_rk_partHolder && f_rk_staging && f_rk_throttle
           && f_p_modules && f_e_source
           && f_flow_module_sources && f_flow_state
           && f_throttleOn && f_throttlePercent && f_outputThrottle
           && s_stagingDrawerMain && m_useStage
           && f_stagingLocal && m_getValue && m_setValue;

    if (ok) {
        s_auto_inited = true;
    } else if (!s_init_warned) {
        s_init_warned = true;
        AddDebugLog("[AutoControl] 初始化失败，自动控制不可用。");
    }
}

// ────── 每帧执行：油门写入 + 断油检测 + 自动分级 ──────
// 顺序很重要：手动分级优先级最高（不受任何开关影响，直接 return）；
// 然后写油门；最后才做自动分级检测，避免同一帧既改油门又分离造成状态错乱。
// 自动分级与自动油门的开关是独立的：即使不用自动油门，只要引擎断油也会分级。
void AutoControl_Tick(void* rocket) {
    if (!s_auto_inited || !rocket) return;

    double now = GetCurrentTime();

    // 手动分级优先，不受任何开关影响
    if (g_manual_stage_request.load()) {
        g_manual_stage_request.store(false);
        TriggerStaging(rocket);
        return;
    }

    bool autoThrottle = g_auto_enabled.load();
    bool autoStaging = g_auto_staging_enabled.load();

    // 油门接管
    if (autoThrottle) {
        void* throttleObj = nullptr;
        il2cpp_field_get_value(rocket, f_rk_throttle, &throttleObj);
        if (throttleObj) {
            float target = g_auto_throttle_target.load();
            if (target < 0.0f) target = 0.0f;
            if (target > 1.0f) target = 1.0f;

            if (f_throttlePercent) {
                void* pctObj = nullptr;
                il2cpp_field_get_value(throttleObj, f_throttlePercent, &pctObj);
                if (pctObj) WriteFloatWrapper(pctObj, target);
            }
        }
    }

    // 自动分级（独立于 autoThrottle）
    if (!autoStaging) {
        s_engine_dead_start_time = 0.0;
        s_fuel_warning_shown = false;
        return;
    }

    // 冷却中
    if (s_stage_cooldown_until > 0.0 && now < s_stage_cooldown_until) return;
    s_stage_cooldown_until = 0.0;

    void* throttleObj = nullptr;
    il2cpp_field_get_value(rocket, f_rk_throttle, &throttleObj);
    if (!throttleObj) return;

    bool isThrottleOn = false;
    if (f_throttleOn) {
        void* onObj = nullptr;
        il2cpp_field_get_value(throttleObj, f_throttleOn, &onObj);
        if (onObj) isThrottleOn = ReadBoolWrapper(onObj);
    }

    void* partHolder = nullptr;
    il2cpp_field_get_value(rocket, f_rk_partHolder, &partHolder);
    if (!partHolder) return;

    Il2CppObject* partsArray = (Il2CppObject*)il2cpp_runtime_invoke(m_getArray, partHolder, nullptr, nullptr);
    if (!partsArray) return;

    int engineCount = 0;
    int depletedCount = 0;
    int fuelCount = 0;

    for (void* part : ReadCollection(partsArray)) {
        if (!part || !IsUnityObjAlive((Il2CppObject*)part)) continue;
        void* moduleDict = nullptr;
        il2cpp_field_get_value(part, f_p_modules, &moduleDict);
        if (!moduleDict) continue;

        for (auto& p : ReadDictionaryPairs(moduleDict)) {
            std::string moduleKey = Il2CppStringToUtf8(p.key);
            if (moduleKey.find(OBF_MODULE_KEY_ENGINE) != std::string::npos) {
                for (void* engine : ReadCollection(p.value)) {
                    if (!engine || !IsUnityObjAlive((Il2CppObject*)engine)) continue;

                    int state = ReadEngineFuelState(engine);
                    if (state < 0) continue;

                    engineCount++;
                    if (state == 1) depletedCount++;
                    else if (state == 3 || state == 4) fuelCount++;
                }
            }
        }
    }

    if (!s_engine_read_warned && engineCount == 0) {
        s_engine_read_warned = true;
        AddDebugLog("[AutoControl] 未读到发动机燃料状态，自动分级不可用。");
    }

    bool shouldCheckDepletion = isThrottleOn && depletedCount > 0;
    if (autoThrottle && g_auto_throttle_target.load() <= 0.1f) {
        shouldCheckDepletion = false;
    }

    if (shouldCheckDepletion) {
        if (!s_fuel_warning_shown) {
            s_fuel_warning_shown = true;
            ShowToast("检测到引擎断油，准备分级...", 2.0);
        }
        if (s_engine_dead_start_time == 0.0) {
            s_engine_dead_start_time = now;
        }
        if (now - s_engine_dead_start_time >= kDeadTimeThreshold) {
            s_engine_dead_start_time = 0.0;
            AddDebugLog("[AutoControl] 自动分级");
            TriggerStaging(rocket);
        }
    } else {
        s_engine_dead_start_time = 0.0;
        if (fuelCount > 0) s_fuel_warning_shown = false;
    }
}