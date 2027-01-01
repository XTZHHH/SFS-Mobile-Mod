// ============================================================================
// MenuPartEditor.cpp —— “零件编辑器”面板
// ----------------------------------------------------------------------------
// 职责：
//   在建造界面选中一个零件后，显示 ImGui 窗口，读写它的可调属性：
//   缩放 / 位置 / 旋转、温度、变量列表（double / bool / string）、贴图、烧痕。
// 在整体流程中的位置：
//   渲染线程每帧调用 DrawPartEditor()。本文件只负责“收集用户意图”，
//   不直接调用大部分游戏方法；真正的写入通过 g_pending_writes、
//   QueueStringWrite、QueueAutoImportFragment 等队列交给主线程 tick 消费
//   （PartOps.cpp / Variables.cpp / BlueprintAutoImport.cpp），
//   这样可避免在 ImGui 绘制过程中重入游戏逻辑导致对象状态不一致。
// 被谁调用：
//   UI 菜单主循环（MenuMain 等）在 g_show_part_editor 为真时调用。
// 坑：
//   1) 所有可交互窗口必须调用 RegisterMenuHitbox 登记矩形，否则触摸会被
//      游戏自身的 TouchManager 吃掉，表现为“窗口看得到但点不动”。
//   2) g_currentPart 是裸指针，零件随时可能被 Unity 销毁，使用前必须判活。
//   3) 手机上系统输入法不可靠，因此弹窗内自带一套自绘软键盘。
// ============================================================================

#include "MenuPartEditor.h"
#include "Common.h"
#include "Log.h"
#include "MenuCommon.h"
#include "PartOps.h"
#include "Variables.h"
#include "TextureScan.h"
#include "PathUtils.h"
#include "BlueprintAutoImport.h"
#include "imgui.h"
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <cstring>
#include <mutex>
#include <string>
#include <atomic>
#include <functional>

// Unity 对象判活：il2cpp 指针只是托管对象的裸地址，GC 回收或场景切换后
// 地址可能失效，直接解引用会崩溃，所以凡是要读字段前都先调用它。
extern bool IsUnityObjAlive(Il2CppObject* obj);

// ────── 贴图弹窗与滚动恢复的临时状态 ──────
// 弹窗状态只记录“要改哪个字符串变量”和搜索词；选中结果不在这里落盘，
// 而是入队（QueueStringWrite），由主线程写回游戏对象。
static bool s_pickerOpen = false;
static std::string s_pickerVarName;
static char s_searchBuf[64] = "";
static std::string s_lastSearchVar;
// 切换零件后恢复滚动位置，避免列表每次跳回顶部；handle 用来检测“换零件”。
static float s_last_scroll_y = 0.0f;
static uint32_t s_last_part_handle = 0;

// 折叠区统一主题色，避免每处重复写颜色常量。
static const ImVec4 kSectionColor(1.0f, 0.6f, 0.2f, 1.0f);

// 纹理选择映射。
// shape_tex / s 属于 Shape Textures；整流罩的 shape 变量名是 shade_tex，也属于 Shape。
// color_tex（及旧名 sh）才是 Color Textures。
static bool IsShapeTextureVar(const std::string& var) {
    return var == "shape_tex" || var == "shade_tex" || var == "s";
}

// 字符串变量在 UI 上的类型标签。
static const char* VarKindLabel(const std::string& name) {
    if (name == "fragment") return "Fragment";
    return IsShapeTextureVar(name) ? "Shape" : "Color";
}

static const std::vector<std::string>* PickerListFor(const std::string& var, const char** labelOut) {
    if (IsShapeTextureVar(var)) {
        *labelOut = "Shape";
        return &g_shapeTextureNames;
    }
    *labelOut = "Color";
    return &g_colorTextureNames;
}

// ────── 搜索框（配合自绘软键盘）──────
// Lc 只处理 ASCII 大小写，用作不区分大小写的过滤；
// 搜索缓冲区是 static 的，跨帧保留，直到用户清空或切换变量。
static char Lc(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c + 32) : c; }
static void AppendToSearch(char ch) {
    size_t len = strlen(s_searchBuf);
    if (len < sizeof(s_searchBuf) - 2) { s_searchBuf[len] = ch; s_searchBuf[len + 1] = '\0'; }
}
static void BackspaceSearch() {
    size_t len = strlen(s_searchBuf);
    if (len > 0) s_searchBuf[len - 1] = '\0';
}

// 搜索过滤：空搜索词直接命中；否则按 ASCII 大小写不敏感子串匹配。
static bool MatchesSearch(const std::string& name) {
    if (s_searchBuf[0] == '\0') return true;
    std::string ln = name, ls = s_searchBuf;
    for (auto& c : ln) c = Lc(c);
    for (auto& c : ls) c = Lc(c);
    return ln.find(ls) != std::string::npos;
}

namespace {
// ────── 通用按钮行 ──────
// 把一行按钮按可用宽度均分，供 fragment / 贴图 / 温度等区块复用。
struct ButtonAction {
    const char* label;
    std::function<void()> onClick;
    bool disabled = false;
};

void DrawButtonRow(const std::vector<ButtonAction>& actions, float height = 0.0f) {
    float spacing = ImGui::GetStyle().ItemSpacing.x;
    float avail = ImGui::GetContentRegionAvail().x;
    float w = (avail - spacing * (actions.size() - 1)) / actions.size();
    
    for (size_t i = 0; i < actions.size(); i++) {
        if (i > 0) ImGui::SameLine();
        ImGui::BeginDisabled(actions[i].disabled);
        if (ImGui::Button(actions[i].label, ImVec2(w, height))) actions[i].onClick();
        ImGui::EndDisabled();
    }
}

// ────── 写入队列 ──────
// 所有零件变量写入都走同一入口：加锁入队并置脏标记，由主线程 tick 消费。
void QueueNumericWrite(const std::string& key, double value) {
    std::lock_guard<std::mutex> wlock(g_write_mutex);
    g_pending_writes.push_back({key, value});
    g_has_pending_writes = true;
}

// 温度状态展示：NaN = 永不烧毁，-Inf = 正常受热，其余按摄氏度。
void DrawTemperatureStatus(float t) {
    if (std::isnan(t)) {
        ImGui::TextColored(ImVec4(0.4f, 1, 0.4f, 1), "当前: 永不烧毁 (NaN)");
        return;
    }
    if (std::isinf(t) && t < 0) {
        ImGui::TextColored(ImVec4(1, 1, 0.4f, 1), "当前: 正常受热 (-Inf)");
        return;
    }
    ImGui::TextColored(ImVec4(1, 0.6f, 0.6f, 1), "当前: %.1f°C", t);
}

// [-][编辑][+] 三按钮行。只负责布局与点击回调，具体数值逻辑由调用方决定。
template <typename OnMinus, typename OnEdit, typename OnPlus>
void DrawEditTrio(const char* id, OnMinus onMinus, OnEdit onEdit, OnPlus onPlus) {
    float spacing = ImGui::GetStyle().ItemSpacing.x;
    float wBtn = (ImGui::GetContentRegionAvail().x - spacing * 2.0f) / 3.0f;

    char labelMinus[32], labelEdit[32], labelPlus[32];
    snprintf(labelMinus, sizeof(labelMinus), "-##%s_m", id);
    snprintf(labelEdit, sizeof(labelEdit), "编辑##%s_edit", id);
    snprintf(labelPlus, sizeof(labelPlus), "+##%s_p", id);

    if (ImGui::Button(labelMinus, ImVec2(wBtn, 0))) onMinus();
    ImGui::SameLine();
    if (ImGui::Button(labelEdit, ImVec2(wBtn, 0))) onEdit();
    ImGui::SameLine();
    if (ImGui::Button(labelPlus, ImVec2(wBtn, 0))) onPlus();
}

// 轴编辑控件：- / 编辑 / + 三键，数值先写本地 atomic 再入队。
void DrawAxisEdit(const char* id, const char* key, const char* /*label*/,
                  std::atomic<float>& atomicVal, float step, bool skipZero) {
    const float val = atomicVal.load();
    auto apply = [&](float nv) {
        atomicVal.store(nv);
        QueueNumericWrite(key, nv);
    };
    DrawEditTrio(id,
        [&] {
            float nv = val - step;
            if (skipZero && fabsf(nv) < 0.001f) nv = -step;
            apply(nv);
        },
        [&] { OpenStepEditor(key, val); },
        [&] {
            float nv = val + step;
            if (skipZero && fabsf(nv) < 0.001f) nv = step;
            apply(nv);
        });
}

// 烧痕参数控件：与轴编辑类似，但取值钳制在 [minVal, maxVal]，
// 修改后只置 pending 标记，由主线程统一重建 BurnMark。
void DrawBurnEdit(const char* id, const char* label, const char* key,
                  std::atomic<float>& atomicVal, float step, float minVal, float maxVal) {
    ImGui::TextColored(ImVec4(0, 1, 1, 1), "%s: %.4f", label, atomicVal.load());
    DrawEditTrio(id,
        [&] {
            atomicVal.store(std::clamp(atomicVal.load() - step, minVal, maxVal));
            g_pending_burn_apply = true;
        },
        [&] { OpenStepEditor(key, atomicVal.load()); },
        [&] {
            atomicVal.store(std::clamp(atomicVal.load() + step, minVal, maxVal));
            g_pending_burn_apply = true;
        });
}
}

// ────── 贴图选择弹窗 ──────
// 模态弹窗：打开期间把 g_popupOpenNow 置真，输入层据此吞掉游戏触摸；
// 列表内容是 TextureScan 扫描出的只读名字表，选中后通过 QueueStringWrite
// 延迟写入字符串变量（写 string 需要重建 byte[] 并触发游戏回调，不能在这里做）。
void DrawTexturePicker() {
    // 只在需要时打开；用户按 Esc / 点击外部关闭后，s_pickerOpen 自动归 false，
    // 下一帧不会因为 IsPopupOpen 返回 false 又被无条件重新打开。
    if (s_pickerOpen && !ImGui::IsPopupOpen("贴图选择##texpick"))
        ImGui::OpenPopup("贴图选择##texpick");

    ImVec2 ds = ImGui::GetIO().DisplaySize;
    ImGui::SetNextWindowSize(ImVec2(std::min(ds.x * 0.96f, 720.0f), ds.y * 0.92f), ImGuiCond_Always);
    ImGui::SetNextWindowPos(ImVec2(ds.x * 0.5f, ds.y * 0.5f), ImGuiCond_Always, ImVec2(0.5f, 0.5f));

    if (!ImGui::BeginPopupModal("贴图选择##texpick", nullptr, ImGuiWindowFlags_NoResize | ImGuiWindowFlags_NoMove)) {
        // ★ Esc / 外部点击关闭时，BeginPopupModal 返回 false，
        //   此时同步清理 s_pickerOpen，否则下一帧会被重新打开（原始 bug）。
        if (!ImGui::IsPopupOpen("贴图选择##texpick")) s_pickerOpen = false;
        return;
    }

    // 通知输入层：弹窗占屏，不要把手势继续传给游戏
    g_popupOpenNow = true;
    // 切换到另一个变量时清空搜索词，避免沿用上一个变量的过滤条件
    if (s_lastSearchVar != s_pickerVarName) {
        s_lastSearchVar = s_pickerVarName;
        s_searchBuf[0] = '\0';
    }

    const char* kindLabel = "Color";
    const std::vector<std::string>* list = PickerListFor(s_pickerVarName, &kindLabel);

    float fontSize = ImGui::GetFontSize();
    float spacingX = ImGui::GetStyle().ItemSpacing.x;
    float spacingY = ImGui::GetStyle().ItemSpacing.y;

    ImGui::Text("变量: %s    类型: %s    共 %zu 项", s_pickerVarName.c_str(), kindLabel, list->size());
    ImGui::Separator();

    float clearBtnW = fontSize * 3.0f;
    ImGui::SetNextItemWidth(ImGui::GetContentRegionAvail().x - clearBtnW - spacingX);
    ImGui::BeginDisabled(); ImGui::InputText("##srch", s_searchBuf, sizeof(s_searchBuf)); ImGui::EndDisabled();
    ImGui::SameLine();
    if (ImGui::Button("清空", ImVec2(clearBtnW, 0))) s_searchBuf[0] = '\0';
    ImGui::Separator();

    const int kRows = 5;
    float keyH = fontSize + 18.0f;
    float keyboardH = keyH * kRows + spacingY * (kRows - 1);
    float bottomBtnH = fontSize + 20.0f;
    float midAvail = ImGui::GetContentRegionAvail().y - bottomBtnH - spacingY * 2.0f;
    if (midAvail < fontSize * 8.0f) midAvail = fontSize * 8.0f;

    float listH = midAvail - keyboardH;
    if (listH < fontSize * 3.0f) {
        listH = fontSize * 3.0f;
        keyH = (midAvail - listH - spacingY * (kRows - 1)) / kRows;
        if (keyH < fontSize + 4.0f) keyH = fontSize + 4.0f;
    }

    ImGui::BeginChild("##texlist", ImVec2(0, listH), true);
    if (list->empty()) {
        ImGui::TextColored(ImVec4(1, 0.5f, 0.5f, 1), "未找到贴图");
        ImGui::TextWrapped("%s", SFSMod::GetModPath("Mods/Custom_Assets/Texture Packs/").c_str());
    } else {
        int shown = 0;
        for (size_t j = 0; j < list->size(); j++) {
            const std::string& name = (*list)[j];
            if (!MatchesSearch(name)) continue;
            ImGui::PushID((int)j + 300000);
            // 选中即入队；真正的写入发生在主线程，写完游戏会重建贴图
            if (ImGui::Selectable(name.c_str())) {
                QueueStringWrite(s_pickerVarName, name);
                ShowToast("已排队，稍后生效", 1.5);
                ImGui::CloseCurrentPopup();
                s_pickerOpen = false;
            }
            ImGui::PopID();
            shown++;
        }
        if (shown == 0) ImGui::TextColored(ImVec4(1, 0.7f, 0.4f, 1), "无匹配项");
    }
    ImGui::EndChild();
    ImGui::Separator();

    // 自绘 4 行软键盘（每行 9 列）：触屏没有可靠系统输入法，用大按钮代替。
    // 这里只负责追加字符，过滤逻辑在列表循环里按 s_searchBuf 做子串匹配。
    float keyW = (ImGui::GetContentRegionAvail().x - spacingX * 8.0f) / 9.0f;
    static const char* kLetterRows[4] = { "ABCDEFGHI", "JKLMNOPQR", "STUVWXYZ0", "123456789" };
    for (int r = 0; r < 4; r++) {
        ImGui::PushID(r);
        const char* row = kLetterRows[r];
        for (int c = 0; row[c]; c++) {
            if (c > 0) ImGui::SameLine();
            char label[8]; snprintf(label, sizeof(label), "%c##k", row[c]);
            if (ImGui::Button(label, ImVec2(keyW, keyH))) AppendToSearch(row[c]);
        }
        ImGui::PopID();
    }

    DrawButtonRow({
        {"_##kb", []{ AppendToSearch('_'); }},
        {"空格##kb", []{ AppendToSearch(' '); }},
        {"删除##kb", []{ BackspaceSearch(); }},
        {"清空##kb", []{ s_searchBuf[0] = '\0'; }}
    }, keyH);

    ImGui::Separator();
    DrawButtonRow({
        {"重新扫描", []{ ScanTexturePacks(); s_searchBuf[0] = '\0'; ShowToast("扫描完成", 1.5); }},
        {"关闭", []{ ImGui::CloseCurrentPopup(); s_pickerOpen = false; }}
    }, bottomBtnH);
    ImGui::EndPopup();
}

// fragment 是零件的左右半分割标记，合法值是 ""（整块）/ "left" / "right"。
// 改它会改变零件外形，必须重建对象，所以走 AutoImport 的
// “导出选中 -> 修改 PartSave -> 重新导入 -> 删除旧件”流程。
static void DrawFragmentButtons() {
    DrawButtonRow({
        {"左半##fr_l", []{ QueueAutoImportFragment("left"); }},
        {"右半##fr_r", []{ QueueAutoImportFragment("right"); }},
        {"恢复##fr_n", []{ QueueAutoImportFragment(""); }}
    });
}

// 读一个引用类型字段并返回“仍然存活”的对象；任一环节失败都返回 nullptr。
static void* GetAliveFieldObj(void* obj, const char* fieldName) {
    if (!obj || !IsUnityObjAlive((Il2CppObject*)obj)) return nullptr;
    Il2CppClass* cls = il2cpp_object_get_class(obj);
    FieldInfo* field = cls ? il2cpp_class_get_field_from_name(cls, fieldName) : nullptr;
    if (!field) return nullptr;
    void* value = nullptr;
    il2cpp_field_get_value(obj, field, &value);
    return (value && IsUnityObjAlive((Il2CppObject*)value)) ? value : nullptr;
}

// 判断零件是否已有烧痕，字段链为 part.burnMark -> BurnMark.burn。
// 每层都必须判活，否则对已销毁对象读字段会直接崩溃。
static bool PartHasBurnMark(void* part) {
    void* burnMark = GetAliveFieldObj(part, "burnMark");
    return burnMark && GetAliveFieldObj(burnMark, "burn");
}

// UI 展示名。未列出的变量直接回显原始字段名；
// 返回的 name.c_str() 指向入参对象内部，调用方需立即使用（本文件都是如此）。
static const char* FriendlyVarName(const std::string& name) {
    static const std::pair<const char*, const char*> kNames[] = {
        {"width_original", "宽度(原)"},
        {"width_a",        "宽度A"},
        {"width_b",        "宽度B"},
        {"height",         "高度"},
        {"force_percent",  "分离力"},
        {"fuel_percent",   "燃料比例"},
        {"temperature",    "温度"},
    };
    for (const auto& entry : kNames) {
        if (name == entry.first) return entry.second;
    }
    return name.c_str();
}

// ────── 面板主体 ──────
// 每帧调用。窗口隐藏时把命中区标记关掉，防止“隐身窗口”继续拦截触摸。
void DrawPartEditor() {
    if (!g_show_part_editor) { g_hit_part_active = false; return; }
    // 首次调用时扫描贴图包（内部用 static 保证只扫一次）
    EnsureTexturesScanned();
    ImVec2 ds = ImGui::GetIO().DisplaySize;

    // 首次布局：限制在屏幕 95% 内并居中；之后窗口位置/大小由用户拖动决定并回存。
    if (!g_part_editor_inited && ds.x > 0 && ds.y > 0) {
        float w = std::min(g_part_editor_size.x, ds.x * 0.95f);
        float h = std::min(g_part_editor_size.y, ds.y * 0.95f);
        g_part_editor_size = ImVec2(w, h);
        g_part_editor_pos = ImVec2((ds.x - w) / 2.0f, (ds.y - h) / 2.0f);
        g_part_editor_inited = true;
    }

    ImGui::SetNextWindowSize(g_part_editor_size, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowPos(g_part_editor_pos, ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(0.9f);

    if (ImGui::Begin("零件编辑器", &g_show_part_editor)) {
        g_part_editor_pos = ImGui::GetWindowPos();
        g_part_editor_size = ImGui::GetWindowSize();

        // 取当前选中的零件。句柄可能已失效（零件被删除/场景切换），失效即视为未选中。
        void* part = GetCurrentPartSafe();
        if (part && !IsUnityObjAlive((Il2CppObject*)part)) part = nullptr;

        // 用句柄差异检测“换零件”，用于切换后恢复滚动位置。
        const bool is_new_part = (g_currentPartHandle != s_last_part_handle);
        s_last_part_handle = g_currentPartHandle.load();

        if (part) {
            ImGui::TextColored(ImVec4(0, 1, 0, 1), "已选中: 0x%p", part);
            ImGui::TextColored(ImVec4(1, 1, 0, 1), "零件名: %s", g_current_part_name);
            ImGui::Separator();

            // ── 缩放 / 位置 / 旋转 ──
            // 这三类都是虚拟变量（名字以 @ 开头），由 ApplyWriteWithDependencies 分派：
            // @scale_* 与 @rot_z 改写 orientation 结构，@pos_* 改写 Transform。
            if (CollapsingSection("=== 缩放编辑 ===", &g_collapse_part_scale, kSectionColor)) {
                ImGui::TextColored(ImVec4(0, 1, 1, 1), "当前: (%.2f, %.2f)", g_scale_x.load(), g_scale_y.load());
                ImGui::SameLine(); StepEditButton("步长", "#step_scale", g_step_scale);
                DrawAxisEdit("sx", "@scale_x", "X", g_scale_x, g_step_scale, true);
                DrawAxisEdit("sy", "@scale_y", "Y", g_scale_y, g_step_scale, true);
            }

            if (CollapsingSection("=== 位置编辑 ===", &g_collapse_part_pos, kSectionColor)) {
                ImGui::TextColored(ImVec4(0, 1, 1, 1), "当前: (%.2f, %.2f)", g_pos_x.load(), g_pos_y.load());
                ImGui::SameLine(); StepEditButton("步长", "#step_pos", g_step_pos);
                DrawAxisEdit("px", "@pos_x", "X", g_pos_x, g_step_pos, false);
                DrawAxisEdit("py", "@pos_y", "Y", g_pos_y, g_step_pos, false);
            }

            if (CollapsingSection("=== 旋转编辑 ===", &g_collapse_part_rot, kSectionColor)) {
                ImGui::TextColored(ImVec4(0, 1, 1, 1), "当前: %.2f°", g_rot_z.load());
                ImGui::SameLine(); StepEditButton("步长", "#step_rot", g_step_rot);
                DrawAxisEdit("rz", "@rot_z", "Z", g_rot_z, g_step_rot, false);
            }

            // ── 温度 ──
            // 用特殊浮点值表达状态：NaN = 永不烧毁，-Infinity = 正常受热（游戏按此约定判断）。
            if (CollapsingSection("=== 温度 ===", &g_collapse_part_temp, kSectionColor)) {
                DrawTemperatureStatus(g_current_temp);

                DrawButtonRow({
                    {"不烧毁##tempnan", []{ QueueNumericWrite("@temp_nan", 0.0); }},
                    {"恢复正常##tempinf", []{ QueueNumericWrite("@temp_inf", 0.0); }}
                });
            }

            // ── 变量列表 ──
            // g_partVariables 由 ReadVariableList 在主线程重建，这里只读；
            // 加锁是为了避免重建过程中遍历到被清空的 vector。
            if (CollapsingSection("=== 变量 ===", &g_collapse_part_vars, kSectionColor)) {
                StepEditButton("变量步长", "#step_var", g_step_var);

                std::lock_guard<std::mutex> lock(g_varMutex);
                for (size_t i = 0; i < g_partVariables.size(); i++) {
                    auto& v = g_partVariables[i];
                    ImGui::PushID((int)i);
                    ImGui::TextColored(ImVec4(0, 1, 1, 1), "%s = %.4f", FriendlyVarName(v.name), v.value);
                    
                    // 自适应宽度开启时 width_a / width_b 由游戏自动推导，
                    // 手动修改会被立刻覆盖，所以直接禁用这两个按钮。
                    bool isWidthAB = (v.name == "width_a" || v.name == "width_b");
                    bool disableEdit = isWidthAB && !g_adapt_disabled.load();
                    if (disableEdit) ImGui::BeginDisabled();

                    DrawButtonRow({
                        {"-##vm", [&](){ v.value -= g_step_var; QueueNumericWrite(v.name, v.value); }},
                        {"编辑", [&](){ g_edit_idx = (int)i; g_edit_var_name = v.name; snprintf(g_edit_buf, sizeof(g_edit_buf), "%.4f", v.value); g_edit_popup_open = true; }},
                        {"+##vp", [&](){ v.value += g_step_var; QueueNumericWrite(v.name, v.value); }}
                    });

                    if (disableEdit) ImGui::EndDisabled();
                    
                    ImGui::Separator();
                    ImGui::PopID();
                }
                if (g_partVariables.empty()) ImGui::TextColored(ImVec4(1, 0, 0, 1), "无变量");
            }

            // ── 开关变量 ──
            // 入队名加 "b:" 前缀，交给 ApplyWriteWithDependencies 区分 bool 与 double；
            // 写入后会在 2 秒内锁定 UI 值（g_bool_override_until），
            // 因为游戏每帧可能把 bool 重新同步回来，不锁会看到勾选“闪回”。
            if (CollapsingSection("=== 开关变量 ===", &g_collapse_part_bools, kSectionColor)) {
                std::lock_guard<std::mutex> lock(g_varMutex);
                for (size_t i = 0; i < g_boolVariables.size(); i++) {
                    auto& b = g_boolVariables[i];
                    bool v = b.value;
                    ImGui::PushID((int)i + 100000);
                    if (ImGui::Checkbox(b.name.c_str(), &v)) {
                        QueueNumericWrite("b:" + b.name, v ? 1.0 : 0.0);
                    }
                    ImGui::PopID();
                }
                if (g_boolVariables.empty()) ImGui::TextColored(ImVec4(1, 0, 0, 1), "无");
            }

            // ── 字符串变量 ──
            // fragment 改变零件分割方式，走“导出-重导入”流程；
            // 贴图类（shape_tex / shade_tex / color 等）走延迟字符串写入。
            //
            // 1.7 的贴图写入统一由 Variables.cpp 的 TrySetTextureViaSkinModule 处理：
            // 它只把名字写进官方 String_Reference（等价于 SetPattern），由游戏自己的
            // OnColorTextureChange / OnShapeTextureChange 去 Base.partsLoader 全局表
            // 查表并 SetSkin，和 PC 版零件编辑器完全同一条路径。模组不再做
            // “未注册/Redstone/是否在可选列表”之类的拦截。
            if (CollapsingSection("=== 字符串变量 ===", &g_collapse_part_strings, kSectionColor)) {
                std::lock_guard<std::mutex> lock(g_varMutex);
                if (g_textVariables.empty()) {
                    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1), "此零件没有字符串变量");
                } else {
                    for (size_t i = 0; i < g_textVariables.size(); i++) {
                        auto& tv = g_textVariables[i];
                        ImGui::PushID((int)i + 200000);
                        const bool isFragment = (tv.name == "fragment");
                        ImGui::TextColored(ImVec4(0, 1, 1, 1), "%s (%s) = \"%s\"",
                                           tv.name.c_str(), VarKindLabel(tv.name), tv.value.c_str());
                        if (isFragment) {
                            DrawFragmentButtons();
                        } else {
                            // 选具体贴图；写入后由游戏按全局表加载（与 PC 编辑器一致）。
                            if (ImGui::Button("选贴图…##pick", ImVec2(-1, 0))) {
                                s_pickerVarName = tv.name;
                                s_pickerOpen = true;
                            }
                        }
                        ImGui::PopID();
                    }
                    ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1), "贴图包: %zu Color / %zu Shape", g_colorTextureNames.size(), g_shapeTextureNames.size());
                }
            }

            // ── 烧痕 ──
            // 烧痕对象挂在 PartSave.burnMark 上；参数修改后必须调用
            // BurnMark.ApplyEverything 才会重新生成贴花，所以统一置 pending 标记。
            if (CollapsingSection("=== 烧痕 ===", &g_collapse_part_burn, kSectionColor)) {
                if (!PartHasBurnMark(part)) {
                    ImGui::TextColored(ImVec4(0.7f, 0.7f, 0.7f, 1), "此零件无烧痕");
                    if (ImGui::Button("添加烧痕##burn_add", ImVec2(-1, 0))) QueueAutoImportBurns(true);
                } else {
                    ImGui::TextColored(ImVec4(0, 1, 0, 1), "已添加烧痕");
                    DrawBurnEdit("bi", "强度", "@burn_intensity", g_burn_intensity, 0.05f, 0.0f, 1.0f);
                    DrawBurnEdit("ba", "角度", "@burn_angle", g_burn_angle, 5.0f, -360.0f, 360.0f);
                    DrawBurnEdit("bx", "X偏移", "@burn_x", g_burn_x, 0.1f, -2.0f, 2.0f);
                    
                    ImGui::Spacing();
                    DrawButtonRow({
                        {"应用参数##burn_apply", []{ g_pending_burn_apply = true; ShowToast("参数已刷新", 1.5); }},
                        {"移除烧痕##burn_del", []{ QueueAutoImportBurns(false); }}
                    });
                }
            }
        } else {
            // 未选中零件时仍保留窗口，方便用户知道要先在建造界面点选。
            ImGui::TextColored(ImVec4(1, 0, 0, 1), "未选中零件");
            ImGui::TextColored(ImVec4(0.5f, 0.5f, 0.5f, 1), "请在建造界面点击一个零件");
        }

        if (is_new_part && part) ImGui::SetScrollY(s_last_scroll_y);
        if (part) s_last_scroll_y = ImGui::GetScrollY();
    }

    // 把本窗口矩形登记到 TouchManager；必须在 ImGui::End() 之前读取当前位置/尺寸。
    // 漏掉这一步，触摸事件会被游戏优先消费，导致窗口“点不动”。
    RegisterMenuHitbox(g_show_part_editor, &g_hit_part_active,
                       &g_hit_part_x, &g_hit_part_y, &g_hit_part_w, &g_hit_part_h);
    ImGui::End();
}