// ============================================================================
// OverlayRenderer.cpp —— 在建造画面里贴图片覆盖层
// ----------------------------------------------------------------------------
// 负责什么：
//   把用户放在 `<模组目录>/OverlayImages/` 下的图片，作为 SpriteRenderer 挂到
//   游戏建造网格的 Transform 下，从而“贴”在建造视图上，并支持位置/缩放/透明度。
//
// 实现路线（重要）：
//   这里没有直接写 OpenGL ES。做法是运行时创建 Unity 对象：
//     stb_image 解码 → Texture2D → Sprite → GameObject + SpriteRenderer，
//     再 SetParent 到 buildGrid.activeGrid.transform。
//   好处：Unity 自己负责混合、排序与随相机/网格变换；不必管理 GL 状态、
//   着色器与屏幕旋转，也不受分辨率/DPI 影响。
//   代价：必须严格遵循 Unity 对象生命周期（见下面 handle 与延迟销毁）。
//
// 坐标系与单位：
//   - SetParent(gridTrans, false)：worldPositionStays=false，即保持局部坐标语义；
//     之后设置的 localPosition 是相对建造网格的局部坐标，localScale 是相对网格的倍数。
//   - Sprite 默认 pixelsPerUnit=100，所以 scale=1 时图片以“像素/100”为世界单位，
//     面板里的 0.1 步进就是在网格局部空间里微调。
//
// 生命周期与坑：
//   1) 所有 il2cpp 对象都可能被 GC 回收，使用前必须 IsUnityObjAlive。
//   2) 对仍在使用的对象调用 il2cpp_gchandle_new(obj, true) 做 pin，防止 GC 移动/回收；
//      但 Unity 侧 Object.Destroy 是延迟到帧末的，handle 不能立刻 free——
//      这里用“泄漏列表”与“延迟销毁队列”两种策略规避 UAF。
//   3) 退出/切换相机时需要重建，旧对象先隐藏再重建，避免一帧内出现两份。
//   4) 所有函数都假定运行在 Unity 主线程（由 hook_GridSizeUpdate 的 OverlayTick 驱动）。
// ============================================================================
#include "OverlayRenderer.h"
#include "Common.h"
#include "Log.h"
#include "PartOps.h"
#include "ObfuscatedNames.h"
#include <cstring>
#include <cstdio>
#include <mutex>
#include <atomic>
#include <algorithm>
#include <strings.h>
#include <dirent.h>
#include <sys/stat.h>
#include <sys/types.h>

#include "stb_image.h"
#include "PathUtils.h"

std::vector<OverlayInstance> g_overlays;
std::vector<std::string> g_overlayImageNames;
std::vector<std::string> g_overlayImagePaths;

// 图片目录固定在模组数据区，避免受 Android 存储权限/路径变化影响。
static std::string OverlayDir() {
    return SFSMod::GetModPath("OverlayImages");
}

extern bool IsUnityObjAlive(Il2CppObject* obj);

namespace {

std::mutex g_refMutex;
std::atomic<bool> g_rebuildRequest{false};

// 已 pin 的 handle，超过上限丢最老（不主动 free，避免 UAF）
// 为什么宁可不 free：Unity 对象销毁是异步的，且原生侧可能还留着引用；
// 误 free 会导致 GC 提前回收对象，后续访问直接崩。泄漏上限 4096 是可接受的代价。
std::vector<Il2CppGCHandle> g_leakedHandles;
static const size_t kMaxLeakedHandles = 4096;

void PushLeakedHandle(Il2CppGCHandle h) {
    if (!h) return;
    if (g_leakedHandles.size() >= kMaxLeakedHandles) {
        g_leakedHandles.erase(g_leakedHandles.begin());
    }
    g_leakedHandles.push_back(h);
}

// 延迟销毁队列：Object.Destroy 是异步的，handle 必须等几帧再 free
// delayFrames 是倒计时的“帧数”，OverlayTick 每帧减一；减到 0 才真正释放 handle，
// 确保 Unity 已经完成本帧的销毁流程，不会再回调这些对象。
struct PendingDestroy {
    Il2CppGCHandle goHandle = nullptr;
    Il2CppGCHandle transHandle = nullptr;
    Il2CppGCHandle srHandle = nullptr;
    Il2CppGCHandle camTransHandle = nullptr;
    int delayFrames = 0;
};
std::vector<PendingDestroy> g_pendingDestroys;

Il2CppClass* s_gameObjectCls = nullptr;
Il2CppClass* s_transformCls = nullptr;
Il2CppClass* s_spriteRendererCls = nullptr;
Il2CppClass* s_rendererCls = nullptr;
Il2CppClass* s_spriteCls = nullptr;
Il2CppClass* s_texture2DCls = nullptr;
Il2CppClass* s_color32Cls = nullptr;
Il2CppClass* s_objectCls = nullptr;

// Unity 基础类的 il2cpp Class 指针。反射调用（AddComponent/Sprite.Create 等）需要
// 类或类型对象，缓存后避免每帧跨程序集搜索。
void InitClasses() {
    if (!s_gameObjectCls)    s_gameObjectCls    = FindClassByNameAcrossAssemblies("GameObject");
    if (!s_transformCls)     s_transformCls     = FindClassByNameAcrossAssemblies("Transform");
    if (!s_spriteRendererCls)s_spriteRendererCls= FindClassByNameAcrossAssemblies("SpriteRenderer");
    if (!s_rendererCls)      s_rendererCls      = FindClassByNameAcrossAssemblies("Renderer");
    if (!s_spriteCls)        s_spriteCls        = FindClassByNameAcrossAssemblies("Sprite");
    if (!s_texture2DCls)     s_texture2DCls     = FindClassByNameAcrossAssemblies("Texture2D");
    if (!s_color32Cls)       s_color32Cls       = FindClassByNameAcrossAssemblies("Color32");
    if (!s_objectCls)        s_objectCls        = FindClassByNameAcrossAssemblies("Object");
}

// 建造相机的取法：BuildOrientation.main（静态单例）
//   → main.buildCamera（相机控制器）
//   → controller.cameraManager
//   → cameraManager.camera（真正的 Camera）。
// 逐层反射并判空；任一层缺失就返回 nullptr（例如不在建造场景）。
Il2CppObject* GetBuildCamera() {
    static Il2CppClass* s_obfCls = nullptr;
    if (!s_obfCls) {
        s_obfCls = FindClassByNameAcrossAssemblies(OBF_BuildOrientation);
        if (!s_obfCls) return nullptr;
    }
    FieldInfo* mainField = il2cpp_class_get_field_from_name(s_obfCls, OBF_FIELD_MAIN);
    if (!mainField) return nullptr;
    Il2CppObject* mainObj = nullptr;
    il2cpp_field_static_get_value(mainField, &mainObj);
    if (!mainObj) return nullptr;

    FieldInfo* bcField = il2cpp_class_get_field_from_name(s_obfCls, OBF_FIELD_BUILD_CAMERA);
    if (!bcField) return nullptr;
    Il2CppObject* controller = nullptr;
    il2cpp_field_get_value(mainObj, bcField, &controller);
    if (!controller) return nullptr;

    Il2CppClass* ctrlCls = il2cpp_object_get_class(controller);
    if (!ctrlCls) return nullptr;
    FieldInfo* cmField = il2cpp_class_get_field_from_name(ctrlCls, OBF_FIELD_CAMERA_MANAGER);
    if (!cmField) return nullptr;
    Il2CppObject* camMgr = nullptr;
    il2cpp_field_get_value(controller, cmField, &camMgr);
    if (!camMgr) return nullptr;

    Il2CppClass* cmCls = il2cpp_object_get_class(camMgr);
    if (!cmCls) return nullptr;
    FieldInfo* camField = il2cpp_class_get_field_from_name(cmCls, OBF_FIELD_CAMERA);
    if (!camField) return nullptr;
    Il2CppObject* cam = nullptr;
    il2cpp_field_get_value(camMgr, camField, &cam);
    return cam;
}

// 取当前活动网格的 Transform，作为覆盖层的父节点：
//   BuildManager 单例 → buildGrid → activeGrid → get_transform()。
// 挂到它下面之后，图片会跟随建造网格一起平移/旋转/缩放，视觉上像贴在图纸上。
Il2CppObject* GetActiveGridTransform() {
    if (!cachedBuildManagerClass || !cachedInstanceField) return nullptr;
    Il2CppObject* stateMain = nullptr;
    il2cpp_field_static_get_value(cachedInstanceField, &stateMain);
    if (!stateMain) return nullptr;

    FieldInfo* gridField = il2cpp_class_get_field_from_name(cachedBuildManagerClass, OBF_FIELD_BUILD_GRID);
    if (!gridField) return nullptr;
    Il2CppObject* buildGrid = nullptr;
    il2cpp_field_get_value(stateMain, gridField, &buildGrid);
    if (!buildGrid) return nullptr;

    Il2CppClass* bgCls = il2cpp_object_get_class(buildGrid);
    if (!bgCls) return nullptr;
    FieldInfo* agField = il2cpp_class_get_field_from_name(bgCls, OBF_FIELD_ACTIVE_GRID);
    if (!agField) return nullptr;
    Il2CppObject* activeGrid = nullptr;
    il2cpp_field_get_value(buildGrid, agField, &activeGrid);
    if (!activeGrid) return nullptr;

    Il2CppClass* agCls = il2cpp_object_get_class(activeGrid);
    if (!agCls) return nullptr;
    MethodInfo* getTrans = il2cpp_class_get_method_from_name(agCls, "get_transform", 0);
    if (!getTrans) return nullptr;
    Il2CppException* ex = nullptr;
    return (Il2CppObject*)il2cpp_runtime_invoke(getTrans, activeGrid, nullptr, &ex);
}

// 安全地切换 GameObject 激活状态。对已销毁对象调用 SetActive 会抛异常甚至崩，
// 所以先判空并 IsUnityObjAlive。
void SafeSetActive(Il2CppObject* go, bool active) {
    if (!go || !s_gameObjectCls) return;
    if (!IsUnityObjAlive(go)) return;
    MethodInfo* setActive = il2cpp_class_get_method_from_name(s_gameObjectCls, "SetActive", 1);
    if (setActive) {
        bool arg = active;
        void* args[1] = { &arg };
        il2cpp_runtime_invoke(setActive, go, args, nullptr);
    }
}

// 隐藏（相机切换等复用场景）：剥离父节点 + 停用 + 雪藏 handle
// 不 Destroy：相机切换后网格可能还在，只是当前视图不显示；下次重建可以少创建对象。
// SetParent(null, false) 先在局部坐标下脱离，再停用，避免被父节点一起销毁。
void HideInstance(OverlayInstance& inst) {
    if (inst.refs.gameObject) {
        SafeSetActive(inst.refs.gameObject, false);

        if (inst.refs.transform) {
            Il2CppClass* tc = il2cpp_object_get_class(inst.refs.transform);
            if (!tc) tc = s_transformCls;
            if (tc) {
                if (MethodInfo* setParent = il2cpp_class_get_method_from_name(tc, "SetParent", 2)) {
                    bool falseVal = false;
                    void* spArgs[2] = { nullptr, &falseVal };
                    Il2CppException* ex = nullptr;
                    il2cpp_runtime_invoke(setParent, inst.refs.transform, spArgs, &ex);
                }
            }
        }

        PushLeakedHandle(inst.refs.goHandle);
        PushLeakedHandle(inst.refs.transHandle);
        PushLeakedHandle(inst.refs.srHandle);
        PushLeakedHandle(inst.refs.camTransHandle);

        inst.refs = OverlayRefs();
    }
}

// 真正销毁（删除图）：Destroy + 延迟释放 handle
// 顺序：先停用/脱父，再 Object.Destroy，最后把 handle 放进延迟队列（10 帧后释放）。
// 立即 free handle 的风险是 GC 在 Unity 完成销毁前回收对象，导致原生指针悬空。
void DestroyInstance(OverlayInstance& inst) {
    if (!inst.refs.gameObject) { inst.refs = OverlayRefs(); return; }

    SafeSetActive(inst.refs.gameObject, false);

    if (inst.refs.transform) {
        Il2CppClass* tc = il2cpp_object_get_class(inst.refs.transform);
        if (!tc) tc = s_transformCls;
        if (tc) {
            if (MethodInfo* setParent = il2cpp_class_get_method_from_name(tc, "SetParent", 2)) {
                bool fv = false;
                void* a[2] = { nullptr, &fv };
                il2cpp_runtime_invoke(setParent, inst.refs.transform, a, nullptr);
            }
        }
    }

    if (s_objectCls) {
        MethodInfo* destroy = il2cpp_class_get_method_from_name(s_objectCls, "Destroy", 1);
        if (destroy) {
            void* a[1] = { inst.refs.gameObject };
            il2cpp_runtime_invoke(destroy, nullptr, a, nullptr);
        }
    }

    PendingDestroy pd;
    pd.goHandle       = inst.refs.goHandle;
    pd.transHandle    = inst.refs.transHandle;
    pd.srHandle       = inst.refs.srHandle;
    pd.camTransHandle = inst.refs.camTransHandle;
    pd.delayFrames    = 10;
    g_pendingDestroys.push_back(pd);

    inst.refs = OverlayRefs();
}

// 构建单个覆盖层实例。步骤与注意点：
//   1) 先取网格 Transform；没有网格（不在建造场景）就无法定位，直接失败；
//   2) stb_image 解码为 RGBA（强制 4 通道，后续与 Color32 布局一致）；
//      限制 2048x2048 与总像素 1M，防止大图一次性分配把进程撑爆；
//   3) Texture2D + Color32[]：Unity 纹理原点在左下，而图片文件首行是顶部，
//      所以按行上下翻转后再 SetPixels32，否则图会上下颠倒；
//   4) Sprite.Create(tex, rect, pivot)：pivot=(0.5,0.5) 让缩放围绕图片中心；
//   5) GameObject + SpriteRenderer，SetParent 到网格，再设置局部变换与颜色；
//   6) 所有新建对象都 pin 住 handle，避免在后续反射调用之间被 GC 回收。
bool DoRebuildInstance(OverlayInstance& inst) {
    if (inst.imageName.empty()) return false;

    InitClasses();
    if (!s_gameObjectCls || !s_transformCls || !s_spriteRendererCls ||
        !s_spriteCls || !s_texture2DCls) return false;

    Il2CppObject* cam = GetBuildCamera();
    Il2CppObject* gridTrans = GetActiveGridTransform();
    if (!gridTrans) return false;

    std::string imgPath;
    for (size_t i = 0; i < g_overlayImageNames.size(); i++) {
        if (g_overlayImageNames[i] == inst.imageName) {
            imgPath = g_overlayImagePaths[i];
            break;
        }
    }
    if (imgPath.empty()) return false;

    HideInstance(inst);

    Il2CppException* ex = nullptr;

    int w = 0, h = 0, ch = 0;
    // 最后一个参数 4 = 强制输出 RGBA，保证与 Color32 的 4 字节布局一致。
    unsigned char* pixels = stbi_load(imgPath.c_str(), &w, &h, &ch, 4);
    if (!pixels) return false;
    // ★ 尺寸限制，防 OOM
    if (w <= 0 || h <= 0 || w > 2048 || h > 2048 || (long)w * h > 1024 * 1024) {
        stbi_image_free(pixels);
        AddDebugLog("Overlay: image too large %dx%d", w, h);
        return false;
    }

    // ---------- Texture2D ----------
    // il2cpp_object_new 只分配对象，构造函数要另行 runtime_invoke。
    Il2CppObject* tex = il2cpp_object_new(s_texture2DCls);
    if (!tex) { stbi_image_free(pixels); return false; }
    PushLeakedHandle(il2cpp_gchandle_new(tex, true));

    {
        // 优先用 Texture2D(int,int)；没有该重载时退回 (int,int,TextureFormat,bool)。
        MethodInfo* ctor = il2cpp_class_get_method_from_name(s_texture2DCls, ".ctor", 2);
        int iw = w, ih = h;
        if (ctor) {
            void* a[2] = { &iw, &ih };
            il2cpp_runtime_invoke(ctor, tex, a, &ex);
        } else {
            ctor = il2cpp_class_get_method_from_name(s_texture2DCls, ".ctor", 4);
            if (!ctor) {
                stbi_image_free(pixels);
                AddDebugLog("Overlay: Texture2D ctor not found");
                return false;
            }
            int fmt = 4;      // TextureFormat.RGBA32
            bool mip = false; // 覆盖层不需要 mipmap，省内存也避免远处糊
            void* a[4] = { &iw, &ih, &fmt, &mip };
            il2cpp_runtime_invoke(ctor, tex, a, &ex);
        }
        if (ex) { stbi_image_free(pixels); return false; }
    }

    // ---------- Color32 数组 ----------
    if (!s_color32Cls) { stbi_image_free(pixels); return false; }
    Il2CppArray* colorArr = il2cpp_array_new(s_color32Cls, (uintptr_t)w * h);
    if (!colorArr) { stbi_image_free(pixels); return false; }
    PushLeakedHandle(il2cpp_gchandle_new((Il2CppObject*)colorArr, true));

    unsigned char* dst = (unsigned char*)((uintptr_t)colorArr + Layout::kArrayData);
    // 逐行镜像拷贝：源图第 y 行（从顶往下）对应纹理第 (h-1-y) 行（从底往上）。
    // 每像素 4 字节（RGBA），所以行跨度是 w*4。
    for (int y = 0; y < h; y++) {
        memcpy(dst + (size_t)y * w * 4,
               pixels + (size_t)(h - 1 - y) * w * 4,
               (size_t)w * 4);
    }
    stbi_image_free(pixels);

    // 把像素刷进纹理并上传 GPU。Apply() 必须在 SetPixels32 之后调用，
    // 否则显存里仍是空白纹理。
    if (MethodInfo* setPix = il2cpp_class_get_method_from_name(s_texture2DCls, "SetPixels32", 1)) {
        void* a[1] = { colorArr };
        il2cpp_runtime_invoke(setPix, tex, a, &ex);
    }
    if (MethodInfo* apply = il2cpp_class_get_method_from_name(s_texture2DCls, "Apply", 0)) {
        il2cpp_runtime_invoke(apply, tex, nullptr, &ex);
    }

    // ---------- Sprite ----------
    // Sprite.Create(texture, rect, pivot)：rect 用像素尺寸，pivot 为归一化坐标。
    // pivot 取 (0.5,0.5) 表示以图片中心为锚点，缩放/旋转都围绕中心。
    MethodInfo* create = il2cpp_class_get_method_from_name(s_spriteCls, "Create", 3);
    if (!create) { AddDebugLog("Overlay: Sprite.Create not found"); return false; }
    struct RectV { float x, y, w, h; };
    struct V2 { float x, y; };
    RectV rect = { 0.0f, 0.0f, (float)w, (float)h };
    V2 pivot = { 0.5f, 0.5f };
    void* cArgs[3] = { tex, &rect, &pivot };
    ex = nullptr;
    Il2CppObject* sprite = (Il2CppObject*)il2cpp_runtime_invoke(create, nullptr, cArgs, &ex);
    if (ex || !sprite) { AddDebugLog("Overlay: Sprite.Create failed"); return false; }
    PushLeakedHandle(il2cpp_gchandle_new(sprite, true));

    // ---------- GameObject ----------
    // 名字仅用于调试时在 Hierarchy 里辨认。
    Il2CppObject* go = il2cpp_object_new(s_gameObjectCls);
    if (!go) return false;
    Il2CppGCHandle goHandle = il2cpp_gchandle_new(go, true);

    if (MethodInfo* goCtor = il2cpp_class_get_method_from_name(s_gameObjectCls, ".ctor", 1)) {
        Il2CppString* name = il2cpp_string_new("SFSModOverlay");
        void* a[1] = { name };
        il2cpp_runtime_invoke(goCtor, go, a, &ex);
    }

    // ---------- AddComponent(SpriteRenderer) ----------
    // AddComponent 需要的是 System.Type（不是 Il2CppClass）：先取 Il2CppType，
    // 再用 il2cpp_type_get_object 装箱成托管 Type 对象。
    MethodInfo* addComp = il2cpp_class_get_method_from_name(s_gameObjectCls, "AddComponent", 1);
    if (!addComp) { AddDebugLog("Overlay: AddComponent not found"); return false; }
    const Il2CppType* srType = il2cpp_class_get_type(s_spriteRendererCls);
    if (!srType) return false;
    Il2CppObject* srTypeObj = il2cpp_type_get_object(srType);
    if (!srTypeObj) { AddDebugLog("Overlay: srTypeObj null"); return false; }
    void* acArgs[1] = { srTypeObj };
    ex = nullptr;
    Il2CppObject* sr = (Il2CppObject*)il2cpp_runtime_invoke(addComp, go, acArgs, &ex);
    if (ex || !sr) { AddDebugLog("Overlay: AddComponent failed"); return false; }
    Il2CppGCHandle srHandle = il2cpp_gchandle_new(sr, true);

    // ---------- Transform ----------
    MethodInfo* getTrans = il2cpp_class_get_method_from_name(s_gameObjectCls, "get_transform", 0);
    if (!getTrans) return false;
    Il2CppObject* goTrans = (Il2CppObject*)il2cpp_runtime_invoke(getTrans, go, nullptr, &ex);
    if (ex || !goTrans) return false;
    Il2CppGCHandle transHandle = il2cpp_gchandle_new(goTrans, true);

    // ★ SetParent / set_localPosition / set_localScale 用实际类找方法
    // （GameObject 上的 Transform 可能是 RectTransform 等子类，实际类更可靠）。
    Il2CppClass* goTransCls = il2cpp_object_get_class(goTrans);
    if (!goTransCls) goTransCls = s_transformCls;
    if (goTransCls) {
        if (MethodInfo* setParent = il2cpp_class_get_method_from_name(goTransCls, "SetParent", 2)) {
            bool falseVal = false;
            void* spArgs[2] = { gridTrans, &falseVal };
            il2cpp_runtime_invoke(setParent, goTrans, spArgs, &ex);
        }
    }

    struct V3 { float x, y, z; };
    // 挂到网格下并设置局部变换：坐标/缩放都在网格局部空间里，
    // 这样网格怎么动，图片都跟着动，看起来是“贴在图纸上”。
    if (goTransCls) {
        if (MethodInfo* setLP = il2cpp_class_get_method_from_name(goTransCls, "set_localPosition", 1)) {
            V3 pos = { inst.offsetX, inst.offsetY, 0.0f };
            void* a[1] = { &pos };
            il2cpp_runtime_invoke(setLP, goTrans, a, &ex);
        }
        if (MethodInfo* setLS = il2cpp_class_get_method_from_name(goTransCls, "set_localScale", 1)) {
            V3 scl = { inst.scaleX, inst.scaleY, 1.0f };
            void* a[1] = { &scl };
            il2cpp_runtime_invoke(setLS, goTrans, a, &ex);
        }
    }

    // 绑定 Sprite；颜色 alpha 由面板控制，RGB 保持白色，避免给图片染色。
    if (MethodInfo* ss = il2cpp_class_get_method_from_name(s_spriteRendererCls, "set_sprite", 1)) {
        void* a[1] = { sprite };
        il2cpp_runtime_invoke(ss, sr, a, &ex);
    }
    if (MethodInfo* sc = il2cpp_class_get_method_from_name(s_spriteRendererCls, "set_color", 1)) {
        struct C { float r, g, b, a; };
        C col = { 1.0f, 1.0f, 1.0f, inst.alpha };
        void* a[1] = { &col };
        il2cpp_runtime_invoke(sc, sr, a, &ex);
    }
    // sortingOrder=100：确保覆盖层画在普通场景 Sprite 之上；
    // 同一 sortingOrder 内仍按 Unity 的层级/距离规则排序。
    if (MethodInfo* so = il2cpp_class_get_method_from_name(s_rendererCls, "set_sortingOrder", 1)) {
        int order = 100;
        void* a[1] = { &order };
        il2cpp_runtime_invoke(so, sr, a, &ex);
    }

    Il2CppGCHandle camTransHandle = nullptr;
    // 记录当前相机（及其 Transform 的 handle）。覆盖层并不挂在相机下，
    // 记录它只是为了在 OverlayTick 里检测“相机被换掉”并触发重建。
    if (cam && IsUnityObjAlive(cam)) {
        Il2CppClass* camCls = il2cpp_object_get_class(cam);
        if (camCls) {
            if (MethodInfo* ct = il2cpp_class_get_method_from_name(camCls, "get_transform", 0)) {
                Il2CppObject* camTrans = (Il2CppObject*)il2cpp_runtime_invoke(ct, cam, nullptr, &ex);
                if (camTrans) camTransHandle = il2cpp_gchandle_new(camTrans, true);
            }
        }
    }

    inst.refs.gameObject = go;
    // 保存所有引用与 handle，并记下“上次已同步的值”，供 SyncInstanceProperties 做差分。
    inst.refs.transform = goTrans;
    inst.refs.spriteRenderer = sr;
    inst.refs.mountedCamera = cam;
    inst.refs.goHandle = goHandle;
    inst.refs.transHandle = transHandle;
    inst.refs.srHandle = srHandle;
    inst.refs.camTransHandle = camTransHandle;
    inst.refs.lastX = inst.offsetX; inst.refs.lastY = inst.offsetY;
    inst.refs.lastSX = inst.scaleX; inst.refs.lastSY = inst.scaleY;
    inst.refs.lastA = inst.alpha;

    SafeSetActive(go, inst.enabled);
    return true;
}

// 把面板里改动的属性同步到已存在的 Unity 对象。
// 每帧都会被调用，所以先做“差分”：只有真正变化的字段才发反射调用，
// 避免每帧 3 次 runtime_invoke 带来的开销与 GC 压力。
void SyncInstanceProperties(OverlayInstance& inst) {
    if (!inst.refs.transform || !inst.refs.spriteRenderer) return;
    if (!IsUnityObjAlive(inst.refs.transform)) return;
    if (!IsUnityObjAlive(inst.refs.spriteRenderer)) return;

    bool needPos   = (inst.offsetX != inst.refs.lastX) || (inst.offsetY != inst.refs.lastY);
    bool needScale = (inst.scaleX != inst.refs.lastSX) || (inst.scaleY != inst.refs.lastSY);
    bool needA     = (inst.alpha != inst.refs.lastA);
    if (!needPos && !needScale && !needA) return;

    Il2CppException* ex = nullptr;
    struct V3 { float x, y, z; };
    Il2CppClass* tc = il2cpp_object_get_class(inst.refs.transform);
    if (!tc) tc = s_transformCls;

    if (needPos && tc) {
        if (MethodInfo* setLP = il2cpp_class_get_method_from_name(tc, "set_localPosition", 1)) {
            V3 p = { inst.offsetX, inst.offsetY, 0.0f };
            void* a[1] = { &p };
            il2cpp_runtime_invoke(setLP, inst.refs.transform, a, &ex);
        }
        inst.refs.lastX = inst.offsetX; inst.refs.lastY = inst.offsetY;
    }
    if (needScale && tc) {
        if (MethodInfo* ls = il2cpp_class_get_method_from_name(tc, "set_localScale", 1)) {
            V3 s = { inst.scaleX, inst.scaleY, 1.0f };
            void* a[1] = { &s };
            il2cpp_runtime_invoke(ls, inst.refs.transform, a, &ex);
        }
        inst.refs.lastSX = inst.scaleX; inst.refs.lastSY = inst.scaleY;
    }
    if (needA) {
        if (MethodInfo* sc = il2cpp_class_get_method_from_name(s_spriteRendererCls, "set_color", 1)) {
            struct C { float r, g, b, a; };
            C c = { 1.0f, 1.0f, 1.0f, inst.alpha };
            void* a[1] = { &c };
            il2cpp_runtime_invoke(sc, inst.refs.spriteRenderer, a, &ex);
        }
        inst.refs.lastA = inst.alpha;
    }
}

} // namespace

// 扫描图片目录。ListFilesFull 只返回指定扩展名的完整路径且已排序，
// 这里再拆出文件名用于 UI 显示；完整路径用于加载。
void OverlayScanImages() {
    g_overlayImageNames.clear();
    g_overlayImagePaths.clear();
    std::string dir = OverlayDir();
    SFSMod::EnsureDirRecursive(dir);
    // 通用存储工具：按图片扩展名过滤、返回完整路径（已排序）
    for (const auto& full : SFSMod::ListFilesFull(dir, {".png", ".jpg", ".jpeg", ".webp"})) {
        size_t slash = full.find_last_of('/');
        g_overlayImageNames.push_back(slash == std::string::npos ? full : full.substr(slash + 1));
        g_overlayImagePaths.push_back(full);
    }
}

// 只扫描一次：图片目录在运行期通常不变化，需要刷新时由面板的“重新扫描”显式调用。
static bool s_scannedOnce = false;
void OverlayEnsureScanned() {
    if (s_scannedOnce) return;
    s_scannedOnce = true;
    OverlayScanImages();
}

// 新增一张覆盖层：只记录“图片名 + 默认参数”，真正的 Unity 对象在
// OverlayTick 里按需重建（因为这里可能在 UI 线程被调用，不能直接建对象）。
void OverlayAdd(const char* fileName) {
    if (!fileName) return;
    std::lock_guard<std::mutex> lk(g_refMutex);
    OverlayInstance inst;
    inst.imageName = fileName;
    g_overlays.push_back(inst);
    OverlayRebuildRequest();
}

// 删除单张：先把对应 Unity 对象销毁，再从列表移除。
// 注意这里不请求重建：其它实例不受影响，无需整体重刷。
void OverlayRemove(int index) {
    std::lock_guard<std::mutex> lk(g_refMutex);
    if (index >= 0 && index < (int)g_overlays.size()) {
        DestroyInstance(g_overlays[index]);
        g_overlays.erase(g_overlays.begin() + index);
    }
}

// 清空全部：逐个销毁后清列表。
void OverlayRemoveAll() {
    std::lock_guard<std::mutex> lk(g_refMutex);
    for (auto& inst : g_overlays) DestroyInstance(inst);
    g_overlays.clear();
}

// 显隐切换：只改 enabled 并同步 SetActive；对象保留，下次显示无需重建。
void OverlaySetVisible(int index, bool visible) {
    std::lock_guard<std::mutex> lk(g_refMutex);
    if (index >= 0 && index < (int)g_overlays.size()) {
        g_overlays[index].enabled = visible;
        if (g_overlays[index].refs.gameObject) {
            SafeSetActive(g_overlays[index].refs.gameObject, visible);
        }
    }
}

// 请求重建：用原子标志延迟到下一帧的主线程 OverlayTick 执行，
// 这样 UI 线程不会直接创建 Unity 对象。
void OverlayRebuildRequest() { g_rebuildRequest.store(true); }

// 覆盖层每帧更新（由 BuildHooks 的主线程心跳调用）。执行顺序有依赖：
//   1) 先倒计时并释放延迟销毁的 handle（早于新建，避免同一帧句柄表膨胀）；
//   2) 等建造相机出现（首次进入建造界面时可能还没加载完）；
//   3) 有重建请求就整体重建一遍；重建后本帧不再做增量同步；
//   4) 检测相机被替换（切换视角/重载场景）→ 隐藏旧对象并按新相机重建；
//   5) 最后做属性差分同步（位置/缩放/透明度）。
void OverlayTick() {
    // ★ 先处理延迟销毁的 handle
    for (auto it = g_pendingDestroys.begin(); it != g_pendingDestroys.end(); ) {
        if (--it->delayFrames <= 0) {
            if (it->goHandle)       il2cpp_gchandle_free(it->goHandle);
            if (it->transHandle)    il2cpp_gchandle_free(it->transHandle);
            if (it->srHandle)       il2cpp_gchandle_free(it->srHandle);
            if (it->camTransHandle) il2cpp_gchandle_free(it->camTransHandle);
            it = g_pendingDestroys.erase(it);
        } else ++it;
    }

    if (!il2cpp_ready) return;

    static bool s_firstInitDone = false;
    if (!s_firstInitDone) {
        // 相机没出来之前重建必然失败（拿不到 grid transform），所以先等。
        if (GetBuildCamera()) {
            s_firstInitDone = true;
            if (!g_overlays.empty()) g_rebuildRequest.store(true);
        }
    }

    if (g_rebuildRequest.exchange(false)) {
        std::lock_guard<std::mutex> lk(g_refMutex);
        for (auto& inst : g_overlays) DoRebuildInstance(inst);
        return;
    }

    Il2CppObject* curCam = GetBuildCamera();
    bool camChanged = false;
    {
        // 只要有一个实例记录的相机与当前相机不同，就认为整个场景换了相机。
        // 此时旧对象所在的层级可能已失效，统一隐藏后按新网格重建。
        std::lock_guard<std::mutex> lk(g_refMutex);
        for (auto& inst : g_overlays) {
            if (inst.refs.gameObject && inst.refs.mountedCamera) {
                if (curCam != inst.refs.mountedCamera) camChanged = true;
            }
        }
        if (camChanged) {
            for (auto& inst : g_overlays) {
                HideInstance(inst);
                DoRebuildInstance(inst);
            }
        }
    }

    {
        std::lock_guard<std::mutex> lk(g_refMutex);
        for (auto& inst : g_overlays) SyncInstanceProperties(inst);
    }
}