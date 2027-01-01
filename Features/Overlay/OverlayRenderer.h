// ============================================================================
// OverlayRenderer.h —— 图片覆盖层的运行时表示与操作接口
// ----------------------------------------------------------------------------
// 数据分两层：
//   OverlayInstance —— 用户可见的“一张图”：图片名 + 位置/缩放/透明度 + 运行时引用；
//   OverlayRefs     —— 该实例对应的 Unity 对象指针与 GC handle，以及“上次已同步值”。
// 所有 Unity 对象都由 OverlayTick 在主线程创建/销毁；UI 线程只修改值并请求重建。
// 坑：refs 里的指针可能随时被 Unity 销毁，使用前必须 IsUnityObjAlive。
// ============================================================================
#pragma once
#include <string>
#include <vector>

struct Il2CppObject;

struct OverlayRefs {
    // Unity 对象指针（非拥有者语义，生命周期由 Unity 管理）。
    Il2CppObject* gameObject = nullptr;
    Il2CppObject* transform = nullptr;
    Il2CppObject* spriteRenderer = nullptr;
    // 创建该实例时绑定的相机，用于检测相机切换。
    Il2CppObject* mountedCamera = nullptr;
    // GC handle：pin 住对象防止被回收；销毁时延迟释放（见 OverlayRenderer.cpp）。
    void* goHandle = nullptr, *transHandle = nullptr, *srHandle = nullptr, *camTransHandle = nullptr;
    
    // 上次已同步到 Unity 的值。初值 -99999 是“绝不相等”的哨兵，
    // 保证第一次 SyncInstanceProperties 一定会写入一次。
    float lastX = -99999, lastY = -99999;
    float lastSX = -99999, lastSY = -99999;
    float lastA = -99999;
};

struct OverlayInstance {
    bool enabled = true;         // 是否显示（对应 GameObject.SetActive）
    std::string imageName;       // 只存文件名，加载时再查 g_overlayImagePaths
    // 局部坐标（网格空间）与缩放倍数；alpha 为 Sprite 颜色透明度。
    float offsetX = 0.0f;
    float offsetY = 0.0f;
    float scaleX = 1.0f;
    float scaleY = 1.0f;
    float alpha = 1.0f;
    
    OverlayRefs refs;
};

// 全局实例表与扫描结果（名字用于下拉显示，路径用于加载，二者按索引对应）。
extern std::vector<OverlayInstance> g_overlays;
extern std::vector<std::string> g_overlayImageNames;
extern std::vector<std::string> g_overlayImagePaths;

// 重新扫描图片目录；EnsureScanned 只在首次调用时真正扫描。
void OverlayScanImages();
void OverlayEnsureScanned();

// 增删/显隐/重建请求。均为线程安全（内部加 g_refMutex），但不会立刻创建 Unity 对象。
void OverlayAdd(const char* fileName);
void OverlayRemove(int index);
void OverlayRemoveAll(); // ★ 新增：全部清空
void OverlaySetVisible(int index, bool visible);
void OverlayRebuildRequest();

// 每帧主线程更新：重建、相机切换检测、属性同步、延迟句柄释放。
void OverlayTick();