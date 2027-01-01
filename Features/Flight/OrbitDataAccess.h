#pragma once
#include <cstdint>

struct OrbitVec2View {
    double x = 0.0;
    double y = 0.0;
};

// Orbit 根数快照。字段名与 1.7 手机版 Orbit.cs 一致，全部由反射按名读取。
// 有了这组根数，月球在任意时刻的位置可以本地用开普勒方程算出，
// 不再依赖“地图打开且时间加速中才会刷新”的 MapNavigation.window。
struct OrbitElementsView {
    double sma = 0.0;                 // 半长轴 m
    double ecc = 0.0;                 // 偏心率
    double slr = 0.0;                 // 半通径
    double arg = 0.0;                 // 近地点幅角 rad
    double meanMotion = 0.0;          // 平均角速度 rad/s
    double period = 0.0;              // 周期 s
    double periapsisPassageTime = 0.0;// 过近地点时刻（世界时间）
    double orbitStartTime = 0.0;
    double orbitEndTime = 0.0;
    int direction = 1;                // +1 顺行 / -1 逆行（已按世界坐标叉积校正）
    int rawDirection = 1;             // 游戏 direction 字段原值（未校正，未经采样覆盖）
    int pathType = -1;                // 0=Eternal 1=Escape 2=Encounter（仅诊断用）
    bool valid = false;
};

struct OrbitDataSnapshot {
    uint64_t serial = 0;
    bool locationValid = false;
    bool windowValid = false;
    bool targetValid = false;
    bool targetOrbitValid = false;
    bool predictionValid = false;
    bool encountersTarget = false;
    bool predictedCaptureValid = false;   // 已读到游戏预测的月心轨迹段
    bool predictionFromMapPlayer = false;  // 预测来自地图 UI 的 MapPlayer.Trajectory
    double predictedPeriapsisHeight = 0.0; // 游戏预测近月点高度 m
    double predictedCaptureEcc = 0.0;
    int predictedCaptureDirection = 0;     // 相对月球公转：+1顺向，-1逆向
    int predictedCapturePathIndex = -1;
    double predictedCaptureStartTime = 0.0;   // 该月心段的时间区间，用于识别“预测过期”
    double predictedCaptureEndTime = 0.0;
    bool automationVerified = false;
    bool mapTargetValid = false;      // 原版地图 target 字段是否读到
    bool mapTargetIsMoon = false;     // 地图目标是否就是月球（决定原生窗口能否使用）
    double time = 0.0;
    double departureTime = 0.0;       // 原生窗口时刻（供时间控制“跳到转移窗口”使用）
    double targetOrbitRadius = 0.0;
    double currentMu = 0.0;
    double currentSOI = 0.0;
    double targetSOI = 0.0;
    double targetMu = 0.0;
    double targetRadius = 0.0;
    double encounterTime = 0.0;
    double currentRadius = 0.0;       // 飞船当前地心距 m
    double currentAngularRate = 0.0;  // 飞船当前角速度 rad/s（带绕行方向）
    OrbitVec2View position{};
    OrbitVec2View velocity{};
    OrbitElementsView targetElements; // 目标天体绕母星的轨道根数
    void* currentPlanet = nullptr;
    void* currentParent = nullptr;
    void* targetPlanet = nullptr;
    void* targetParent = nullptr;
    int currentPathCount = 0;
    int targetPathCount = 0;
    char currentBody[64]{};
    char targetBody[64]{};
    char status[160]{};
};

void OrbitData_Init();
void OrbitData_Tick(void* rocket);
OrbitDataSnapshot OrbitData_GetSnapshot();

// 用目标天体的轨道根数算它在 worldTime 时刻的位置（相对母星）。
bool OrbitData_EvalTargetPosition(double worldTime, OrbitVec2View& outPosition);

// 目标卫星由 g_transfer_target_name（菜单选择，空=跟随地图/自动）决定，
// 这里只提供当前天体卫星列表供菜单显示。
int  OrbitData_GetSatelliteCount();       // 当前天体的卫星数量（按 satellites 数组）
// 按半径降序列出当前天体的卫星名（与下标一致的顺序），返回实际个数。
int  OrbitData_GetSatelliteNames(char out[][64], int max);
