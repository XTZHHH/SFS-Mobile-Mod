#pragma once
#include <cstdint>

enum class AutoTransferPhase {
    IDLE = 0,
    PLAN,          // 计算转移窗口
    WAIT_WINDOW,   // 轨道加速等待出发时刻
    PRE_ALIGN,     // 停车加速、对准顺行
    BURN_MAIN,     // 转移主燃烧（优先按游戏预测月心轨道闭环）
    CRUISE,        // 滑行/加速等待进入月球 SOI
    SUCCESS,       // 实际进入月球 SOI
    CIRC_MOON,     // 进入月球后逆速圆化，把远月点压到近月点
    ABORT,         // 中止（保留错误信息）
    CLEANUP        // 交还控制（两拍收尾）
};

struct AutoTransferPreview {
    bool valid = false;
    bool dvSufficient = false;
    bool automationEnabled = false;
    double departureTime = 0.0;
    double ignitionTime = 0.0;
    double flightTime = 0.0;
    double deltaV = 0.0;
    double burnTime = 0.0;
    double halfBurnTime = 0.0;
    double startRadius = 0.0;
    double targetRadius = 0.0;
    char reason[192]{};
};

// 月球圆化实时信息（面板显示用）。
struct AutoTransferCircInfo {
    bool  valid = false;        // 已有圆化计划
    bool  burning = false;      // 已点火
    bool  aligned = false;      // 姿态已对准（误差≤5°）
    float periapsisKm = 0.0f;
    float apoapsisKm = 0.0f;
    float targetRotation = 0.0f;
    float currentRotation = 0.0f;
    float errorDeg = 0.0f;
    float twrLimit = 0.0f;
    float dvTotal = 0.0f;
    float dvUsed = 0.0f;
    float timeToIgnition = 0.0f;
    char  note[96]{};
};

void AutoTransfer_Init();
void AutoTransfer_Tick(void* rocket);

bool AutoTransfer_Start();
void AutoTransfer_Stop();

bool AutoTransfer_IsActive();
bool AutoTransfer_IsAutomationEnabled();

// 点火前提前多少秒停止加速并开始转向（与自动入轨的提前点火时间相互独立）。
void  AutoTransfer_SetAlignLeadSeconds(float seconds);
float AutoTransfer_GetAlignLeadSeconds();
// 面板用：按当前姿态误差估算的转向耗时、以及“停加速点距窗口多少秒”
// （= 点火提前量 + max(玩家设定转向, 估算转向)）。
float AutoTransfer_GetAlignEstimateSeconds();
float AutoTransfer_GetStopAdvanceSeconds();
AutoTransferCircInfo AutoTransfer_GetCircInfo();
AutoTransferPhase AutoTransfer_GetPhase();
const char* AutoTransfer_GetPhaseName(AutoTransferPhase phase);
AutoTransferPreview AutoTransfer_GetPreview();
const char* AutoTransfer_GetLastError();

// 燃烧 HUD 数据（渲染线程只读）。对准/主燃烧阶段返回有效值，否则返回 -1。
// 总量取自已冻结的计划（燃烧中不再变化），剩余量按实时世界时/速度推算。
float AutoTransfer_GetBurnTotalTime();
float AutoTransfer_GetBurnRemainingTime();
float AutoTransfer_GetBurnTotalDV();
float AutoTransfer_GetBurnRemainingDV();
float AutoTransfer_GetBurnCurrentAngle();   // 当前火箭姿态角（世界角 °）
