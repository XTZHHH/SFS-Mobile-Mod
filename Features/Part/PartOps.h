// PartOps.h —— 零件读写层接口。
// 上层 UI 只负责把“变量名 + 新值”放入队列，由主线程调用
// ApplyWriteWithDependencies 分派到各 Apply* / 宽度 / 烧痕函数。
// 所有裸指针参数都在受控的主线程 tick 中使用，并需先判活。
#pragma once
#include "Common.h"
#include "Il2CppUtils.h"

void ApplyWriteWithDependencies(const std::string& name, double newValue);

// 主线程写入队列：QueueMainWrite 可在任意线程调用；
// DrainMainWrites 必须在 Unity 主线程（hook_GridSizeUpdate）里调用。
void QueueMainWrite(const std::string& name, double value);
void DrainMainWrites();
void DoRefresh(void* part, Il2CppClass* pc, bool includeInitialize);
// 贴图写入后置位：本次 tick 跳过 DoRefresh（RegenerateMesh 在 hook 里会崩），
// 由游戏在重新选中零件时按新贴图重建。由 Variables.cpp 定义/置位。
extern bool g_texture_write_skip_refresh;
bool TryReadPartPos(void* part, Il2CppClass* pc, void* tr, Il2CppClass* tc);
bool TryReadPartOrientation(void* part, Il2CppClass* pc);
float ReadPartTemperature(void* part);
void ApplyTempWrite(const std::string& name, double newValue);

// 以下声明保留（实现在 Il2CppUtils.cpp，PartOps.h 只是转发出来）
FieldInfo* FindFieldInHierarchy(Il2CppClass* klass, const char* name);

void* GetWidthWByIndex(int idx);
void WriteSingleWidth(int wIdx, const char* tag, double newValue);
void* FindWidthRuntimeByPart(void* part, int wIdx);
void LockWidthOfPart(void* part, int wIdx, double value);
void ClearLocksOfPart(void* part);
void ClearAllLocks();
bool CheckAndRelockWidthsOfPart(void* part);
void RestoreLocksOfGrid(void* partGrid);
void AutoLockIfTrapezoid(void* partGrid);
void InitNewPartsWidth(void* partGrid);

// 防棍与同步机制
void FixWidthSinglePart(void* part);
void FixWidthsForGrid(void* partGrid);

void QueueFragmentWrite(const std::string& value);
void ProcessPendingFragmentWrites();
void TryInstallSplitHook();
void FragmentMainThreadTick();

Il2CppClass* FindClassByNameAcrossAssemblies(const char* targetName);
Il2CppClass* FindBuildStateClass();

// 烧痕
bool ApplyBurnsToPartSave(void* partSave);
void RemoveBurnsFromPartSave(void* partSave);
void ApplyBurnParamsToPart(void* part);

void ForceAlignWidthsForGrid(void* partGrid);