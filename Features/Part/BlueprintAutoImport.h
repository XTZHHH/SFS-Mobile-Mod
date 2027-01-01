// BlueprintAutoImport.h —— “导出-改-重导入”流程的外部接口。
// Queue* 由 UI 线程调用（加锁入队）；两个 Process* 必须由主线程每帧调用：
// 前者做导出并延迟 30 帧，后者真正执行导入与网格刷新。
#pragma once
#include "Common.h"

void QueueAutoImportFragment(const char* fragment);
void QueueAutoImportBurns(bool enable);
void ProcessAutoImport_MainThread();
void ProcessDelayedStartImport_MainThread();