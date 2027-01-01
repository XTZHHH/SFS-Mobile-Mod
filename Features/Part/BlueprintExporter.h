// BlueprintExporter.h —— 把选中零件导出为蓝图文本。
// 输出的 Blueprint.txt 是 JSON，结构见 BlueprintExporter.cpp 文件头；
// fragmentOverride 非空时会在导出时覆盖零件分段字段。
#pragma once
#include <string>

// 只导出选中零件（fragment 可选覆盖）
bool ExportSelectedParts(const std::string& fileName,
                         const char* fragmentOverride = nullptr);