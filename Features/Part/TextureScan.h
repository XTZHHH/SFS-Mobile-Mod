// TextureScan.h —— 贴图包扫描接口与结果表。
// 三个全局 vector 分别对应 Color / Shadow / Shape 贴图，绝不能交叉使用：
// 游戏变量 color_tex 只接受 Color 表里的名字，shape_tex/shade_tex 只接受 Shape 表。
#pragma once
#include <string>
#include <vector>

void ScanTexturePacks();
void EnsureTexturesScanned();

extern std::vector<std::string> g_colorTextureNames;
extern std::vector<std::string> g_shadowTextureNames;
extern std::vector<std::string> g_shapeTextureNames;