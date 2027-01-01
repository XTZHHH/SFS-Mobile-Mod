// MenuPartEditor.h —— 零件编辑器面板入口。
// DrawPartEditor() 由 UI 主循环每帧调用；函数内部自行判断 g_show_part_editor，
// 并把窗口矩形登记到 TouchManager，否则触摸会被游戏吞掉。
#pragma once

void DrawPartEditor();