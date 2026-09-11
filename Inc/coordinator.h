#ifndef __COORDINATOR_H
#define __COORDINATOR_H

#include "pc_protocol.h"

/* ================================================================
 * coordinator — 协同动作编排
 *
 *   将 arm_json 和 hand_modbus 组合成完整的动作序列
 *   main.c 收到 PC 指令后调用 Coord_Execute(cmd) 即可
 * ================================================================ */

void Coord_Init(void);                    // 上电初始化（设电压 + 开 Modbus）
void Coord_Execute(PC_CmdType cmd);       // 根据指令码执行对应动作
void Coord_Grasp(void);                   // 完整抓取序列
void Coord_Place(void);                   // 完整放置序列
void Coord_OpenHand(void);                // 仅张开手
void Coord_CloseHand(void);               // 仅闭合手
void Coord_Home(void);                    // 机械臂回原点

#endif
