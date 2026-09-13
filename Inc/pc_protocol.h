#ifndef __PC_PROTOCOL_H
#define __PC_PROTOCOL_H

#include "stm32f1xx_hal.h"

/* 接收缓冲区 —— PC 发来的指令存在这里 */
#define PC_RX_BUF_SIZE  128
extern uint8_t  PC_RxBuf[PC_RX_BUF_SIZE];
extern volatile uint8_t  PC_RxNew;   // 新指令到达标志
extern volatile uint16_t PC_RxLen;   // 本次收到的字节数
extern uint16_t PC_FingerIdx;   // 单指操作：手指索引 0~5
extern uint16_t PC_FingerAngle; // 单指操作：目标角度 0~1000
extern float    PC_MoveX;       // 坐标移动：目标 x，单位 mm
extern float    PC_MoveY;       // 坐标移动：目标 y，单位 mm
extern float    PC_MoveZ;       // 坐标移动：目标 z，单位 mm
extern uint8_t  PC_MoveHasRPY;  // 坐标移动：本次是否带了姿态（0=用默认姿态）
extern float    PC_MoveRX;      // 坐标移动：目标姿态 rx，单位 弧度
extern float    PC_MoveRY;      // 坐标移动：目标姿态 ry，单位 弧度
extern float    PC_MoveRZ;      // 坐标移动：目标姿态 rz，单位 弧度
extern float    PC_Joints[6];   // 关节移动：6 个目标关节角，单位 度

/* 指令码 —— main 循环里 switch 用 */
typedef enum {
    PC_CMD_NONE   = 0,
    PC_CMD_GRASP  = 'G',   // 抓取
    PC_CMD_PLACE  = 'P',   // 放置
    PC_CMD_OPEN   = 'O',   // 张开手
    PC_CMD_CLOSE  = 'C',   // 闭合手
    PC_CMD_HOME   = 'H',   // 机械臂回原点
    PC_CMD_RESET  = 'R',   // 复位
    PC_CMD_TEST   = 'T',   // 诊断：测试读手寄存器
    PC_CMD_FINGER = 0x100, // 单指操作：<手指名> <角度>，如 INDEX 0
    PC_CMD_MOVE   = 0x101, // 坐标移动：M <x> <y> <z> [rx ry rz]，mm 和 弧度，如 M 300 0 350
    PC_CMD_JOINT  = 0x102, // 关节移动：J <j1> <j2> <j3> <j4> <j5> <j6>，单位 度
    PC_CMD_PINCH  = 'N',   // 手势：拇指与食指捏合
    PC_CMD_PEACE  = 'V',   // 手势：食指与中指比耶
    PC_CMD_HALF   = 'S',   // 手势：五指半握
} PC_CmdType;

/* 函数声明 */
void       PC_Init(UART_HandleTypeDef *huart);
void       PC_IRQHandler(UART_HandleTypeDef *huart);
PC_CmdType PC_GetCommand(void);
void       PC_SendString(const char *str);
void       PC_SendRaw(const uint8_t *data, uint16_t len);   // 按长度发送原始字节（用于转发机械臂应答）

#endif
