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
} PC_CmdType;

/* 函数声明 */
void       PC_Init(UART_HandleTypeDef *huart);
void       PC_IRQHandler(UART_HandleTypeDef *huart);
PC_CmdType PC_GetCommand(void);
void       PC_SendString(const char *str);
void       PC_SendRaw(const uint8_t *data, uint16_t len);   // 按长度发送原始字节（用于转发机械臂应答）

#endif
