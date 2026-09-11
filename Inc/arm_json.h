#ifndef __ARM_JSON_H
#define __ARM_JSON_H

#include "stm32f1xx_hal.h"

/* ================================================================
 * arm_json — 机械臂控制模块
 *
 *   每个函数构造一条 JSON 指令，末尾自动加 \r\n，通过 RS485_Send 发出
 *
 *   调用示例:
 *     Arm_SetToolVoltage(3);                    // 末端上 24V
 *     Arm_SetModbusMode(1, 115200, 2);          // 开 Modbus 主站
 *     Arm_MoveJ(300, 0, 400, 180, 0, 90, 30);  // 关节运动
 * ================================================================ */

/* ---- 系统配置类 ---- */
void Arm_SetToolVoltage(uint8_t voltage_type);              // 0=0V, 2=12V, 3=24V
void Arm_GetToolVoltage(void);   // 诊断：查询末端电压，验证发送链路
void Arm_SetModbusMode(uint8_t port, uint32_t baud, uint8_t timeout);  // timeout 单位: 100ms
void Arm_CloseModbusMode(uint8_t port);

/* ---- Modbus 读写类 ---- */
void Arm_WriteRegisters(uint8_t port, uint16_t addr, uint16_t *data,
                        uint8_t num, uint8_t device);
void Arm_WriteSingleRegister(uint8_t port, uint16_t addr, uint16_t data,
                             uint8_t device);
void Arm_ReadHoldingRegisters(uint8_t port, uint16_t addr,
                              uint8_t device);              // 每次只能读1个寄存器

/* ---- 灵巧手控制类（原生命令，经控制器直连 RH56） ---- */
void Arm_SetHandAngle(const int16_t hand_angle[6], uint8_t block);  // hand_angle: 0~1000, -1=不动; block: 0=非阻塞,1=阻塞
void Arm_SetHandSpeed(uint16_t hand_speed);                         // 1~1000，全局单值
void Arm_SetHandForce(uint16_t hand_force);                         // 1~1000，全局单值

/* ---- 运动控制类 ---- */
void Arm_MoveJ(const float joint[6], float v, int r, int connect);  // joint[°], v=0~100
void Arm_MoveL(const float pose[6],  float v, int r, int connect);  // pose[m,rad], v=0~100

#endif
