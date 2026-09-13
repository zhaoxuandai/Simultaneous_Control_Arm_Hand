#ifndef __HAND_MODBUS_H
#define __HAND_MODBUS_H

#include "stm32f1xx_hal.h"

/* ================================================================
 * hand_modbus — RH56 灵巧手控制模块
 *
 *   本模块封装手的常用操作，底层调用 arm_json 的原生灵巧手命令
 *   (set_hand_angle / set_hand_speed / set_hand_force)
 *
 *   手指索引（实测硬件顺序，与官方文档相反）:
 *     [0]=小指    [1]=无名指  [2]=中指
 *     [3]=食指    [4]=拇指弯  [5]=拇指转
 *
 *   角度范围: 0(弯曲) ~ 1000(张开)，-1 = 该指不动
 *   速度范围: 1 ~ 1000（全局单值）
 *   力控阈值: 1 ~ 1000（全局单值）
 * ================================================================ */

/* ---- RH56 Modbus 寄存器地址 ---- */
#define HAND_REG_ANGLE_SET    1486   // 角度设置 (12 words = 6 手指 × 2, R/W)
#define HAND_REG_SPEED_SET    1522   // 速度设置 (12 words = 6 手指 × 2, R/W)
#define HAND_REG_FORCE_SET    1498   // 力控阈值 (12 words = 6 手指 × 2, R/W)
#define HAND_REG_ANGLE_ACT    1546   // 角度实际值 (12 words, R)
#define HAND_REG_FORCE_ACT    1582   // 手指受力 (12 words, R)
#define HAND_REG_CLEAR_ERROR  1004   // 清除故障
#define HAND_REG_SAVE         1005   // 保存参数到 Flash

/* ---- 默认通信参数 ---- */
#define HAND_PORT     1              // 末端接口板 RS485
#define HAND_DEVICE   1              // RH56 默认 Modbus 从站地址

/* ---- 手指索引（实测硬件顺序） ---- */
#define FINGER_PINKY      0
#define FINGER_RING       1
#define FINGER_MIDDLE     2
#define FINGER_INDEX      3
#define FINGER_THUMB_BEND 4
#define FINGER_THUMB_ROT  5

/* ---- 函数声明 ---- */
void Hand_SetAngles(uint16_t angles[6]);
void Hand_SetAngle(uint8_t finger, uint16_t angle);
void Hand_SetSpeed(uint16_t speed);
void Hand_SetForce(uint16_t force);
void Hand_Open(void);
void Hand_Close(void);
void Hand_Pinch(void);      // 拇指与食指捏合
void Hand_Peace(void);      // 食指与中指比耶
void Hand_HalfGrip(void);   // 五指全部半握
void Hand_ClearError(void);
void Hand_SaveParams(void);

#endif
