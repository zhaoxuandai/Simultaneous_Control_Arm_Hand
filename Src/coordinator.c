#include "main.h"
#include "coordinator.h"
#include "arm_json.h"
#include "hand_modbus.h"
#include "pc_protocol.h"
#include <stdio.h>

/* ================================================================
 * 预定义位姿 —— 需根据实际场景标定
 * ================================================================ */

/* 机械臂回原点 —— 关节归零 */
static const float HOME_JOINT[6] = {0, 0, 0, 0, 0, 0};

/* 预抓取 —— 物体正上方 */
static const float PRE_GRASP_POSE[6] = {0.30, 0.00, 0.35, 3.14, 0.00, 0.00};

/* 抓取 —— 物体所在位置 */
static const float GRASP_POSE[6]     = {0.30, 0.00, 0.28, 3.14, 0.00, 0.00};

/* 放置 */
static const float PLACE_POSE[6]     = {0.10, 0.20, 0.30, 3.14, 0.00, 0.00};

/* ================================================================
 * 延时常量（单位 ms，需根据实际运动速度调整）
 * ================================================================ */
#define DELAY_ARM_MOVE    3000   // 机械臂运动到位等待
#define DELAY_HAND_MOVE   1000   // 手指动作等待
#define DELAY_POWER_ON    1000   // 上电稳定等待

/* 手指名（与 hand_modbus.h 的 FINGER_* 索引一一对应） */
static const char *FINGER_NAMES[6] = {"PINKY", "RING", "MIDDLE", "INDEX", "THUMB", "ROT"};

/* ================================================================
 * Coord_Init — 上电初始化
 *   1. 设置末端 24V 供电 → RH56 手得电
 *   2. 等供电稳定
 *   3. 设置手默认速度（原生 set_hand_speed，无需 Modbus 模式）
 *   注意：修改此函数顺序会导致手无法通信
 * ================================================================ */
void Coord_Init(void)
{
    PC_SendString("Init start...\r\n");

    /* 第一步：给手上电 */
    PC_SendString("  -> set voltage 24V\r\n");
    Arm_SetToolVoltage(3);               // 末端输出 24V
    HAL_Delay(DELAY_POWER_ON);

    /* 第二步：设默认速度（原生命令，无需 Modbus 模式） */
    PC_SendString("  -> set hand speed\r\n");
    Hand_SetSpeed(800);
    HAL_Delay(100);

    PC_SendString("Init OK\r\n");
}

/* ================================================================
 * Coord_Execute — 指令分发
 *   main 循环中调用，根据 PC 指令码执行对应动作
 * ================================================================ */
void Coord_Execute(PC_CmdType cmd)
{
    switch (cmd)
    {
        case PC_CMD_GRASP:  Coord_Grasp();     break;
        case PC_CMD_PLACE:  Coord_Place();     break;
        case PC_CMD_OPEN:   Coord_OpenHand();   break;
        case PC_CMD_CLOSE:  Coord_CloseHand();  break;
        case PC_CMD_HOME:   Coord_Home();       break;
        case PC_CMD_RESET:  Coord_Init();       break;
        case PC_CMD_TEST:
            /* 诊断：查询末端电压，控制器直接应答，不经过末端接口板。
               若串口助手收到 [ARM] 应答 → STM32->臂 发送链路正常 */
            PC_SendString("Test: get_tool_voltage sent\r\n");
            Arm_GetToolVoltage();
            break;
        case PC_CMD_FINGER:
        {
            /* 单指操作：只动指定手指，其余保持不动 */
            char msg[48];
            const char *name = (PC_FingerIdx < 6) ? FINGER_NAMES[PC_FingerIdx] : "?";
            snprintf(msg, sizeof(msg), "%s -> %u\r\n", name, (unsigned)PC_FingerAngle);
            PC_SendString(msg);
            Hand_SetAngle((uint8_t)PC_FingerIdx, PC_FingerAngle);
            break;
        }
        default:                                break;
    }
}

/* ================================================================
 * Coord_Grasp — 完整抓取序列
 *   1. 张开手
 *   2. 机械臂运动到物体上方
 *   3. 机械臂下降至抓取位置
 *   4. 闭合手抓取
 *   5. 机械臂抬起
 * ================================================================ */
void Coord_Grasp(void)
{
    /* 1. 先张开手，避免碰撞 */
    Hand_Open();
    HAL_Delay(DELAY_HAND_MOVE);

    /* 2. 臂运动到物体上方 (直线运动，末端垂直下降) */
    Arm_MoveL(PRE_GRASP_POSE, 30, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);

    /* 3. 臂下降至抓取位置 */
    Arm_MoveL(GRASP_POSE, 20, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);

    /* 4. 手闭合抓取 */
    Hand_Close();
    HAL_Delay(DELAY_HAND_MOVE);

    /* 5. 臂抬起 */
    Arm_MoveL(PRE_GRASP_POSE, 30, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);

    PC_SendString("Grasp OK\r\n");
}

/* ================================================================
 * Coord_Place — 完整放置序列
 *   1. 臂运动到放置位置
 *   2. 张开手释放物体
 *   3. 臂退后
 * ================================================================ */
void Coord_Place(void)
{
    /* 1. 臂运动到放置位置上方 */
    Arm_MoveL(PLACE_POSE, 30, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);

    /* 2. 张开手释放 */
    Hand_Open();
    HAL_Delay(DELAY_HAND_MOVE);

    /* 3. 臂退后到预抓取位置（安全高度） */
    Arm_MoveL(PRE_GRASP_POSE, 30, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);

    PC_SendString("Place OK\r\n");
}

/* ================================================================
 * Coord_OpenHand — 仅张开手
 * ================================================================ */
void Coord_OpenHand(void)
{
    Hand_Open();
    HAL_Delay(DELAY_HAND_MOVE);
    PC_SendString("Open OK\r\n");
}

/* ================================================================
 * Coord_CloseHand — 仅闭合手
 * ================================================================ */
void Coord_CloseHand(void)
{
    Hand_Close();
    HAL_Delay(DELAY_HAND_MOVE);
    PC_SendString("Close OK\r\n");
}

/* ================================================================
 * Coord_Home — 机械臂关节空间回原点
 * ================================================================ */
void Coord_Home(void)
{
    Arm_MoveJ(HOME_JOINT, 30, 0, 0);
    HAL_Delay(DELAY_ARM_MOVE);
    PC_SendString("Home OK\r\n");
}
