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
 * 坐标移动（M 指令）参数
 *
 * MOVE_RX/RY/RZ — 末端默认姿态，单位 弧度
 *   仅在 M 命令没带姿态时使用；带姿态时（M x y z rx ry rz）以命令里的为准，
 *   单位同样是弧度。
 *
 *   当前值是 2026-09-13 实测的「手掌水平于桌面」姿态：
 *   人用示教器把臂拖到该位姿，读出示教器的 rx ry rz 抄下来的。
 *   ⚠ ry 是**负**的 —— 原先猜的 +1.5708 符号反了，法兰朝反方向掰，
 *     手正好甩进臂身，这就是当初「M 打到自己」的原因。
 *   灵巧手在法兰上的安装角未知，这个姿态推不出来，只能实测。
 *   注：实测值只抄到一位小数（±0.05 rad ≈ ±3°），需要更准时重新读数替换。
 *
 * MOVE_SPEED    — 速度百分比 0~100
 * MOVE_ZMIN_MM  — z 下限，单位 mm。低于此值拒绝执行。
 *                 原为 300，按「手掌下垂 200mm、法兰 300 保证离台面 100mm」估的；
 *                 实测工作位姿 z=90 且手掌水平、手不下垂，该前提不成立，降到 50。
 * ================================================================ */
#define MOVE_RX        0.0f
#define MOVE_RY       -1.5f
#define MOVE_RZ        1.2f
#define MOVE_SPEED     50.0f
#define MOVE_ZMIN_MM   50.0f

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
        case PC_CMD_MOVE:
        {
            /* 坐标移动：PC 发 mm，movel 要 m，除 1000 换算 */
            char msg[64];

            if (PC_MoveZ < MOVE_ZMIN_MM)
            {
                snprintf(msg, sizeof(msg), "Reject: z=%d < zmin=%d\r\n",
                         (int)PC_MoveZ, (int)MOVE_ZMIN_MM);
                PC_SendString(msg);
                break;
            }

            /* 姿态：命令里带了就用命令的，否则用默认宏。单位都是弧度 */
            float rx = PC_MoveHasRPY ? PC_MoveRX : MOVE_RX;
            float ry = PC_MoveHasRPY ? PC_MoveRY : MOVE_RY;
            float rz = PC_MoveHasRPY ? PC_MoveRZ : MOVE_RZ;

            float pose[6] = { PC_MoveX / 1000.0f, PC_MoveY / 1000.0f,
                              PC_MoveZ / 1000.0f,
                              rx, ry, rz };

            snprintf(msg, sizeof(msg), "Move -> x=%d y=%d z=%d\r\n",
                     (int)PC_MoveX, (int)PC_MoveY, (int)PC_MoveZ);
            PC_SendString(msg);

            /* 姿态按 毫弧度 回显（弧度数值小，取整会丢光精度） */
            snprintf(msg, sizeof(msg), "  rpy=%d %d %d mrad\r\n",
                     (int)(rx * 1000.0f), (int)(ry * 1000.0f), (int)(rz * 1000.0f));
            PC_SendString(msg);

            Arm_MoveL(pose, MOVE_SPEED, 0, 0);

            /* 等臂到位。movel 是异步的：控制器立刻回 ACK，但臂还在运动。
               同一行若还有后续指令（如 "M 300 0 350; N"），必须先等，
               否则手会在臂还没到位时就做手势。时长按实测调整。 */
            HAL_Delay(DELAY_ARM_MOVE);
            break;
        }
        case PC_CMD_JOINT:
        {
            /* 关节移动：直接给六个关节角，不做逆解。
               PC 侧单位是度，Arm_MoveJ 收的也是度，不用换算。
               用途：脱离零位奇异区（如 J 0 0 90 0 90 0），
                     或作为自算逆解后的发送出口 */
            char msg[80];
            snprintf(msg, sizeof(msg), "Joint -> %d %d %d %d %d %d deg\r\n",
                     (int)PC_Joints[0], (int)PC_Joints[1], (int)PC_Joints[2],
                     (int)PC_Joints[3], (int)PC_Joints[4], (int)PC_Joints[5]);
            PC_SendString(msg);

            Arm_MoveJ(PC_Joints, MOVE_SPEED, 0, 0);
            HAL_Delay(DELAY_ARM_MOVE);
            break;
        }
        case PC_CMD_PINCH:
            PC_SendString("Pinch\r\n");
            Hand_Pinch();
            break;
        case PC_CMD_PEACE:
            PC_SendString("Peace\r\n");
            Hand_Peace();
            break;
        case PC_CMD_HALF:
            PC_SendString("Half\r\n");
            Hand_HalfGrip();
            break;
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
