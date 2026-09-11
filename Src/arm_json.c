#include "arm_json.h"
#include "rs485.h"
#include "pc_protocol.h"
#include <stdio.h>
#include <string.h>

/* JSON 发送缓冲区 */
#define JSON_BUF_SIZE  512
static char json_buf[JSON_BUF_SIZE];

/* ================================================================
 * Arm_SendJson — 内部函数，追加 \r\n 后通过 RS485 发出
 * ================================================================ */
static void Arm_SendJson(const char *json)
{
    if (json == NULL) return;

    /* 拼上 \r\n */
    uint16_t len = strlen(json);
    memcpy(json_buf, json, len);
    json_buf[len]     = '\r';
    json_buf[len + 1] = '\n';
    json_buf[len + 2] = '\0';

    /* 诊断：把发出去的 JSON 打印到串口助手 */
    PC_SendString("[TX]  ");
    PC_SendString(json_buf);

    RS485_Send((uint8_t *)json_buf, len + 2);
}

/* ================================================================
 * Arm_SetToolVoltage — 设置末端输出电压
 *   voltage_type: 0=0V, 2=12V, 3=24V
 *   ⚠️ 这是第一步，不执行则 RH56 没电
 * ================================================================ */
void Arm_SetToolVoltage(uint8_t voltage_type)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"set_tool_voltage\",\"voltage_type\":%u}",
             voltage_type);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_GetToolVoltage — 查询末端电压（诊断用）
 *   由控制器直接应答，不经过末端接口板，
 *   用于验证 STM32 -> 机械臂 的发送链路是否通
 *   应答: {"state":"tool_voltage_state","voltage_type":3}
 * ================================================================ */
void Arm_GetToolVoltage(void)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"get_tool_voltage\"}");
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_SetModbusMode — 开启末端 RS485 的 Modbus 主站模式
 *   ⚠️ 这是三代控制器指令，四代（RM65-6FB）无此 JSON 命令，
 *      发出后会被控制器静默忽略，无副作用。
 *      四代的末端 Modbus 主站模式在示教器上配置，
 *      请确保示教器末端口已设为 Modbus 模式、波特率 115200。
 * ================================================================ */
void Arm_SetModbusMode(uint8_t port, uint32_t baud, uint8_t timeout)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"set_modbus_mode\",\"port\":%u,\"baudrate\":%u,\"timeout\":%u}",
             port, baud, timeout);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_CloseModbusMode — 关闭 Modbus 主站模式
 * ================================================================ */
void Arm_CloseModbusMode(uint8_t port)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"close_modbus_mode\",\"port\":%u}",
             port);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_WriteRegisters — 批量写保持寄存器（四代控制器指令）
 *   port   : 四代已不用此参数，保留签名兼容旧调用
 *   addr   : 起始地址（如 ANGLE_SET = 1486）
 *   data[] : 数据数组（个数由数组长度隐含，无 num 字段）
 *   num    : 寄存器个数
 *   device : Modbus 从站地址（手默认 = 1）
 *   type=1 : 工具端/末端接口板
 *
 *   构造 JSON:
 *     {"command":"write_modbus_rtu_registers","address":1486,
 *      "data":[0,1000,0,1000],"type":1,"device":1}
 * ================================================================ */
void Arm_WriteRegisters(uint8_t port, uint16_t addr, uint16_t *data,
                        uint8_t num, uint8_t device)
{
    (void)port;   /* 四代指令无 port 字段，末端固定 type=1 */

    /* 构造 JSON 头部 */
    int pos = snprintf(json_buf, JSON_BUF_SIZE,
                       "{\"command\":\"write_modbus_rtu_registers\","
                       "\"address\":%u,\"data\":[",
                       addr);

    /* 拼接 data 数组 */
    for (uint8_t i = 0; i < num; i++)
    {
        pos += snprintf(json_buf + pos, JSON_BUF_SIZE - pos,
                        "%u%s", data[i], (i < num - 1) ? "," : "");
    }

    /* 拼接尾部 */
    snprintf(json_buf + pos, JSON_BUF_SIZE - pos,
             "],\"type\":1,\"device\":%u}", device);

    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_WriteSingleRegister — 写单个保持寄存器
 *   四代直接用多写命令、data 只放 1 个值
 * ================================================================ */
void Arm_WriteSingleRegister(uint8_t port, uint16_t addr, uint16_t data,
                             uint8_t device)
{
    Arm_WriteRegisters(port, addr, &data, 1, device);
}

/* ================================================================
 * Arm_ReadHoldingRegisters — 读保持寄存器（四代控制器指令）
 *   num: 要读的寄存器个数
 *   JSON: {"command":"read_modbus_rtu_holding_registers","address":1546,
 *          "device":1,"num":12,"type":1}
 *   应答: {"command":"read_multiple_holding_registers","data":[...]}
 * ================================================================ */
void Arm_ReadHoldingRegisters(uint8_t port, uint16_t addr,
                              uint8_t device)
{
    (void)port;
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"read_modbus_rtu_holding_registers\","
             "\"address\":%u,\"device\":%u,\"num\":1,\"type\":1}",
             addr, device);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_SetHandAngle — 设置灵巧手 6 自由度目标角度（原生命令）
 *   hand_angle[6] : 手指顺序 = [拇指弯,食指,中指,无名指,小指,拇指转]
 *                   0~1000，-1 = 该自由度不动、保持当前状态
 *   block         : 0 = 非阻塞，1 = 阻塞
 *   构造 JSON:
 *     {"command":"set_hand_angle","hand_angle":[...],"block":0}
 * ================================================================ */
void Arm_SetHandAngle(const int16_t hand_angle[6], uint8_t block)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"set_hand_angle\",\"hand_angle\":[%d,%d,%d,%d,%d,%d],\"block\":%u}",
             hand_angle[0], hand_angle[1], hand_angle[2],
             hand_angle[3], hand_angle[4], hand_angle[5], block);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_SetHandSpeed — 设置灵巧手运动速度（原生命令，全局单值）
 *   hand_speed : 1~1000
 * ================================================================ */
void Arm_SetHandSpeed(uint16_t hand_speed)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"set_hand_speed\",\"hand_speed\":%u}", hand_speed);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_SetHandForce — 设置灵巧手力控阈值（原生命令，全局单值）
 *   hand_force : 1~1000
 * ================================================================ */
void Arm_SetHandForce(uint16_t hand_force)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"set_hand_force\",\"hand_force\":%u}", hand_force);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_MoveJ — 关节空间运动 (点到点)
 *   joint[6] : 目标关节角度，单位 度 (°)
 *   v        : 速度百分比 0~100
 *   r        : 交融半径 0~100，默认 0
 *   connect  : 0=立即执行, 1=连接下条轨迹（此时 r 才生效）
 *
 *   内部将角度×1000 转为 int，构造官方 JSON:
 *     {"command":"movej","joint":[10100,200,...],"v":50,"r":0,"trajectory_connect":0}
 * ================================================================ */
void Arm_MoveJ(const float joint[6], float v, int r, int connect)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"movej\","
             "\"joint\":[%d,%d,%d,%d,%d,%d],"
             "\"v\":%d,\"r\":%d,\"trajectory_connect\":%d}",
             (int)(joint[0] * 1000), (int)(joint[1] * 1000),
             (int)(joint[2] * 1000), (int)(joint[3] * 1000),
             (int)(joint[4] * 1000), (int)(joint[5] * 1000),
             (int)v, r, connect);
    Arm_SendJson(json_buf);
}

/* ================================================================
 * Arm_MoveL — 直线运动 (笛卡尔空间)
 *   pose[6]  : 目标位姿 [x,y,z,rx,ry,rz]
 *              xyz 单位 米(m), rx/ry/rz 单位 弧度(rad)
 *   v        : 速度百分比 0~100
 *   r        : 交融半径 0~100，默认 0
 *   connect  : 0=立即执行, 1=连接下条轨迹
 *
 *   内部将 xyz×1000000 → 0.001mm int, rpy×1000 → 0.001rad int
 *   构造官方 JSON:
 *     {"command":"movel","pose":[100000,200000,30000,400,500,600],"v":50,"r":0,"trajectory_connect":0}
 * ================================================================ */
void Arm_MoveL(const float pose[6], float v, int r, int connect)
{
    snprintf(json_buf, JSON_BUF_SIZE,
             "{\"command\":\"movel\","
             "\"pose\":[%d,%d,%d,%d,%d,%d],"
             "\"v\":%d,\"r\":%d,\"trajectory_connect\":%d}",
             (int)(pose[0] * 1000000), (int)(pose[1] * 1000000),
             (int)(pose[2] * 1000000), (int)(pose[3] * 1000),
             (int)(pose[4] * 1000), (int)(pose[5] * 1000),
             (int)v, r, connect);
    Arm_SendJson(json_buf);
}
