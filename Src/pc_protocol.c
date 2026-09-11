#include "pc_protocol.h"
#include <string.h>

/* 全局变量 */
uint8_t  PC_RxBuf[PC_RX_BUF_SIZE];
volatile uint8_t  PC_RxNew = 0;
volatile uint16_t PC_RxLen = 0;
uint16_t PC_FingerIdx = 0;
uint16_t PC_FingerAngle = 0;

static UART_HandleTypeDef *pPCUart = NULL;

/* ================================================================
 * PC_Init — 初始化 PC 通信（USART1, 全双工 TTL, 无方向控制）
 *   与 RS485_Init 结构一致：DMA 收 + IDLE 中断检测帧尾
 *   不同点：不需要操作 PD7
 * ================================================================ */
void PC_Init(UART_HandleTypeDef *huart)
{
    pPCUart = huart;

    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
    HAL_UART_Receive_DMA(huart, PC_RxBuf, PC_RX_BUF_SIZE);
}

/* ================================================================
 * PC_IRQHandler — USART1 IDLE 中断处理
 *   放在 stm32f1xx_it.c 的 USART1_IRQHandler 中调用
 *   PC 一次 printf 连续发出所有字符，发完 \n 后总线空闲
 *   → IDLE 中断触发 → 我们知道一行收完了
 * ================================================================ */
void PC_IRQHandler(UART_HandleTypeDef *huart)
{
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
        __HAL_UART_CLEAR_IDLEFLAG(huart);
        HAL_UART_DMAStop(huart);

        PC_RxLen = PC_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);
        if (PC_RxLen < PC_RX_BUF_SIZE) PC_RxBuf[PC_RxLen] = '\0';  /* 帧尾截断，防读到上一帧残留 */
        PC_RxNew = 1;

        HAL_UART_Receive_DMA(huart, PC_RxBuf, PC_RX_BUF_SIZE);
    }
}

/* ================================================================
 * PC_TryParseFinger — 尝试解析单指命令 "<手指名> <角度>"
 *   手指名: THUMB/INDEX/MIDDLE/RING/PINKY/ROT（仅大写）
 *   角度  : 0~1000，超范围夹到 1000
 *   成功返回 1 并填 idx/angle，失败返回 0
 * ================================================================ */
static int PC_TryParseFinger(uint8_t *p, uint16_t *idx, uint16_t *angle)
{
    /* 提取手指名（到空格或行尾） */
    uint8_t *end = p;
    while (*end != ' ' && *end != '\r' && *end != '\n' && *end != '\0') end++;
    uint16_t name_len = (uint16_t)(end - p);

    /* 匹配手指名 -> 索引 */
    uint16_t finger;
    if      (name_len == 5 && strncmp((char *)p, "THUMB",  5) == 0) finger = 4;
    else if (name_len == 5 && strncmp((char *)p, "INDEX",  5) == 0) finger = 3;
    else if (name_len == 6 && strncmp((char *)p, "MIDDLE", 6) == 0) finger = 2;
    else if (name_len == 4 && strncmp((char *)p, "RING",   4) == 0) finger = 1;
    else if (name_len == 5 && strncmp((char *)p, "PINKY",  5) == 0) finger = 0;
    else if (name_len == 3 && strncmp((char *)p, "ROT",    3) == 0) finger = 5;
    else return 0;   /* 不是手指名命令 */

    /* 跳过空格，找角度数字 */
    uint8_t *q = end;
    while (*q == ' ') q++;
    if (*q < '0' || *q > '9') return 0;   /* 没有角度，忽略 */

    uint32_t a = 0;
    while (*q >= '0' && *q <= '9')
    {
        a = a * 10 + (uint32_t)(*q - '0');
        q++;
    }
    if (a > 1000) a = 1000;

    *idx = finger;
    *angle = (uint16_t)a;
    return 1;
}

/* ================================================================
 * PC_GetCommand — 解析收到的指令行
 *
 *   支持两种格式：
 *     完整词: "GRASP\n"  "OPEN\n"  "PLACE\n"  "CLOSE\n"  "HOME\n"  "RESET\n"
 *     单字符: "G\n"      "O\n"      "P\n"       "C\n"      "H\n"     "R\n"
 *
 *   返回值：匹配到的指令码，无新指令时返回 PC_CMD_NONE
 *
 *   解析逻辑：
 *     先看首字符 G/O/P/C/H/R 做快速匹配
 *     再用 strncmp 做完整词匹配（允许 PC 端发完整单词）
 *     首字符不匹配任何已知指令 → 返回 NONE
 * ================================================================ */
PC_CmdType PC_GetCommand(void)
{
    if (!PC_RxNew) return PC_CMD_NONE;

    PC_RxNew = 0;   // 读完清标志

    /* 跳过前导空白（\r \t 空格） */
    uint8_t *p = PC_RxBuf;
    while (*p == '\r' || *p == '\t' || *p == ' ') p++;

    /* 先尝试单指命令：<手指名> <角度>，如 "INDEX 0" */
    if (PC_TryParseFinger(p, &PC_FingerIdx, &PC_FingerAngle))
    {
        return PC_CMD_FINGER;
    }

    /* p+1 指向首字符之后：若是行尾 = 单字符指令，否则做完整词匹配 */
    uint8_t next = *(p + 1);
    int is_single = (next == '\r' || next == '\n' || next == '\0');

    switch (*p)
    {
        case 'G':
            if (is_single || strncmp((char *)p, "GRASP", 5) == 0) return PC_CMD_GRASP;
            break;
        case 'O':
            if (is_single || strncmp((char *)p, "OPEN",  4) == 0) return PC_CMD_OPEN;
            break;
        case 'P':
            if (is_single || strncmp((char *)p, "PLACE", 5) == 0) return PC_CMD_PLACE;
            break;
        case 'C':
            if (is_single || strncmp((char *)p, "CLOSE", 5) == 0) return PC_CMD_CLOSE;
            break;
        case 'H':
            if (is_single || strncmp((char *)p, "HOME",  4) == 0) return PC_CMD_HOME;
            break;
        case 'R':
            if (is_single || strncmp((char *)p, "RESET", 5) == 0) return PC_CMD_RESET;
            break;
        case 'T':
            if (is_single) return PC_CMD_TEST;
            break;
        default:
            break;
    }

    return PC_CMD_NONE;  // 未识别指令
}

/* ================================================================
 * PC_SendString — 向 PC 发送字符串
 *   阻塞发送，无方向控制（USART1 是全双工 TTL）
 *   用法：PC_SendString("OK\r\n")、PC_SendString("DONE\r\n")
 * ================================================================ */
void PC_SendString(const char *str)
{
    if (str == NULL) return;
    HAL_UART_Transmit(pPCUart, (uint8_t *)str, strlen(str), 100);
}

/* ================================================================
 * PC_SendRaw — 按长度发送原始字节
 *   用于把机械臂的 JSON 应答原样转发到串口助手（诊断用）
 * ================================================================ */
void PC_SendRaw(const uint8_t *data, uint16_t len)
{
    if (data == NULL || len == 0) return;
    HAL_UART_Transmit(pPCUart, (uint8_t *)data, len, 100);
}
