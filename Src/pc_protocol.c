#include "pc_protocol.h"
#include <string.h>

/* 全局变量 */
uint8_t  PC_RxBuf[PC_RX_BUF_SIZE];
volatile uint8_t  PC_RxNew = 0;
volatile uint16_t PC_RxLen = 0;
uint16_t PC_FingerIdx = 0;
uint16_t PC_FingerAngle = 0;
float    PC_MoveX = 0.0f;
float    PC_MoveY = 0.0f;
float    PC_MoveZ = 0.0f;
uint8_t  PC_MoveHasRPY = 0;
float    PC_MoveRX = 0.0f;
float    PC_MoveRY = 0.0f;
float    PC_MoveRZ = 0.0f;
float    PC_Joints[6] = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};

static UART_HandleTypeDef *pPCUart = NULL;

/* 一段指令含多条时的解析游标（用 ';' 分隔）。
   NULL = 还没开始解析本帧；指向帧尾说明本帧已解析完 */
static uint8_t *pc_cursor = NULL;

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
        pc_cursor = NULL;   /* 新帧，游标复位 */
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
    /* 提取手指名（到空格、分号或本条末尾） */
    uint8_t *end = p;
    while (*end != ' ' && *end != ';' && *end != '\r' && *end != '\n' && *end != '\0') end++;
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
 * PC_ParseFloat — 解析一个浮点数：[-]ddd[.ddd]
 *   成功返回 1 并前移 *pp 到数字之后，失败返回 0
 *   手写而不调 strtof，避免链接 newlib 的浮点解析（F103 上很占空间）
 * ================================================================ */
static int PC_ParseFloat(uint8_t **pp, float *out)
{
    uint8_t *q = *pp;

    int neg = 0;
    if (*q == '-') { neg = 1; q++; }
    else if (*q == '+') { q++; }

    if (*q < '0' || *q > '9') return 0;

    float v = 0.0f;
    while (*q >= '0' && *q <= '9')
    {
        v = v * 10.0f + (float)(*q - '0');
        q++;
    }

    if (*q == '.')
    {
        q++;
        if (*q < '0' || *q > '9') return 0;   /* 不接受 "3." 这种写法 */

        float frac = 0.0f, div = 1.0f;
        while (*q >= '0' && *q <= '9')
        {
            frac = frac * 10.0f + (float)(*q - '0');
            div *= 10.0f;
            q++;
        }
        v += frac / div;
    }

    *out = neg ? -v : v;
    *pp  = q;
    return 1;
}

/* ================================================================
 * PC_TryParseMove — 尝试解析坐标命令 "M <x> <y> <z> [rx ry rz]"
 *   位置单位 mm，姿态单位 **弧度**（示教器上显示的就是弧度，抄下来直接填）；
 *   都支持负数和小数
 *   如 "M 300 0 350"、"M -350 120.5 400"、"M -150 -485 90 0 -1.5 1.2"
 *   "M" 后必须紧跟空白，因此不会和手指名 MIDDLE 冲突
 *
 *   姿态可省：不给就用 coordinator.c 里的默认姿态，*has_rpy 置 0。
 *   给了就必须给全三个；只给一两个则整条作废（返回 0，臂不动），
 *   避免用户以为设了姿态、实际却按默认姿态做出意外动作。
 *
 *   成功返回 1 并填 x/y/z，失败返回 0
 * ================================================================ */
static int PC_TryParseMove(uint8_t *p, float *x, float *y, float *z,
                           float *rx, float *ry, float *rz, uint8_t *has_rpy)
{
    if (*p != 'M') return 0;

    uint8_t *q = p + 1;
    if (*q != ' ' && *q != '\t') return 0;   /* 必须紧跟空白，排除 MIDDLE */

    while (*q == ' ' || *q == '\t') q++;
    if (!PC_ParseFloat(&q, x)) return 0;

    while (*q == ' ' || *q == '\t') q++;
    if (!PC_ParseFloat(&q, y)) return 0;

    while (*q == ' ' || *q == '\t') q++;
    if (!PC_ParseFloat(&q, z)) return 0;

    /* 可选姿态：后面若还跟数字，必须是完整的三个，少一个就整条作废 */
    *has_rpy = 0;
    uint8_t *q2 = q;
    while (*q2 == ' ' || *q2 == '\t') q2++;

    if (*q2 == '-' || *q2 == '+' || (*q2 >= '0' && *q2 <= '9'))
    {
        float a, b, c;

        if (!PC_ParseFloat(&q2, &a)) return 0;
        while (*q2 == ' ' || *q2 == '\t') q2++;
        if (!PC_ParseFloat(&q2, &b)) return 0;
        while (*q2 == ' ' || *q2 == '\t') q2++;
        if (!PC_ParseFloat(&q2, &c)) return 0;

        *rx = a; *ry = b; *rz = c;
        *has_rpy = 1;
    }

    return 1;
}

/* ================================================================
 * PC_TryParseJoint — 尝试解析关节命令 "J <j1> <j2> <j3> <j4> <j5> <j6>"
 *   单位 度，支持负数和小数，如 "J 0 0 90 0 90 0"
 *   必须六个都给，少一个就整条作废（返回 0）
 *   "J" 后必须紧跟空白，避免和别的命令混淆
 * ================================================================ */
static int PC_TryParseJoint(uint8_t *p, float *j)
{
    if (*p != 'J') return 0;

    uint8_t *q = p + 1;
    if (*q != ' ' && *q != '\t') return 0;

    for (uint8_t i = 0; i < 6; i++)
    {
        while (*q == ' ' || *q == '\t') q++;
        if (!PC_ParseFloat(&q, &j[i])) return 0;
    }

    return 1;
}

/* ================================================================
 * PC_GetCommand — 解析收到的指令
 *
 *   一行内可以含多条指令，用 ';' 分隔，按书写顺序逐条返回：
 *     "M 300 0 350; N"   → 先返回 PC_CMD_MOVE，再返回 PC_CMD_PINCH
 *
 *   单条指令的格式：
 *     完整词: "GRASP"  "OPEN"  "PLACE"  "CLOSE"  "HOME"  "RESET"
 *     单字符: "G"      "O"     "P"      "C"      "H"     "R"     "T"
 *     手指名: "INDEX 400"                        （手指名 + 空格 + 角度）
 *     坐标  : "M 300 0 350"                       （M + 空格 + x y z [rx ry rz]，mm / 弧度）
 *     关节  : "J 0 0 90 0 90 0"                   （J + 空格 + 六个关节角，单位 度）
 *     手势  : "N"(捏合)  "V"(比耶)  "S"(半握)
 *
 *   每调一次返回一条，本帧全部解析完才清 PC_RxNew 并返回 PC_CMD_NONE
 * ================================================================ */
PC_CmdType PC_GetCommand(void)
{
    if (!PC_RxNew) return PC_CMD_NONE;

    if (pc_cursor == NULL) pc_cursor = PC_RxBuf;   /* 本帧第一次调用 */

    /* 跳过前导空白和分号 */
    uint8_t *p = pc_cursor;
    while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n' || *p == ';') p++;

    if (*p == '\0')            /* 本帧解析完 */
    {
        PC_RxNew  = 0;
        pc_cursor = NULL;
        return PC_CMD_NONE;
    }

    PC_CmdType cmd = PC_CMD_NONE;

    /* 先尝试单指命令：<手指名> <角度>，如 "INDEX 0" */
    if (PC_TryParseFinger(p, &PC_FingerIdx, &PC_FingerAngle))
    {
        cmd = PC_CMD_FINGER;
    }
    /* 再尝试坐标命令：M <x> <y> <z> [rx ry rz]，如 "M 300 0 350" */
    else if (PC_TryParseMove(p, &PC_MoveX, &PC_MoveY, &PC_MoveZ,
                             &PC_MoveRX, &PC_MoveRY, &PC_MoveRZ, &PC_MoveHasRPY))
    {
        cmd = PC_CMD_MOVE;
    }
    /* 再尝试关节命令：J <j1>...<j6>，如 "J 0 0 90 0 90 0" */
    else if (PC_TryParseJoint(p, PC_Joints))
    {
        cmd = PC_CMD_JOINT;
    }
    else
    {
        /* p+1 指向首字符之后：若在本条末尾 = 单字符指令，否则做完整词匹配 */
        uint8_t next = *(p + 1);
        int is_single = (next == '\r' || next == '\n' || next == '\0' || next == ';');

        switch (*p)
        {
            case 'G':
                if (is_single || strncmp((char *)p, "GRASP", 5) == 0) cmd = PC_CMD_GRASP;
                break;
            case 'O':
                if (is_single || strncmp((char *)p, "OPEN",  4) == 0) cmd = PC_CMD_OPEN;
                break;
            case 'P':
                if (is_single || strncmp((char *)p, "PLACE", 5) == 0) cmd = PC_CMD_PLACE;
                break;
            case 'C':
                if (is_single || strncmp((char *)p, "CLOSE", 5) == 0) cmd = PC_CMD_CLOSE;
                break;
            case 'H':
                if (is_single || strncmp((char *)p, "HOME",  4) == 0) cmd = PC_CMD_HOME;
                break;
            case 'R':
                if (is_single || strncmp((char *)p, "RESET", 5) == 0) cmd = PC_CMD_RESET;
                break;
            case 'T':
                if (is_single) cmd = PC_CMD_TEST;
                break;
            case 'N':
                if (is_single) cmd = PC_CMD_PINCH;
                break;
            case 'V':
                if (is_single) cmd = PC_CMD_PEACE;
                break;
            case 'S':
                if (is_single) cmd = PC_CMD_HALF;
                break;
            default:
                break;
        }
    }

    /* 游标推进到本条末尾（分号处），下一段留给下次调用 */
    while (*p != '\0' && *p != ';' && *p != '\r' && *p != '\n') p++;
    pc_cursor = p;

    return cmd;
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
