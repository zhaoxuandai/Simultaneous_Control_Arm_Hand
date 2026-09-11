#include "rs485.h"
#include "main.h"

/* 全局变量 */
uint8_t  RS485_RxBuf[RS485_RX_BUF_SIZE];
volatile uint8_t  RS485_RxNew = 0;
volatile uint16_t RS485_RxLen = 0;

static UART_HandleTypeDef *pRS485Uart = NULL;

/* ================================================================
 * RS485_Init — 初始化 RS485 通信
 *   1. 保存串口句柄
 *   2. 开启 IDLE 中断（用于帧结束检测）
 *   3. 启动 DMA 循环接收
 *   4. PD7 默认低电平 = 接收模式
 * ================================================================ */
void RS485_Init(UART_HandleTypeDef *huart)
{
    pRS485Uart = huart;

    /* 开启 IDLE 中断 —— 总线空闲时硬件自动置位，用于判断帧尾 */
    __HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);

    /* 启动 DMA 接收，数据持续写入 RxBuf */
    HAL_UART_Receive_DMA(huart, RS485_RxBuf, RS485_RX_BUF_SIZE);

    /* PD7 = LOW，默认接收模式 */
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
}

/* ================================================================
 * RS485_Send — 发送一包数据
 *   1. 拉高 PD7 → 发送模式
 *   2. 延时 2μs 等 TP3485 切换
 *   3. 阻塞发送
 *   4. 拉低 PD7 → 接收模式
 * ================================================================ */
void RS485_Send(uint8_t *pData, uint16_t len)
{
    if (pData == NULL || len == 0) return;

    /* 切换到发送模式 */
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_SET);
    /* 等待 TP3485 电平建立（72MHz下约 144 个 NOP ≈ 2μs） */
    for (volatile uint8_t i = 0; i < 20; i++) { __NOP(); }

    /* 阻塞发送 */
    HAL_UART_Transmit(pRS485Uart, pData, len, 100);

    /* 等发送完成再切回接收（否则最后一字节还没发完就切了） */
    while (__HAL_UART_GET_FLAG(pRS485Uart, UART_FLAG_TC) == RESET);

    /* 切回接收模式 */
    HAL_GPIO_WritePin(RS485_DIR_GPIO_Port, RS485_DIR_Pin, GPIO_PIN_RESET);
}

/* ================================================================
 * RS485_IsTxComplete — 查询发送是否完成
 *   返回 1 = 空闲可发，0 = 忙
 * ================================================================ */
uint8_t RS485_IsTxComplete(void)
{
    return (pRS485Uart->gState == HAL_UART_STATE_READY) ? 1 : 0;
}

/* ================================================================
 * RS485_IRQHandler — UART 中断处理
 *   放在 stm32f1xx_it.c 的 USART2_IRQHandler 中调用
 *   检测 IDLE 中断 → 计算本帧长度 → 置 RS485_RxNew = 1
 *   上层轮询 RS485_RxNew，读到后从 RS485_RxBuf 取 RS485_RxLen 字节
 * ================================================================ */
void RS485_IRQHandler(UART_HandleTypeDef *huart)
{
    /* 检查 IDLE 中断标志 */
    if (__HAL_UART_GET_FLAG(huart, UART_FLAG_IDLE))
    {
        /* 必须通过读 SR 再读 DR 来清除 IDLE 标志 */
        __HAL_UART_CLEAR_IDLEFLAG(huart);

        /* 停掉 DMA，算长度，再重启 */
        HAL_UART_DMAStop(huart);

        /* __HAL_DMA_GET_COUNTER 返回 NDTR 当前值 = 剩余空位
         * 实际收到 = 缓冲区总大小 - 剩余空位 */
        RS485_RxLen = RS485_RX_BUF_SIZE - __HAL_DMA_GET_COUNTER(huart->hdmarx);
        RS485_RxNew = 1;

        /* 重启 DMA 接收，准备收下一帧 */
        HAL_UART_Receive_DMA(huart, RS485_RxBuf, RS485_RX_BUF_SIZE);
    }
}
