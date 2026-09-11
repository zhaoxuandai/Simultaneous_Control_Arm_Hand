#ifndef __RS485_H
#define __RS485_H

#include "stm32f1xx_hal.h"

/* 接收缓冲区 */
#define RS485_RX_BUF_SIZE  256
extern uint8_t  RS485_RxBuf[RS485_RX_BUF_SIZE];
extern volatile uint8_t  RS485_RxNew;   // 新帧标志，IRQ 中置1，上层读后清0
extern volatile uint16_t RS485_RxLen;   // 当前帧的字节数

/* 函数声明 */
void    RS485_Init(UART_HandleTypeDef *huart);
void    RS485_Send(uint8_t *pData, uint16_t len);
uint8_t RS485_IsTxComplete(void);
void    RS485_IRQHandler(UART_HandleTypeDef *huart);

#endif
