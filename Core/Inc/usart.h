/**
  ******************************************************************************
  * @file    usart.h
  * @brief   USART1 无线模块调试 + USART2 RS485 Modbus
  ******************************************************************************
  */
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart1;   /* USART1：9600，PB6=TX PB7=RX */
extern UART_HandleTypeDef huart2;   /* USART2：115200，PA2=TX PA3=RX */

void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
