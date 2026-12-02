/**
  ******************************************************************************
  * @file    rf_module.h
  * @brief   无线模块（USART1 PB6/PB7）配置
  *
  *  CS 低有效，初始化后保持常使能；SET 高=收发，低=配置。
  *  诊断上报已移到 main.c，本模块只负责上电配置。
  ******************************************************************************
  */
#ifndef __RF_MODULE_H
#define __RF_MODULE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define WX_CS_GPIO_PORT    GPIOB
#define WX_CS_GPIO_PIN     GPIO_PIN_5
#define WX_CS_ACTIVE_LEVEL GPIO_PIN_RESET      /* CS 低有效 */
#define WX_SET_GPIO_PORT   GPIOB
#define WX_SET_GPIO_PIN    GPIO_PIN_4
#define WX_SET_TX_LEVEL    GPIO_PIN_SET        /* SET 高 = 正常收发 */
#define WX_SET_CONFIG_LEVEL GPIO_PIN_RESET     /* SET 低 = 配置模式 */

#define RF_MODULE_CFG_HOLD_MS  500u
#define RF_UART_TIMEOUT_MS     200u
#define RF_STATUS_PERIOD_MS    200u            /* 诊断上报周期：5Hz */

void RF_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __RF_MODULE_H */
