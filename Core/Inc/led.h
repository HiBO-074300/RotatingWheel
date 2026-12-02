/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    led.h
  * @brief   LED1/LED2 running indicator
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __LED_H
#define __LED_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define LED_GPIO_PORT          GPIOC
#define LED1_GPIO_PIN          GPIO_PIN_13
#define LED2_GPIO_PIN          GPIO_PIN_14
#define LED_ACTIVE_LEVEL       GPIO_PIN_RESET

/* LED1 = 车轮编码器有效指示；LED2 = PA7 每圈原点电平（见 as5600.h） */

void LED_Init(void);
void LED_Set(uint8_t index, uint8_t on);
void LED_MirrorInputs(void);   /* LED1 跟编码器有效，LED2 跟 PA7 */

#ifdef __cplusplus
}
#endif

#endif /* __LED_H */
