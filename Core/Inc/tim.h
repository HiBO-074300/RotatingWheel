/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM1（车轮 PWM）头文件。TIM2/TIM3 已移除。
  ******************************************************************************
  */
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim1;   /* TIM1：20kHz PWM */

void MX_TIM1_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
