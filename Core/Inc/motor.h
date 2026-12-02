/**
  ******************************************************************************
  * @file    motor.h
  * @brief   电机 PWM 驱动（TIM1 两路 PWM 控制一个电机：一路 PWM、一路固定 0%）
  ******************************************************************************
  */
#ifndef __MOTOR_H
#define __MOTOR_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define MOTOR_PWM_ARR       3599u    /* 自动重装载值：72MHz/3600 = 20kHz */
#define MOTOR_DUTY_MAX      1000     /* 占空比满量程（对应 ARR） */

/* 电流衰减模式：快衰减=关桥，电流走体二极管；慢衰减=下管续流，损耗更低。 */
typedef enum
{
  MOTOR_DECAY_FAST = 0,
  MOTOR_DECAY_SLOW = 1
} Motor_DecayMode;

typedef struct
{
  TIM_HandleTypeDef *htim;    /* 定时器句柄 */
  uint32_t channelA;          /* 正转 PWM 通道 */
  uint32_t channelB;          /* 反转 PWM 通道 */
  int16_t duty;               /* 当前占空比 [-1000,1000] */
  Motor_DecayMode decayMode;  /* 当前衰减模式 */
} Motor_Handle;

void Motor_Init(Motor_Handle *motor, TIM_HandleTypeDef *htim,
                uint32_t channelA, uint32_t channelB);
void Motor_SetDuty(Motor_Handle *motor, int16_t duty);
void Motor_SetDecayMode(Motor_Handle *motor, Motor_DecayMode mode);
Motor_DecayMode Motor_GetDecayMode(const Motor_Handle *motor);

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_H */
