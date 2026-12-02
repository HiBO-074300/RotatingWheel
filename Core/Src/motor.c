/**
  ******************************************************************************
  * @file    motor.c
  * @brief   电机 PWM 驱动：两路 PWM 控制一个电机，一路输出、另一路固定 0%
  *          正转：channelA=PWM，channelB=0%；反转：channelA=0%，channelB=PWM
  ******************************************************************************
  */

#include "motor.h"

/** @brief 初始化：绑定定时器与两个通道，占空比归零并启动 PWM */
void Motor_Init(Motor_Handle *motor, TIM_HandleTypeDef *htim,
                uint32_t channelA, uint32_t channelB)
{
  motor->htim = htim;
  motor->channelA = channelA;
  motor->channelB = channelB;
  motor->duty = 0;
  motor->decayMode = MOTOR_DECAY_FAST;

  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, 0u);
  __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, 0u);
  (void)HAL_TIM_PWM_Start(motor->htim, motor->channelA);
  (void)HAL_TIM_PWM_Start(motor->htim, motor->channelB);
}

/** @brief 设置占空比：正值正转、负值反转、0 停止 */
void Motor_SetDuty(Motor_Handle *motor, int16_t duty)
{
  int32_t magnitude;
  uint32_t compare;
  uint32_t compareDecay;
  uint32_t full = (uint32_t)MOTOR_PWM_ARR + 1u;

  /* 限幅到满量程 */
  if (duty > MOTOR_DUTY_MAX)
  {
    duty = MOTOR_DUTY_MAX;
  }
  else if (duty < -MOTOR_DUTY_MAX)
  {
    duty = -MOTOR_DUTY_MAX;
  }

  motor->duty = duty;
  magnitude = (duty >= 0) ? (int32_t)duty : -(int32_t)duty;
  compare = (uint32_t)((magnitude * ((int32_t)MOTOR_PWM_ARR + 1)) / MOTOR_DUTY_MAX);
  compareDecay = full - compare;

  if (motor->decayMode == MOTOR_DECAY_SLOW)
  {
    /* 慢衰减：一个输入固定 100%，另一个用反相 PWM 形成下管续流。
       正转 IN1=1、IN2=反相PWM；反转 IN2=1、IN1=反相PWM。 */
    if (duty > 0)
    {
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, full);
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, compareDecay);
    }
    else if (duty < 0)
    {
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, compareDecay);
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, full);
    }
    else
    {
      /* 慢衰减零占空比 = 刹车保持 */
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, full);
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, full);
    }
  }
  else
  {
    /* 快衰减：一路 PWM，另一路固定 0%，关断期间电流走体二极管。 */
    if (duty >= 0)
    {
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, compare);
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, 0u);
    }
    else
    {
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelA, 0u);
      __HAL_TIM_SET_COMPARE(motor->htim, motor->channelB, compare);
    }
  }
}

void Motor_SetDecayMode(Motor_Handle *motor, Motor_DecayMode mode)
{
  if (motor == 0)
  {
    return;
  }
  mode = (mode == MOTOR_DECAY_SLOW) ? MOTOR_DECAY_SLOW : MOTOR_DECAY_FAST;
  if (motor->decayMode != mode)
  {
    motor->decayMode = mode;
    Motor_SetDuty(motor, motor->duty);   /* 立即按新模式重写当前 PWM */
  }
}

Motor_DecayMode Motor_GetDecayMode(const Motor_Handle *motor)
{
  if (motor == 0)
  {
    return MOTOR_DECAY_FAST;
  }
  return motor->decayMode;
}
