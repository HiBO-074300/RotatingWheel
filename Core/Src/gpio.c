/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   GPIO 初始化：LED 指示、电机使能(MOTOR_EN)、无线模块控制脚(WX_CS/WX_SET)
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"

/** @brief GPIO 初始化 */
void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO 时钟 */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* 输出初始电平：LED 灭；MOTOR_EN 置高（电机驱动使能）；WX 脚置低 */
  HAL_GPIO_WritePin(GPIOC, LED1_Pin | LED2_Pin, GPIO_PIN_RESET);
  HAL_GPIO_WritePin(MOTOR_EN_GPIO_Port, MOTOR_EN_Pin, GPIO_PIN_SET);
  HAL_GPIO_WritePin(GPIOB, WX_SET_Pin | WX_CS_Pin, GPIO_PIN_RESET);

  /* PC13/PC14 -> 推挽输出，LED */
  GPIO_InitStruct.Pin = LED1_Pin | LED2_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* PA12 -> 推挽输出，电机使能脚（保持高电平电机才出力） */
  GPIO_InitStruct.Pin = MOTOR_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(MOTOR_EN_GPIO_Port, &GPIO_InitStruct);

  /* PB4(WX_SET) / PB5(WX_CS) -> 推挽输出，无线模块模式与片选 */
  GPIO_InitStruct.Pin = WX_SET_Pin | WX_CS_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);

  /* PB8/PB9 是转向 AS5600 的软件 I2C（SCL/SDA），
     由 AS5600_InitOnPins() 配置，不在这里初始化为普通输入。 */
}
