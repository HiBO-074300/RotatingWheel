/**
  ******************************************************************************
  * @file    led.c
  * @brief   LED1/LED2 指示：由外部输入引脚电平直接映射（高电平亮 / 低电平灭）
  ******************************************************************************
  */

#include "led.h"
#include "as5600.h"

extern AS5600_Handle encoderAux;   /* 车轮编码器，用于 LED1 有效指示 */

static GPIO_PinState LED_InactiveLevel(void)
{
  return GPIO_PIN_SET;   /* 低电平点亮，故灭 = 高电平 */
}

void LED_Init(void)
{
  GPIO_InitTypeDef gpio;

  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_PWR_CLK_ENABLE();       /* PC13/PC14 属备份域，需开备份访问 */
  HAL_PWR_EnableBkUpAccess();

  gpio.Pin = LED1_GPIO_PIN | LED2_GPIO_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_GPIO_PORT, &gpio);

  HAL_GPIO_WritePin(LED_GPIO_PORT, LED1_GPIO_PIN, LED_InactiveLevel());
  HAL_GPIO_WritePin(LED_GPIO_PORT, LED2_GPIO_PIN, LED_InactiveLevel());
}

/** @brief 设置单个 LED：on=1 亮，on=0 灭 */
void LED_Set(uint8_t index, uint8_t on)
{
  GPIO_PinState level;

  level = (on != 0u) ? (GPIO_PinState)LED_ACTIVE_LEVEL : LED_InactiveLevel();
  if (index == 0u)
  {
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED1_GPIO_PIN, level);
  }
  else if (index == 1u)
  {
    HAL_GPIO_WritePin(LED_GPIO_PORT, LED2_GPIO_PIN, level);
  }
}

/** @brief LED1 = 车轮编码器是否有效，LED2 = PA7 每圈原点电平（高→亮，低→灭） */
void LED_MirrorInputs(void)
{
  LED_Set(0u, AS5600_IsDataValid(&encoderAux) ? 1u : 0u);
#if (STEER_TURN_INDEX_DEFINED != 0u)
  LED_Set(1u, (HAL_GPIO_ReadPin(STEER_TURN_INDEX_GPIO_PORT, STEER_TURN_INDEX_GPIO_PIN)
               == GPIO_PIN_SET) ? 1u : 0u);
#else
  LED_Set(1u, 0u);
#endif
}
