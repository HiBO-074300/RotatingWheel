/**
  ******************************************************************************
  * @file    rf_module.c
  * @brief   无线模块初始化与配置：USART1 PB6/PB7
  *          上电发送厂商配置帧，CS 保持常使能；诊断日志已移除，
  *          编码器状态由 main.c 直接通过 USART1 上报。
  ******************************************************************************
  */

#include "rf_module.h"
#include "usart.h"

/* 模块上电配置帧（厂商固定序列） */
static const uint8_t s_moduleCfg[] =
{
  0xAA, 0x5A, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,
  0x04, 0x00, 0x64, 0x00, 0x00, 0x00, 0x12, 0x00, 0x7E
};

static void RF_SendBytes(const uint8_t *data, uint16_t length);

/** @brief CS 片选：enable=1 拉到有效电平（低），模块常使能 */
static void RF_SetCs(uint8_t enable)
{
  GPIO_PinState level;

  level = (enable != 0u) ? (GPIO_PinState)WX_CS_ACTIVE_LEVEL
                         : (GPIO_PinState)(~WX_CS_ACTIVE_LEVEL & 0x01u);
  HAL_GPIO_WritePin(WX_CS_GPIO_PORT, WX_CS_GPIO_PIN, level);
}

/** @brief SET 脚：高=正常收发，低=配置模式 */
static void RF_SetMode(uint8_t configMode)
{
  GPIO_PinState level;

  level = (configMode != 0u) ? (GPIO_PinState)WX_SET_CONFIG_LEVEL
                             : (GPIO_PinState)WX_SET_TX_LEVEL;
  HAL_GPIO_WritePin(WX_SET_GPIO_PORT, WX_SET_GPIO_PIN, level);
}

/** @brief 底层发送：CS 保持常使能（模块不使能时收不到数据） */
static void RF_SendBytes(const uint8_t *data, uint16_t length)
{
  uint32_t tickstart;

  RF_SetCs(1u);
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)data, length, RF_UART_TIMEOUT_MS);
  tickstart = HAL_GetTick();
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET)
  {
    if ((HAL_GetTick() - tickstart) > RF_UART_TIMEOUT_MS)
    {
      break;
    }
  }
  RF_SetCs(1u);   /* 保持常使能 */
}

/** @brief 初始化：发模块配置帧，然后回到正常收发模式 */
void RF_Init(void)
{
  RF_SetCs(1u);
  RF_SetMode(0u);
  RF_SetMode(1u);
  RF_SendBytes(s_moduleCfg, (uint16_t)sizeof(s_moduleCfg));
  HAL_Delay(RF_MODULE_CFG_HOLD_MS);
  RF_SetMode(0u);
}
