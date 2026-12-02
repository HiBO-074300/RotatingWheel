/**
  ******************************************************************************
  * @file    as5600.c
  * @brief   AS5600 磁编码器驱动：软件模拟 I2C，支持多路（车轮 / 转向）
  *          改用软件 I2C 是因为 STM32F1 硬件 I2C2 遇到 NACK 会锁死在 BUSY，
  *          且开漏上拉不足时通信不可靠；软件模拟用推挽输出，不依赖外部上拉。
  ******************************************************************************
  */

#include "as5600.h"

/* ---- 软件 I2C 位延时：72MHz 下约 4us，满足标准模式 100kHz 时序 ---- */
static void SW_I2C_Delay(void)
{
  volatile uint16_t d = 100u;
  while (d-- != 0u)
  {
  }
}

/** @brief 按端口开 GPIO 时钟 */
static void SW_I2C_EnableClock(GPIO_TypeDef *port)
{
  if (port == GPIOA)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();
  }
  else if (port == GPIOB)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();
  }
  else if (port == GPIOC)
  {
    __HAL_RCC_GPIOC_CLK_ENABLE();
  }
#ifdef GPIOD
  else if (port == GPIOD)
  {
    __HAL_RCC_GPIOD_CLK_ENABLE();
  }
#endif
}

/** @brief 动态切换 SDA 方向：input=1 上拉输入，input=0 50MHz 推挽输出
  *        F1 的 CRL/CRH 每引脚占 4 bit；PB9 -> CRH[7:4]，PB11 -> CRH[15:12]。
  */
static void SW_I2C_SdaDir(const AS5600_SoftI2C_Pins *i2c, uint8_t input)
{
  uint32_t pin = (uint32_t)i2c->SDA_Pin;
  uint32_t pos = 0u;
  volatile uint32_t *cr;

  while (((pin >> pos) & 1u) == 0u)
  {
    pos++;
  }

  if (pos < 8u)
  {
    cr = &(i2c->SDA_Port->CRL);
  }
  else
  {
    cr = &(i2c->SDA_Port->CRH);
    pos -= 8u;
  }
  pos *= 4u;

  *cr &= ~(0xFu << pos);
  if (input != 0u)
  {
    *cr |= (0x8u << pos);                 /* CNF=10 上拉输入, MODE=00 */
    i2c->SDA_Port->BSRR = i2c->SDA_Pin;   /* 释放总线为高 */
  }
  else
  {
    *cr |= (0x3u << pos);                 /* CNF=00 推挽输出, MODE=11(50MHz) */
  }
}

#define SCL_H(i2c)     ((i2c)->SCL_Port->BSRR = (i2c)->SCL_Pin)
#define SCL_L(i2c)     ((i2c)->SCL_Port->BRR  = (i2c)->SCL_Pin)
#define SDA_H(i2c)     ((i2c)->SDA_Port->BSRR = (i2c)->SDA_Pin)
#define SDA_L(i2c)     ((i2c)->SDA_Port->BRR  = (i2c)->SDA_Pin)
#define SDA_READ(i2c)  (((i2c)->SDA_Port->IDR & (i2c)->SDA_Pin) != 0u)

/** @brief 软件 I2C GPIO 初始化：SCL/SDA 推挽输出，空闲拉高 */
static void SW_I2C_Init(const AS5600_SoftI2C_Pins *i2c)
{
  GPIO_InitTypeDef gpio;

  SW_I2C_EnableClock(i2c->SCL_Port);
  SW_I2C_EnableClock(i2c->SDA_Port);

  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;

  gpio.Pin = i2c->SCL_Pin;
  HAL_GPIO_Init(i2c->SCL_Port, &gpio);
  gpio.Pin = i2c->SDA_Pin;
  HAL_GPIO_Init(i2c->SDA_Port, &gpio);

  SCL_H(i2c);
  SDA_H(i2c);
}

/** @brief 起始信号：SCL 高时 SDA 由高变低 */
static void SW_I2C_Start(const AS5600_SoftI2C_Pins *i2c)
{
  SW_I2C_SdaDir(i2c, 0u);
  SDA_H(i2c);
  SCL_H(i2c);
  SW_I2C_Delay();
  SDA_L(i2c);
  SW_I2C_Delay();
  SCL_L(i2c);
  SW_I2C_Delay();
}

/** @brief 停止信号：SCL 高时 SDA 由低变高 */
static void SW_I2C_Stop(const AS5600_SoftI2C_Pins *i2c)
{
  SW_I2C_SdaDir(i2c, 0u);
  SCL_L(i2c);
  SDA_L(i2c);
  SW_I2C_Delay();
  SCL_H(i2c);
  SW_I2C_Delay();
  SDA_H(i2c);
  SW_I2C_Delay();
}

/** @brief 主机发送一字节并读应答，返回 0=收到ACK / 1=无ACK */
static uint8_t SW_I2C_SendByte(const AS5600_SoftI2C_Pins *i2c, uint8_t data)
{
  uint8_t i;
  uint8_t ack;

  SW_I2C_SdaDir(i2c, 0u);
  for (i = 0u; i < 8u; i++)
  {
    if ((data & 0x80u) != 0u)
    {
      SDA_H(i2c);
    }
    else
    {
      SDA_L(i2c);
    }
    data <<= 1;
    SW_I2C_Delay();
    SCL_H(i2c);
    SW_I2C_Delay();
    SCL_L(i2c);
    SW_I2C_Delay();
  }

  /* 第 9 个时钟：释放 SDA（上拉输入），读从机应答 */
  SW_I2C_SdaDir(i2c, 1u);
  SW_I2C_Delay();
  SCL_H(i2c);
  SW_I2C_Delay();
  ack = SDA_READ(i2c) ? 1u : 0u;   /* SDA=0 表示 ACK */
  SCL_L(i2c);
  SW_I2C_Delay();
  SW_I2C_SdaDir(i2c, 0u);
  return ack;
}

/** @brief 主机读一字节，第 9 个时钟发 ACK(ack=1) 或 NACK(ack=0) */
static uint8_t SW_I2C_ReadByte(const AS5600_SoftI2C_Pins *i2c, uint8_t ack)
{
  uint8_t i;
  uint8_t data = 0u;

  SW_I2C_SdaDir(i2c, 1u);
  for (i = 0u; i < 8u; i++)
  {
    SCL_L(i2c);
    SW_I2C_Delay();
    SCL_H(i2c);
    SW_I2C_Delay();
    data <<= 1;
    if (SDA_READ(i2c) != 0u)
    {
      data |= 0x01u;
    }
    SW_I2C_Delay();
  }
  SCL_L(i2c);
  SW_I2C_Delay();

  /* 第 9 个时钟：主机发 ACK/NACK */
  SW_I2C_SdaDir(i2c, 0u);
  if (ack != 0u)
  {
    SDA_L(i2c);
  }
  else
  {
    SDA_H(i2c);
  }
  SW_I2C_Delay();
  SCL_H(i2c);
  SW_I2C_Delay();
  SCL_L(i2c);
  SW_I2C_Delay();
  SDA_H(i2c);
  return data;
}

/** @brief 读寄存器连续 len 字节：返回 0=成功 / 1=某步无应答 */
static uint8_t SW_I2C_ReadRegs(const AS5600_SoftI2C_Pins *i2c,
                               uint8_t devAddr, uint8_t regAddr,
                               uint8_t *buf, uint8_t len)
{
  uint8_t i;
  uint8_t err = 0u;

  SW_I2C_Start(i2c);
  if (SW_I2C_SendByte(i2c, (uint8_t)(devAddr << 1)) != 0u)   /* 写：设备地址 */
  {
    err = 1u;
  }
  if (SW_I2C_SendByte(i2c, regAddr) != 0u)                    /* 寄存器地址 */
  {
    err = 1u;
  }

  SW_I2C_Start(i2c);                                          /* 重复起始 */
  if (SW_I2C_SendByte(i2c, (uint8_t)((devAddr << 1) | 0x01u)) != 0u)  /* 读：设备地址 */
  {
    err = 1u;
  }

  for (i = 0u; i < len; i++)
  {
    buf[i] = SW_I2C_ReadByte(i2c, (i < (uint8_t)(len - 1u)) ? 1u : 0u);
  }
  SW_I2C_Stop(i2c);
  return err;
}

/** @brief 读 12 位原始角度：0x0C 低 4 位是 ANGLE[11:8]，0x0D 是 ANGLE[7:0] */
static HAL_StatusTypeDef AS5600_ReadRaw(AS5600_Handle *encoder, uint16_t *raw)
{
  uint8_t buffer[2];

  if (SW_I2C_ReadRegs(&encoder->i2c, AS5600_I2C_ADDRESS, AS5600_REG_ANGLE_HIGH,
                      buffer, 2u) != 0u)
  {
    return HAL_ERROR;
  }
  *raw = (uint16_t)((((uint16_t)buffer[0] & 0x000Fu) << 8) | (uint16_t)buffer[1]);
  return HAL_OK;
}

/** @brief 初始化：指定软件 I2C 引脚，读一次角度建立基准 */
HAL_StatusTypeDef AS5600_InitOnPins(AS5600_Handle *encoder,
                                    GPIO_TypeDef *sclPort, uint16_t sclPin,
                                    GPIO_TypeDef *sdaPort, uint16_t sdaPin)
{
  encoder->i2c.SCL_Port = sclPort;
  encoder->i2c.SCL_Pin = sclPin;
  encoder->i2c.SDA_Port = sdaPort;
  encoder->i2c.SDA_Pin = sdaPin;

  SW_I2C_Init(&encoder->i2c);

  encoder->raw = 0u;
  encoder->lastRaw = 0;
  encoder->position = 0;
  encoder->initialized = 1u;   /* 标记已初始化；有效性由 lastReadOK 实时反映 */
  encoder->lastReadOK = 0u;
  encoder->lastStatus = 0u;

  encoder->lastStatus = (uint8_t)AS5600_ReadRaw(encoder, &encoder->raw);
  if (encoder->lastStatus != HAL_OK)
  {
    return HAL_ERROR;
  }
  encoder->lastRaw = (int16_t)encoder->raw;
  encoder->lastReadOK = 1u;
  return HAL_OK;
}

/** @brief 车轮编码器默认初始化（PB10/PB11） */
HAL_StatusTypeDef AS5600_Init(AS5600_Handle *encoder)
{
  return AS5600_InitOnPins(encoder,
                           WHEEL_SW_SCL_PORT, WHEEL_SW_SCL_PIN,
                           WHEEL_SW_SDA_PORT, WHEEL_SW_SDA_PIN);
}

/** @brief 更新：读角度，按最短路径累计位置（处理 0/4095 跨越） */
HAL_StatusTypeDef AS5600_Update(AS5600_Handle *encoder)
{
  uint16_t raw;
  int32_t delta;
  HAL_StatusTypeDef result;

  result = AS5600_ReadRaw(encoder, &raw);
  encoder->lastStatus = (uint8_t)result;
  if (result != HAL_OK)
  {
    encoder->lastReadOK = 0u;
    return result;
  }
  encoder->lastReadOK = 1u;

  encoder->raw = raw;
  delta = (int32_t)raw - (int32_t)encoder->lastRaw;
  if (delta > AS5600_HALF_TURN)
  {
    delta -= AS5600_COUNTS_PER_TURN;
  }
  else if (delta < -AS5600_HALF_TURN)
  {
    delta += AS5600_COUNTS_PER_TURN;
  }
  encoder->position += delta;
  encoder->lastRaw = (int16_t)raw;
  return HAL_OK;
}

/** @brief 取累计位置 */
int32_t AS5600_GetPosition(const AS5600_Handle *encoder)
{
  return encoder->position;
}

/** @brief 数据是否有效：初始化过且最近读成功 */
uint8_t AS5600_IsDataValid(const AS5600_Handle *encoder)
{
  if ((encoder->initialized != 0u) && (encoder->lastReadOK != 0u))
  {
    return 1u;
  }
  return 0u;
}

/** @brief 转向一圈复位点初始化：PA7 上拉输入 */
void AS5600_SteerIndexInit(void)
{
#if (STEER_TURN_INDEX_DEFINED != 0u)
  GPIO_InitTypeDef gpio;

  SW_I2C_EnableClock(STEER_TURN_INDEX_GPIO_PORT);
  gpio.Pin = STEER_TURN_INDEX_GPIO_PIN;
  gpio.Mode = GPIO_MODE_IT_RISING_FALLING;  /* 硬件捕获边沿，避免窄脉冲被轮询漏掉 */
  gpio.Pull = GPIO_PULLUP;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(STEER_TURN_INDEX_GPIO_PORT, &gpio);

  HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5u, 0u);
  HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
#endif
}

/** @brief 读转向一圈复位点：返回 1 表示当前处于有效电平 */
uint8_t AS5600_SteerIndexRead(void)
{
#if (STEER_TURN_INDEX_DEFINED != 0u)
  return (HAL_GPIO_ReadPin(STEER_TURN_INDEX_GPIO_PORT, STEER_TURN_INDEX_GPIO_PIN)
          == (GPIO_PinState)STEER_TURN_INDEX_ACTIVE_LEVEL) ? 1u : 0u;
#else
  return 0u;
#endif
}
