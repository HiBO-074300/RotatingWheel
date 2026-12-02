/**
  ******************************************************************************
  * @file    as5600.h
  * @brief   AS5600 磁编码器驱动（软件模拟 I2C），支持多路编码器
  ******************************************************************************
  */
#ifndef __AS5600_H
#define __AS5600_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define AS5600_I2C_ADDRESS        0x36u          /* 7位地址 */
#define AS5600_REG_ANGLE_HIGH     0x0Cu
#define AS5600_COUNTS_PER_TURN    4096           /* 一圈计数 */
#define AS5600_HALF_TURN          2048
#define AS5600_READ_PERIOD_MS     1u             /* 读取周期：1ms */

/* ---- 车轮 AS5600：第一路软件 I2C（原 PB10=SCL / PB11=SDA） ---- */
#define WHEEL_SW_SCL_PORT         GPIOB
#define WHEEL_SW_SCL_PIN          GPIO_PIN_10
#define WHEEL_SW_SDA_PORT         GPIOB
#define WHEEL_SW_SDA_PIN          GPIO_PIN_11

/* ---- 转向 AS5600：第二路软件 I2C ----
   PB8=SCL / PB9=SDA（与车轮那路 PB10/PB11 同顺序）。
   这两脚由 AS5600_InitOnPins() 配置为推挽输出，不要再当普通 GPIO 输入用。 */
#define STEER_SW_SCL_PORT         GPIOB
#define STEER_SW_SCL_PIN          GPIO_PIN_8
#define STEER_SW_SDA_PORT         GPIOB
#define STEER_SW_SDA_PIN          GPIO_PIN_9

/* ---- 转向一圈的零位/复位点输入：PA7 ----
   这是转向机构每转一圈触发一次的索引信号（输入），不是给 AS5600 发复位。
   上电回零用 PA7 建立整圈 0° 基准；运行中的跨圈由 AS5600_Update() 累计位置跟踪。
   PA7 用 EXTI 捕获边沿，不靠 1ms 轮询，窄脉冲也不会漏。
   有效电平暂按低电平处理；若实际是高有效，只改 ACTIVE_LEVEL 即可。 */
#define STEER_TURN_INDEX_DEFINED       1u
#define STEER_TURN_INDEX_GPIO_PORT     GPIOA
#define STEER_TURN_INDEX_GPIO_PIN      GPIO_PIN_7
#define STEER_TURN_INDEX_ACTIVE_LEVEL  GPIO_PIN_RESET   /* 低电平有效 */

typedef struct
{
  GPIO_TypeDef *SCL_Port;
  uint16_t      SCL_Pin;
  GPIO_TypeDef *SDA_Port;
  uint16_t      SDA_Pin;
} AS5600_SoftI2C_Pins;

typedef struct
{
  AS5600_SoftI2C_Pins i2c;   /* 本编码器对应的软件 I2C 引脚 */
  uint16_t raw;           /* 0~4095 原始角度 */
  int16_t lastRaw;        /* 上次原始角度，用于累计位置 */
  int32_t position;       /* 累计位置（可超过一圈、可为负） */
  uint8_t initialized;
  uint8_t lastReadOK;
  uint8_t lastStatus;     /* 软件 I2C 读结果：0=成功 1=无应答 */
} AS5600_Handle;

HAL_StatusTypeDef AS5600_Init(AS5600_Handle *encoder);  /* 车轮：默认 PB10/PB11 */
HAL_StatusTypeDef AS5600_InitOnPins(AS5600_Handle *encoder,
                                    GPIO_TypeDef *sclPort, uint16_t sclPin,
                                    GPIO_TypeDef *sdaPort, uint16_t sdaPin);
HAL_StatusTypeDef AS5600_Update(AS5600_Handle *encoder);   /* 读角度并累计位置，1ms 调用 */
int32_t AS5600_GetPosition(const AS5600_Handle *encoder);  /* 取累计位置 */
uint8_t AS5600_IsDataValid(const AS5600_Handle *encoder);  /* 数据是否有效 */

void AS5600_SteerIndexInit(void);     /* 转向一圈复位点：上拉输入 */
uint8_t AS5600_SteerIndexRead(void);  /* 返回 1=当前处于复位点有效电平 */

#ifdef __cplusplus
}
#endif

#endif /* __AS5600_H */
