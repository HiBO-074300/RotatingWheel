/**
  ******************************************************************************
  * @file    modbus_slave.h
  * @brief   RS485 Modbus RTU 从机接口
  ******************************************************************************
  */
#ifndef __MODBUS_SLAVE_H
#define __MODBUS_SLAVE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define RS485_DE_GPIO_PORT        GPIOA
#define RS485_DE_PIN              GPIO_PIN_4

extern uint8_t modbusRxByte;

typedef struct
{
  uint16_t bytes;         /* USART2 收到的字节数 */
  uint16_t frames;        /* 收到的完整帧数 */
  uint16_t crcFail;       /* CRC 错误帧数 */
  uint8_t lastFunc;       /* 最近功能码 */
  uint8_t lastException;  /* 最近异常码，0=无 */
  uint8_t rawAddr;        /* 最近收到的首字节 */
  uint8_t rawFunc;        /* 最近收到的第二字节 */
  uint16_t rxLen;         /* 最近帧长度 */
} ModbusDebug;

void Modbus_GetDebug(ModbusDebug *debug);
void Modbus_Init(void);
void Modbus_Task(void);
void Modbus_OnRxByte(uint8_t byte);
uint8_t Modbus_GetDeviceId(void);

#ifdef __cplusplus
}
#endif

#endif /* __MODBUS_SLAVE_H */
