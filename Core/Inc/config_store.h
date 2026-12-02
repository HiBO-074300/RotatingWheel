/**
  ******************************************************************************
  * @file    config_store.h
  * @brief   Modbus 配置掉电保存：从机 ID、车轮最大速度、位置到位带
  ******************************************************************************
  */
#ifndef __CONFIG_STORE_H
#define __CONFIG_STORE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"

#define CONFIG_DEVICE_ID_DEFAULT   1u

typedef struct
{
  uint32_t magic;
  uint16_t deviceId;
  uint16_t maxSpeedMmS;
  uint16_t stopBandMm;
  uint16_t reserved;
} ConfigStore_Data;

extern ConfigStore_Data configStore;

void ConfigStore_Init(void);
HAL_StatusTypeDef ConfigStore_Save(uint16_t deviceId,
                                   uint16_t maxSpeedMmS,
                                   uint16_t stopBandMm);

#ifdef __cplusplus
}
#endif

#endif /* __CONFIG_STORE_H */
