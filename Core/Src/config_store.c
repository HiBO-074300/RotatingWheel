/**
  ******************************************************************************
  * @file    config_store.c
  * @brief   使用 STM32F1 最后一页 Flash 保存 Modbus 配置
  ******************************************************************************
  */
#include "config_store.h"
#include "control.h"
#include "stm32f1xx_hal_flash_ex.h"

#define CONFIG_STORE_MAGIC      0x52574D31u   /* "RWM1" */
#define CONFIG_FLASH_PAGE_SIZE  1024u

ConfigStore_Data configStore;

/** @brief 读取芯片 Flash 容量，返回最后一页起始地址 */
static uint32_t ConfigStore_GetPageAddress(void)
{
  uint16_t sizeK;
  uint32_t addr;

  sizeK = *(volatile uint16_t *)0x1FFFF7E0u;
  if ((sizeK == 0u) || (sizeK > 1024u))
  {
    sizeK = 64u;
  }
  addr = 0x08000000u + (((uint32_t)sizeK * 1024u) - CONFIG_FLASH_PAGE_SIZE);
  return addr;
}

/** @brief 上电加载配置；无效时使用默认值 */
void ConfigStore_Init(void)
{
  uint32_t addr = ConfigStore_GetPageAddress();
  const ConfigStore_Data *stored = (const ConfigStore_Data *)addr;

  configStore.magic = CONFIG_STORE_MAGIC;
  configStore.deviceId = CONFIG_DEVICE_ID_DEFAULT;
  configStore.maxSpeedMmS = WHEEL_MAX_SPEED_DEFAULT;
  configStore.stopBandMm = WHEEL_STOP_BAND_DEFAULT;
  configStore.reserved = 0u;

  if ((stored->magic == CONFIG_STORE_MAGIC) &&
      (stored->deviceId >= 1u) && (stored->deviceId <= 247u) &&
      (stored->maxSpeedMmS > 0u) &&
      (stored->stopBandMm > 0u))
  {
    configStore.deviceId = stored->deviceId;
    configStore.maxSpeedMmS = stored->maxSpeedMmS;
    configStore.stopBandMm = stored->stopBandMm;
  }
}

/** @brief 保存配置到最后一页 Flash */
HAL_StatusTypeDef ConfigStore_Save(uint16_t deviceId,
                                   uint16_t maxSpeedMmS,
                                   uint16_t stopBandMm)
{
  uint32_t addr;
  uint32_t pageError;
  FLASH_EraseInitTypeDef erase;
  uint16_t words[8];
  uint16_t i;
  HAL_StatusTypeDef result;

  if ((deviceId < 1u) || (deviceId > 247u) ||
      (maxSpeedMmS == 0u) || (stopBandMm == 0u))
  {
    return HAL_ERROR;
  }

  configStore.magic = CONFIG_STORE_MAGIC;
  configStore.deviceId = deviceId;
  configStore.maxSpeedMmS = maxSpeedMmS;
  configStore.stopBandMm = stopBandMm;
  configStore.reserved = 0u;

  addr = ConfigStore_GetPageAddress();
  words[0] = (uint16_t)(configStore.magic & 0xFFFFu);
  words[1] = (uint16_t)(configStore.magic >> 16);
  words[2] = configStore.deviceId;
  words[3] = configStore.maxSpeedMmS;
  words[4] = configStore.stopBandMm;
  words[5] = configStore.reserved;
  words[6] = 0u;
  words[7] = 0u;

  HAL_FLASH_Unlock();
  erase.TypeErase = FLASH_TYPEERASE_PAGES;
  erase.Banks = FLASH_BANK_1;
  erase.PageAddress = addr;
  erase.NbPages = 1u;
  result = HAL_FLASHEx_Erase(&erase, &pageError);
  if (result == HAL_OK)
  {
    for (i = 0u; i < 8u; i++)
    {
      result = HAL_FLASH_Program(FLASH_TYPEPROGRAM_HALFWORD,
                                 addr + ((uint32_t)i * 2u),
                                 (uint64_t)words[i]);
      if (result != HAL_OK)
      {
        break;
      }
    }
  }
  HAL_FLASH_Lock();
  return result;
}
