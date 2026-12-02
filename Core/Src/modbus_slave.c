/**
  ******************************************************************************
  * @file    modbus_slave.c
  * @brief   RS485 Modbus RTU 从机：USART2 + PA4 DE，寄存器映射与命令执行
  ******************************************************************************
  */
#include "modbus_slave.h"
#include "usart.h"
#include "control.h"
#include "as5600.h"
#include "config_store.h"

/* 1=保留无线原始帧/P/T 调试输出；正式运行必须为 0，避免阻塞主循环。 */
#define MODBUS_VERBOSE_DEBUG         0

#if MODBUS_VERBOSE_DEBUG
#define MODBUS_DEBUG_MARK(c)         Modbus_DebugMark(c)
#define MODBUS_DEBUG_DUMP(b, l)      Modbus_DumpRaw((b), (l))
#else
#define MODBUS_DEBUG_MARK(c)         do { } while (0)
#define MODBUS_DEBUG_DUMP(b, l)      do { } while (0)
#endif

#define MODBUS_FC_READ_HOLDING      0x03u
#define MODBUS_FC_WRITE_SINGLE      0x06u
#define MODBUS_FC_WRITE_MULTI       0x10u

#define MODBUS_RX_MAX               64u
#define MODBUS_RX_RING_SIZE         128u
#define MODBUS_RX_TIMEOUT_MS        20u
#define MODBUS_FW_VERSION           0x0100u
#define MODBUS_NO_COMMAND           0xFFFFu

/* 寄存器地址 */
#define REG_DEV_ID                  0x0000u
#define REG_FW_VER                  0x0001u
#define REG_STATUS                  0x0002u
#define REG_FAULT                   0x0003u

#define REG_WHEEL_COUNTS_PER_REV    0x0011u
#define REG_WHEEL_MAX_SPEED         0x0012u
#define REG_WHEEL_STOP_BAND         0x0013u
#define REG_STEER_GEAR_RATIO        0x0014u
#define REG_STEER_COUNTS_PER_DEG    0x0015u
#define REG_STEER_STOP_BAND         0x0016u

#define REG_WHEEL_MODE              0x0020u
#define REG_WHEEL_SPEED_SET         0x0021u
#define REG_WHEEL_DIST_HI           0x0022u
#define REG_WHEEL_DIST_LO           0x0023u
#define REG_WHEEL_POS_SPEED         0x0024u
#define REG_WHEEL_TRIG              0x0025u
#define REG_WHEEL_DECAY_MODE        0x0026u

#define REG_WHEEL_SPEED_NOW         0x0030u
#define REG_WHEEL_POS_HI            0x0031u
#define REG_WHEEL_POS_LO            0x0032u
#define REG_WHEEL_DONE              0x0033u

#define REG_STEER_MODE              0x0040u
#define REG_STEER_ANGLE_SET         0x0041u
#define REG_STEER_TRIG              0x0042u
#define REG_STEER_DECAY_MODE        0x0043u

#define REG_STEER_ANGLE_NOW         0x0050u
#define REG_STEER_HOME_STATE        0x0051u
#define REG_STEER_HOME_ERR          0x0052u
#define REG_STEER_DONE              0x0053u

#define REG_GLOBAL_CMD              0x0060u
#define REG_CMD_RESULT              0x0061u
#define REG_DEV_ID_CFG              0x07F0u

/* 命令结果 */
#define RESULT_OK                   0u
#define RESULT_INVALID_MODE         1u
#define RESULT_NOT_HOMED            2u
#define RESULT_BUSY                 3u
#define RESULT_PARAM_ERROR          4u
#define RESULT_SAVE_FAIL            5u

uint8_t modbusRxByte;

static uint8_t rxBuf[MODBUS_RX_MAX];
static uint8_t rxRing[MODBUS_RX_RING_SIZE];
static volatile uint16_t rxHead;
static volatile uint16_t rxTail;
static uint16_t rxLen;
static uint16_t expectedLen;
static uint32_t rxTick;
static uint8_t frameReady;
static uint8_t frameIgnored;
static uint8_t currentFrameIsBroadcast;

static uint8_t deviceId;
static uint16_t faultCode;
static uint16_t cmdResult;
static ModbusDebug modbusDebug;

static uint16_t pendingWheelMode;
static int16_t pendingWheelSpeed;
static int32_t pendingWheelDist;
static uint16_t pendingWheelPosSpeed;

static uint16_t pendingSteerMode;
static int16_t pendingSteerAngle;

extern AS5600_Handle encoderAux;
extern AS5600_Handle encoderSteer;

/** @brief Modbus CRC16 */
static uint16_t Modbus_Crc16(const uint8_t *data, uint16_t length)
{
  uint16_t crc = 0xFFFFu;
  uint16_t i;
  uint8_t bit;
  uint8_t j;

  for (i = 0u; i < length; i++)
  {
    crc ^= (uint16_t)data[i];
    for (j = 0u; j < 8u; j++)
    {
      bit = (uint8_t)(crc & 0x0001u);
      crc >>= 1;
      if (bit != 0u)
      {
        crc ^= 0xA001u;
      }
    }
  }
  return crc;
}

/** @brief 发送一帧，自动控制 PA4 方向 */
static void Modbus_Send(uint8_t *buf, uint16_t length)
{
  uint16_t crc;

  crc = Modbus_Crc16(buf, length);
  buf[length++] = (uint8_t)(crc & 0xFFu);
  buf[length++] = (uint8_t)(crc >> 8);

  HAL_GPIO_WritePin(RS485_DE_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_SET);
  (void)HAL_UART_Transmit(&huart2, buf, length, 100u);
  while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC) == RESET)
  {
  }
  HAL_GPIO_WritePin(RS485_DE_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_RESET);

#if MODBUS_VERBOSE_DEBUG
  /* 无线调试标记：T=从机已尝试发送 Modbus 响应 */
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)"T\r\n", 3u, 50u);
#endif
}

#if MODBUS_VERBOSE_DEBUG
/** @brief 无线调试单字符标记 */
static void Modbus_DebugMark(char mark)
{
  char out[3];
  out[0] = mark;
  out[1] = '\r';
  out[2] = '\n';
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)out, 3u, 50u);
}

/** @brief 通过无线调试口转发 USART2 实际收到的原始字节 */
static void Modbus_DumpRaw(const uint8_t *data, uint16_t length)
{
  static const char hex[] = "0123456789ABCDEF";
  char out[64];
  uint8_t index = 0u;
  uint16_t i;
  uint16_t count = (length > 16u) ? 16u : length;

  out[index++] = 'D';
  out[index++] = (char)('0' + (count / 10u));
  out[index++] = (char)('0' + (count % 10u));
  out[index++] = ':';
  for (i = 0u; i < count; i++)
  {
    out[index++] = hex[(data[i] >> 4) & 0x0Fu];
    out[index++] = hex[data[i] & 0x0Fu];
    if ((i + 1u) < count)
    {
      out[index++] = ' ';
    }
  }
  out[index++] = ' ';
  out[index++] = 'I';
  out[index++] = (char)('0' + ((deviceId / 100u) % 10u));
  out[index++] = (char)('0' + ((deviceId / 10u) % 10u));
  out[index++] = (char)('0' + (deviceId % 10u));
  out[index++] = '\r';
  out[index++] = '\n';
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)out, index, 200u);
}
#endif /* MODBUS_VERBOSE_DEBUG */

/** @brief 发送异常响应 */
static void Modbus_SendException(uint8_t function, uint8_t exceptionCode)
{
  uint8_t buf[8];

  modbusDebug.lastException = exceptionCode;
  if (currentFrameIsBroadcast != 0u)
  {
    return;
  }
  buf[0] = deviceId;
  buf[1] = (uint8_t)(function | 0x80u);
  buf[2] = exceptionCode;
  Modbus_Send(buf, 3u);
}

/** @brief 组装 STATUS 寄存器 */
static uint16_t Modbus_GetStatus(void)
{
  uint16_t status = 0u;
  int32_t current;
  int32_t error;

  if (AS5600_IsDataValid(&encoderAux) != 0u)
  {
    status |= 0x0001u;
  }
  if (AS5600_IsDataValid(&encoderSteer) != 0u)
  {
    status |= 0x0002u;
  }
  if (steer.homeState == STEER_HOME_DONE)
  {
    status |= 0x0004u;
  }
  if (faultCode != 0u)
  {
    status |= 0x0008u;
  }
  if ((wheelSpeed.mode != 0u) && (WheelSpeed_IsPositionDone() == 0u))
  {
    status |= 0x0010u;
  }
  if ((steer.homeState == STEER_HOME_DONE) &&
      (steer.duty != 0))
  {
    status |= 0x0020u;
  }
  if (WheelSpeed_IsPositionDone() != 0u)
  {
    status |= 0x0040u;
  }

  current = Steer_GetCurrentDegrees();
  error = steer.target - current;
  if (error > (STEER_ANGLE_FULL_DEG / 2))
  {
    error -= STEER_ANGLE_FULL_DEG;
  }
  else if (error < -(STEER_ANGLE_FULL_DEG / 2))
  {
    error += STEER_ANGLE_FULL_DEG;
  }
  error = (error >= 0) ? error : -error;
  if ((steer.homeState == STEER_HOME_DONE) &&
      (error <= (int32_t)steerStopBandDeg))
  {
    status |= 0x0080u;
  }
  return status;
}

/** @brief 读取保持寄存器，0=OK / 1=非法地址 */
static uint8_t Modbus_ReadRegister(uint16_t addr, uint16_t *value)
{
  uint32_t pos;

  switch (addr)
  {
    case REG_DEV_ID:             *value = deviceId; break;
    case REG_FW_VER:             *value = MODBUS_FW_VERSION; break;
    case REG_STATUS:             *value = Modbus_GetStatus(); break;
    case REG_FAULT:              *value = faultCode; break;
    case REG_WHEEL_COUNTS_PER_REV:*value = WHEEL_COUNTS_PER_REV; break;
    case REG_WHEEL_MAX_SPEED:    *value = wheelSpeed.maxSpeedMmS; break;
    case REG_WHEEL_STOP_BAND:    *value = wheelSpeed.stopBandMm; break;
    case REG_STEER_GEAR_RATIO:   *value = 3u; break;
    case REG_STEER_COUNTS_PER_DEG:*value = STEER_COUNTS_PER_DEGREE; break;
    case REG_STEER_STOP_BAND:    *value = steerStopBandDeg; break;

    case REG_WHEEL_MODE:         *value = pendingWheelMode; break;
    case REG_WHEEL_SPEED_SET:    *value = (uint16_t)pendingWheelSpeed; break;
    case REG_WHEEL_DIST_HI:      *value = (uint16_t)(((uint32_t)pendingWheelDist) >> 16); break;
    case REG_WHEEL_DIST_LO:      *value = (uint16_t)pendingWheelDist; break;
    case REG_WHEEL_POS_SPEED:    *value = pendingWheelPosSpeed; break;
    case REG_WHEEL_TRIG:         *value = 0u; break;
    case REG_WHEEL_DECAY_MODE:   *value = (uint16_t)WheelSpeed_GetDecayMode(); break;

    case REG_WHEEL_SPEED_NOW:    *value = (uint16_t)WheelSpeed_GetSpeedMmS(); break;
    case REG_WHEEL_POS_HI:
      pos = (uint32_t)WheelSpeed_GetPositionMm();
      *value = (uint16_t)(pos >> 16);
      break;
    case REG_WHEEL_POS_LO:
      pos = (uint32_t)WheelSpeed_GetPositionMm();
      *value = (uint16_t)pos;
      break;
    case REG_WHEEL_DONE:         *value = WheelSpeed_IsPositionDone(); break;

    case REG_STEER_MODE:         *value = pendingSteerMode; break;
    case REG_STEER_ANGLE_SET:    *value = (uint16_t)pendingSteerAngle; break;
    case REG_STEER_TRIG:         *value = 0u; break;
    case REG_STEER_DECAY_MODE:   *value = (uint16_t)Steer_GetDecayMode(); break;

    case REG_STEER_ANGLE_NOW:    *value = (uint16_t)Steer_GetCurrentDegrees(); break;
    case REG_STEER_HOME_STATE:   *value = (uint16_t)steer.homeState; break;
    case REG_STEER_HOME_ERR:     *value = (uint16_t)steer.homeError; break;
    case REG_STEER_DONE:         *value = (uint16_t)(Modbus_GetStatus() >> 7); break;

    case REG_GLOBAL_CMD:         *value = 0u; break;
    case REG_CMD_RESULT:         *value = cmdResult; break;
    case REG_DEV_ID_CFG:         *value = configStore.deviceId; break;
    default:
      return 1u;
  }
  return 0u;
}

/** @brief 执行车轮预载命令 */
static void Modbus_ApplyWheelCommand(void)
{
  int32_t speedCounts;
  int32_t speedAbs;
  int32_t limitAbs;

  if (pendingWheelMode == MODBUS_NO_COMMAND)
  {
    return;
  }

  switch (pendingWheelMode)
  {
    case 0u:
      WheelSpeed_Stop();
      cmdResult = RESULT_OK;
      break;

    case 1u:
      speedAbs = (pendingWheelSpeed >= 0) ? pendingWheelSpeed : -pendingWheelSpeed;
      limitAbs = (int32_t)wheelSpeed.maxSpeedMmS;
      if (speedAbs > limitAbs)
      {
        speedAbs = limitAbs;
      }
      speedCounts = (int32_t)(((int64_t)speedAbs * (int64_t)WHEEL_COUNTS_PER_REV) /
                              (int64_t)WHEEL_CIRCUMFERENCE_MM);
      if (pendingWheelSpeed < 0)
      {
        speedCounts = -speedCounts;
      }
      WheelSpeed_SetTarget(speedCounts);
      cmdResult = RESULT_OK;
      break;

    case 2u:
      if (pendingWheelPosSpeed == 0u)
      {
        speedAbs = (pendingWheelSpeed >= 0) ? pendingWheelSpeed : -pendingWheelSpeed;
        pendingWheelPosSpeed = (uint16_t)speedAbs;
      }
      WheelSpeed_SetPositionCommand(pendingWheelDist, pendingWheelPosSpeed);
      cmdResult = RESULT_OK;
      break;

    default:
      cmdResult = RESULT_INVALID_MODE;
      break;
  }
}

/** @brief 执行转向预载命令 */
static void Modbus_ApplySteerCommand(void)
{
  if (pendingSteerMode == MODBUS_NO_COMMAND)
  {
    return;
  }
  if (steer.homeState != STEER_HOME_DONE)
  {
    cmdResult = RESULT_NOT_HOMED;
    return;
  }

  switch (pendingSteerMode)
  {
    case 0u:
      Steer_Stop();
      cmdResult = RESULT_OK;
      break;
    case 1u:
      Steer_SetAngle((int32_t)pendingSteerAngle);
      cmdResult = RESULT_OK;
      break;
    case 2u:
      Steer_RotateByAngle((int32_t)pendingSteerAngle);
      cmdResult = RESULT_OK;
      break;
    default:
      cmdResult = RESULT_INVALID_MODE;
      break;
  }
}

/** @brief 执行全局命令 */
static void Modbus_ExecuteGlobalCommand(uint16_t command)
{
  HAL_StatusTypeDef saveResult;

  switch (command)
  {
    case 1u:
      Modbus_ApplyWheelCommand();
      Modbus_ApplySteerCommand();
      break;
    case 2u:
      WheelSpeed_Stop();
      Steer_Stop();
      cmdResult = RESULT_OK;
      break;
    case 3u:
      Steer_StartHoming();
      cmdResult = RESULT_OK;
      break;
    case 4u:
      faultCode = 0u;
      steer.homeError = STEER_HOME_ERR_NONE;
      cmdResult = RESULT_OK;
      break;
    case 5u:
      saveResult = ConfigStore_Save(configStore.deviceId,
                                    wheelSpeed.maxSpeedMmS,
                                    wheelSpeed.stopBandMm);
      if (saveResult == HAL_OK)
      {
        deviceId = configStore.deviceId;
        cmdResult = RESULT_OK;
      }
      else
      {
        cmdResult = RESULT_SAVE_FAIL;
      }
      break;
    case 6u:
      WheelSpeed_ClearPosition();
      cmdResult = RESULT_OK;
      break;
    default:
      cmdResult = RESULT_PARAM_ERROR;
      break;
  }
}

/** @brief 写单个保持寄存器 */
static uint8_t Modbus_WriteRegister(uint16_t addr, uint16_t value)
{
  switch (addr)
  {
    case REG_WHEEL_MAX_SPEED:
      if ((value == 0u) || (value > 20000u)) return 1u;
      wheelSpeed.maxSpeedMmS = value;
      configStore.maxSpeedMmS = value;
      return 0u;
    case REG_WHEEL_STOP_BAND:
      if ((value == 0u) || (value > 10000u)) return 1u;
      wheelSpeed.stopBandMm = value;
      configStore.stopBandMm = value;
      return 0u;
    case REG_STEER_STOP_BAND:
      if ((value == 0u) || (value > 90u)) return 1u;
      steerStopBandDeg = value;
      return 0u;

    case REG_WHEEL_MODE:
      if (value > 2u) return 1u;
      pendingWheelMode = value;
      return 0u;
    case REG_WHEEL_SPEED_SET:
      pendingWheelSpeed = (int16_t)value;
      return 0u;
    case REG_WHEEL_DIST_HI:
      pendingWheelDist = (int32_t)((((uint32_t)value) << 16) |
                                   ((uint32_t)pendingWheelDist & 0x0000FFFFu));
      return 0u;
    case REG_WHEEL_DIST_LO:
      pendingWheelDist = (int32_t)(((uint32_t)pendingWheelDist & 0xFFFF0000u) |
                                   ((uint32_t)value));
      return 0u;
    case REG_WHEEL_POS_SPEED:
      if (value > 20000u) return 1u;
      pendingWheelPosSpeed = value;
      return 0u;
    case REG_WHEEL_TRIG:
      if (value == 1u) Modbus_ApplyWheelCommand();
      return 0u;
    case REG_WHEEL_DECAY_MODE:
      if (value > 1u) return 1u;
      WheelSpeed_SetDecayMode((value == 1u) ? MOTOR_DECAY_SLOW
                                            : MOTOR_DECAY_FAST);
      return 0u;

    case REG_STEER_MODE:
      if (value > 2u) return 1u;
      pendingSteerMode = value;
      return 0u;
    case REG_STEER_ANGLE_SET:
      pendingSteerAngle = (int16_t)value;
      return 0u;
    case REG_STEER_TRIG:
      if (value == 1u) Modbus_ApplySteerCommand();
      return 0u;
    case REG_STEER_DECAY_MODE:
      if (value > 1u) return 1u;
      Steer_SetDecayMode((value == 1u) ? MOTOR_DECAY_SLOW
                                       : MOTOR_DECAY_FAST);
      return 0u;

    case REG_GLOBAL_CMD:
      Modbus_ExecuteGlobalCommand(value);
      return 0u;
    case REG_DEV_ID_CFG:
      if ((value < 1u) || (value > 247u)) return 1u;
      configStore.deviceId = value;
      return 0u;
    default:
      return 1u;
  }
}

/** @brief 处理 0x03 读寄存器 */
static void Modbus_HandleReadHolding(void)
{
  uint16_t start;
  uint16_t quantity;
  uint16_t i;
  uint16_t value;
  uint8_t buf[64];
  uint8_t index;

  start = (uint16_t)(((uint16_t)rxBuf[2] << 8) | rxBuf[3]);
  quantity = (uint16_t)(((uint16_t)rxBuf[4] << 8) | rxBuf[5]);
  if ((quantity == 0u) || (quantity > 20u))
  {
    Modbus_SendException(MODBUS_FC_READ_HOLDING, RESULT_PARAM_ERROR);
    return;
  }

  index = 0u;
  buf[index++] = deviceId;
  buf[index++] = MODBUS_FC_READ_HOLDING;
  buf[index++] = (uint8_t)(quantity * 2u);
  for (i = 0u; i < quantity; i++)
  {
    if (Modbus_ReadRegister((uint16_t)(start + i), &value) != 0u)
    {
      Modbus_SendException(MODBUS_FC_READ_HOLDING, RESULT_PARAM_ERROR);
      return;
    }
    buf[index++] = (uint8_t)(value >> 8);
    buf[index++] = (uint8_t)value;
  }
  Modbus_Send(buf, index);
}

/** @brief 处理 0x06 写单寄存器 */
static void Modbus_HandleWriteSingle(void)
{
  uint16_t addr;
  uint16_t value;
  uint8_t buf[8];

  addr = (uint16_t)(((uint16_t)rxBuf[2] << 8) | rxBuf[3]);
  value = (uint16_t)(((uint16_t)rxBuf[4] << 8) | rxBuf[5]);
  if (Modbus_WriteRegister(addr, value) != 0u)
  {
    Modbus_SendException(MODBUS_FC_WRITE_SINGLE, RESULT_PARAM_ERROR);
    return;
  }

  buf[0] = deviceId;
  buf[1] = MODBUS_FC_WRITE_SINGLE;
  buf[2] = rxBuf[2];
  buf[3] = rxBuf[3];
  buf[4] = rxBuf[4];
  buf[5] = rxBuf[5];
  if (currentFrameIsBroadcast == 0u)
  {
    Modbus_Send(buf, 6u);
  }
}

/** @brief 处理 0x10 写多寄存器 */
static void Modbus_HandleWriteMultiple(void)
{
  uint16_t start;
  uint16_t quantity;
  uint16_t byteCount;
  uint16_t i;
  uint16_t value;
  uint8_t buf[8];

  start = (uint16_t)(((uint16_t)rxBuf[2] << 8) | rxBuf[3]);
  quantity = (uint16_t)(((uint16_t)rxBuf[4] << 8) | rxBuf[5]);
  byteCount = rxBuf[6];
  if ((quantity == 0u) || (quantity > 20u) ||
      (byteCount != (quantity * 2u)))
  {
    Modbus_SendException(MODBUS_FC_WRITE_MULTI, RESULT_PARAM_ERROR);
    return;
  }

  for (i = 0u; i < quantity; i++)
  {
    value = (uint16_t)(((uint16_t)rxBuf[7 + (i * 2u)] << 8) |
                        rxBuf[8 + (i * 2u)]);
    if (Modbus_WriteRegister((uint16_t)(start + i), value) != 0u)
    {
      Modbus_SendException(MODBUS_FC_WRITE_MULTI, RESULT_PARAM_ERROR);
      return;
    }
  }

  buf[0] = deviceId;
  buf[1] = MODBUS_FC_WRITE_MULTI;
  buf[2] = rxBuf[2];
  buf[3] = rxBuf[3];
  buf[4] = rxBuf[4];
  buf[5] = rxBuf[5];
  if (currentFrameIsBroadcast == 0u)
  {
    Modbus_Send(buf, 6u);
  }
}

/** @brief 处理一帧完整请求 */
static void Modbus_ProcessFrame(void)
{
  uint16_t crc;
  uint8_t address;
  uint8_t function;
  uint8_t isBroadcast;

  address = rxBuf[0];
  function = rxBuf[1];
  isBroadcast = (address == 0u) ? 1u : 0u;
  currentFrameIsBroadcast = isBroadcast;

  modbusDebug.lastFunc = function;

  if ((address != deviceId) && (isBroadcast == 0u))
  {
    MODBUS_DEBUG_MARK('M');
    return;
  }

  modbusDebug.rxLen = rxLen;
  modbusDebug.lastException = 0u;

  crc = Modbus_Crc16(rxBuf, (uint16_t)(rxLen - 2u));
  if (crc != (uint16_t)(((uint16_t)rxBuf[rxLen - 1u] << 8) |
                         rxBuf[rxLen - 2u]))
  {
    modbusDebug.crcFail++;
    MODBUS_DEBUG_MARK('C');
    return;
  }

  MODBUS_DEBUG_MARK('P');
  switch (function)
  {
    case MODBUS_FC_READ_HOLDING:
      if (isBroadcast == 0u)
      {
        Modbus_HandleReadHolding();
      }
      break;
    case MODBUS_FC_WRITE_SINGLE:
      Modbus_HandleWriteSingle();
      if (isBroadcast != 0u)
      {
        /* 广播不应答：上面函数已发响应，这里不处理。实际项目可拆出无应答版本。 */
      }
      break;
    case MODBUS_FC_WRITE_MULTI:
      Modbus_HandleWriteMultiple();
      break;
    default:
      if (isBroadcast == 0u)
      {
        Modbus_SendException(function, RESULT_INVALID_MODE);
      }
      break;
  }
}

void Modbus_Init(void)
{
  GPIO_InitTypeDef gpio;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin = RS485_DE_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_HIGH;
  HAL_GPIO_Init(RS485_DE_GPIO_PORT, &gpio);
  HAL_GPIO_WritePin(RS485_DE_GPIO_PORT, RS485_DE_PIN, GPIO_PIN_RESET);

  deviceId = configStore.deviceId;
  faultCode = 0u;
  cmdResult = RESULT_OK;
  modbusDebug.bytes = 0u;
  modbusDebug.frames = 0u;
  modbusDebug.crcFail = 0u;
  modbusDebug.lastFunc = 0u;
  modbusDebug.lastException = 0u;
  modbusDebug.rawAddr = 0u;
  modbusDebug.rawFunc = 0u;
  modbusDebug.rxLen = 0u;
  rxHead = 0u;
  rxTail = 0u;
  rxLen = 0u;
  expectedLen = 0u;
  rxTick = HAL_GetTick();
  frameReady = 0u;
  frameIgnored = 0u;

  pendingWheelMode = MODBUS_NO_COMMAND;
  pendingWheelSpeed = 0;
  pendingWheelDist = 0;
  pendingWheelPosSpeed = 0u;
  pendingSteerMode = MODBUS_NO_COMMAND;
  pendingSteerAngle = 0;

  (void)HAL_UART_Receive_IT(&huart2, &modbusRxByte, 1u);
}

static void Modbus_ParseByte(uint8_t byte)
{
  rxTick = HAL_GetTick();

  if (rxLen == 0u)
  {
    rxBuf[0] = byte;
    rxLen = 1u;
    modbusDebug.rawAddr = byte;
    frameIgnored = (byte != deviceId && byte != 0u) ? 1u : 0u;
    return;
  }

  rxBuf[rxLen++] = byte;

  if (rxLen == 2u)
  {
    modbusDebug.rawFunc = byte;
    switch (rxBuf[1])
    {
      case MODBUS_FC_READ_HOLDING:
      case MODBUS_FC_WRITE_SINGLE:
        expectedLen = 8u;
        break;
      case MODBUS_FC_WRITE_MULTI:
        expectedLen = 0u;
        break;
      default:
        expectedLen = 0u;
        frameIgnored = 1u;
        break;
    }
  }

  if ((rxBuf[1] == MODBUS_FC_WRITE_MULTI) && (rxLen == 7u))
  {
    expectedLen = (uint16_t)(9u + rxBuf[6]);
  }

  if ((expectedLen != 0u) && (rxLen >= expectedLen))
  {
    rxLen = expectedLen;
    frameReady = 1u;
  }

  if (rxLen >= MODBUS_RX_MAX)
  {
    rxLen = 0u;
    expectedLen = 0u;
    frameReady = 0u;
  }
}

void Modbus_OnRxByte(uint8_t byte)
{
  uint16_t next = (uint16_t)((rxHead + 1u) % MODBUS_RX_RING_SIZE);

  modbusDebug.bytes++;
  if (next == rxTail)
  {
    return;   /* 环形缓冲区满，丢弃最新字节 */
  }
  rxRing[rxHead] = byte;
  rxHead = next;
}

void Modbus_Task(void)
{
  uint8_t byte;

  /* 从环形缓冲区取出所有已到字节，再在主循环里解析，ISR 不再做协议解析。 */
  while (rxTail != rxHead)
  {
    byte = rxRing[rxTail];
    rxTail = (uint16_t)((rxTail + 1u) % MODBUS_RX_RING_SIZE);
    Modbus_ParseByte(byte);

    if (frameReady != 0u)
    {
      frameReady = 0u;
      modbusDebug.frames++;
      MODBUS_DEBUG_DUMP(rxBuf, rxLen);

      if (frameIgnored == 0u)
      {
        Modbus_ProcessFrame();
      }
      else
      {
        MODBUS_DEBUG_MARK('G');
      }

      rxLen = 0u;
      expectedLen = 0u;
      frameIgnored = 0u;
    }
  }

  /* 半帧超时：例如线路干扰或帧被截断 */
  if ((rxLen != 0u) && ((HAL_GetTick() - rxTick) > MODBUS_RX_TIMEOUT_MS))
  {
    MODBUS_DEBUG_DUMP(rxBuf, rxLen);
    rxLen = 0u;
    expectedLen = 0u;
    frameIgnored = 0u;
  }
}

uint8_t Modbus_GetDeviceId(void)
{
  return deviceId;
}

void Modbus_GetDebug(ModbusDebug *debug)
{
  if (debug != 0)
  {
    *debug = modbusDebug;
  }
}
