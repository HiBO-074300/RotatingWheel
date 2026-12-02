/**
  ******************************************************************************
  * @file    control.c
  * @brief   车轮速度闭环：USART1 收指令 -> PI -> TIM1 PWM
  ******************************************************************************
  */

#include "control.h"
#include "usart.h"
#include "modbus_slave.h"

/* 全局速度环对象 + USART1 中断单字节缓冲。 */
WheelSpeed_Handle wheelSpeed;
uint8_t wheelSpeedRxByte;

/* 全局转向位置环对象 */
Steer_Handle steer;
int8_t steerCountSign = STEER_COUNT_SIGN_DEFAULT;  /* 编码器方向，上电自动检测 */
uint16_t steerStopBandDeg = STEER_POS_STOP_BAND_DEG;
static int32_t dirDetectStartPos;
static uint32_t dirDetectTick;
static uint8_t dirDetectDone;
static uint8_t steerPosSettleActive;   /* 到位后停机确认中 */
static uint32_t steerPosSettleTick;
static uint8_t steerPosHold;           /* 到位保持，超过迟滞才重新动作 */
static uint32_t steerPosMoveTick;      /* 本次动作起始时刻，用于起步增力 */
static uint8_t steerTargetChanged;     /* 新目标到达，解除保持 */

/* ---- 初始化：绑定电机与编码器，清零全部状态 ---- */
void WheelSpeed_Init(Motor_Handle *motor, AS5600_Handle *encoder)
{
  uint32_t now = HAL_GetTick();

  wheelSpeed.motor = motor;
  wheelSpeed.encoder = encoder;
  wheelSpeed.target = 0;
  wheelSpeed.targetCmd = 0;
  wheelSpeed.samplePos = (encoder != 0) ? AS5600_GetPosition(encoder) : 0;
  wheelSpeed.sampleTick = now;
  wheelSpeed.historyIndex = 0u;
  wheelSpeed.historyCount = 0u;
  wheelSpeed.measured = 0.0f;
  wheelSpeed.integral = 0.0f;
  wheelSpeed.duty = 0;
  wheelSpeed.dutyTarget = 0;
  wheelSpeed.lastByteTick = now;
  wheelSpeed.cmdIndex = 0u;
  wheelSpeed.mode = 0u;
  wheelSpeed.positionZero = wheelSpeed.samplePos;
  wheelSpeed.posStart = wheelSpeed.samplePos;
  wheelSpeed.posTarget = wheelSpeed.samplePos;
  wheelSpeed.posSpeedCounts = 0;
  wheelSpeed.posDone = 1u;
  wheelSpeed.maxSpeedMmS = WHEEL_MAX_SPEED_DEFAULT;
  wheelSpeed.stopBandMm = WHEEL_STOP_BAND_DEFAULT;
}

/* ---- mm <-> counts 换算：4096 counts = 383 mm ---- */
static int32_t Wheel_MmToCounts(int32_t mm)
{
  return (int32_t)(((int64_t)mm * (int64_t)WHEEL_COUNTS_PER_REV) /
                   (int64_t)WHEEL_CIRCUMFERENCE_MM);
}

static int32_t Wheel_MmSToCounts(int32_t mmPerSec)
{
  return (int32_t)(((int64_t)mmPerSec * (int64_t)WHEEL_COUNTS_PER_REV) /
                   (int64_t)WHEEL_CIRCUMFERENCE_MM);
}

static int16_t Wheel_CountsToMmS(int32_t countsPerSec)
{
  return (int16_t)(((int64_t)countsPerSec * (int64_t)WHEEL_CIRCUMFERENCE_MM) /
                   (int64_t)WHEEL_COUNTS_PER_REV);
}

/** @brief 32 位整数平方根，避免位置模式每周期调用 sqrtf */
static uint32_t Wheel_ISqrt(uint32_t value)
{
  uint32_t result = 0u;
  uint32_t bit = 1u << 30;

  while (bit > value)
  {
    bit >>= 2;
  }
  while (bit != 0u)
  {
    if (value >= (result + bit))
    {
      value -= (result + bit);
      result = (result >> 1) + bit;
    }
    else
    {
      result >>= 1;
    }
    bit >>= 2;
  }
  return result;
}

/* ---- 设置目标速度；换目标时清积分，避免超调 ---- */
void WheelSpeed_SetTarget(int32_t countsPerSec)
{
  if (((wheelSpeed.targetCmd > 0) && (countsPerSec < 0)) ||
      ((wheelSpeed.targetCmd < 0) && (countsPerSec > 0)))
  {
    wheelSpeed.historyCount = 0u;   /* 换向时清掉旧方向的速度历史 */
  }
  wheelSpeed.mode = 1u;
  wheelSpeed.targetCmd = countsPerSec;
  wheelSpeed.integral = 0.0f;
  wheelSpeed.posDone = 0u;
}

void WheelSpeed_Stop(void)
{
  wheelSpeed.mode = 0u;
  wheelSpeed.target = 0;
  wheelSpeed.targetCmd = 0;
  wheelSpeed.historyCount = 0u;
  wheelSpeed.integral = 0.0f;
  wheelSpeed.duty = 0;
  wheelSpeed.dutyTarget = 0;
  wheelSpeed.posDone = 1u;
  if (wheelSpeed.motor != 0)
  {
    Motor_SetDuty(wheelSpeed.motor, 0);
  }
}

void WheelSpeed_SetDecayMode(Motor_DecayMode mode)
{
  if (wheelSpeed.motor != 0)
  {
    Motor_SetDecayMode(wheelSpeed.motor, mode);
  }
}

Motor_DecayMode WheelSpeed_GetDecayMode(void)
{
  return Motor_GetDecayMode(wheelSpeed.motor);
}

void WheelSpeed_SetPositionCommand(int32_t distanceMm, uint16_t speedMmS)
{
  int32_t currentPos;
  int32_t speedLimit;

  if (wheelSpeed.encoder == 0)
  {
    return;
  }

  speedLimit = Wheel_MmSToCounts((int32_t)wheelSpeed.maxSpeedMmS);
  wheelSpeed.posSpeedCounts = Wheel_MmSToCounts((int32_t)speedMmS);
  if ((wheelSpeed.posSpeedCounts > speedLimit) || (speedLimit <= 0))
  {
    wheelSpeed.posSpeedCounts = speedLimit;
  }
  if (wheelSpeed.posSpeedCounts < 0)
  {
    wheelSpeed.posSpeedCounts = 0;
  }

  currentPos = AS5600_GetPosition(wheelSpeed.encoder) - wheelSpeed.positionZero;
  wheelSpeed.posStart = currentPos;
  wheelSpeed.posTarget = currentPos + Wheel_MmToCounts(distanceMm);
  wheelSpeed.target = 0;
  wheelSpeed.targetCmd = 0;
  wheelSpeed.historyCount = 0u;
  wheelSpeed.integral = 0.0f;
  wheelSpeed.posDone = 0u;
  wheelSpeed.mode = 2u;
}

void WheelSpeed_ClearPosition(void)
{
  if (wheelSpeed.encoder != 0)
  {
    wheelSpeed.positionZero = AS5600_GetPosition(wheelSpeed.encoder);
  }
  wheelSpeed.posStart = 0;
  wheelSpeed.posTarget = 0;
  wheelSpeed.posDone = 1u;
}

int32_t WheelSpeed_GetPositionMm(void)
{
  int32_t counts;

  if (wheelSpeed.encoder == 0)
  {
    return 0;
  }
  counts = AS5600_GetPosition(wheelSpeed.encoder) - wheelSpeed.positionZero;
  return (int32_t)(((int64_t)counts * (int64_t)WHEEL_CIRCUMFERENCE_MM) /
                   (int64_t)WHEEL_COUNTS_PER_REV);
}

int16_t WheelSpeed_GetSpeedMmS(void)
{
  return Wheel_CountsToMmS((int32_t)wheelSpeed.measured);
}

uint8_t WheelSpeed_IsPositionDone(void)
{
  return wheelSpeed.posDone;
}

/** @brief PWM 分段逼近：每 1ms 按差值大小自适应向目标靠近 */
static void WheelSpeed_ApplyDuty(void)
{
  int16_t diff = (int16_t)(wheelSpeed.dutyTarget - wheelSpeed.duty);
  int16_t absDiff = (diff >= 0) ? diff : (int16_t)(-diff);
  int16_t step;
  int16_t next;

  if (absDiff == 0)
  {
    return;
  }

  step = (int16_t)(absDiff / WHEEL_DUTY_STEP_DIV);
  if (step < WHEEL_DUTY_STEP_MIN)
  {
    step = WHEEL_DUTY_STEP_MIN;
  }
  else if (step > WHEEL_DUTY_STEP_MAX)
  {
    step = WHEEL_DUTY_STEP_MAX;
  }
  if (step > absDiff)
  {
    step = absDiff;
  }

  next = (int16_t)((diff > 0) ? (wheelSpeed.duty + step)
                              : (wheelSpeed.duty - step));
  wheelSpeed.duty = next;
  Motor_SetDuty(wheelSpeed.motor, next);
}

/* ---- 解析 ASCII 指令：
       S<速度>  车轮速度环，如 S200 / S -400 / s 100
       A<角度>  转向位置环，如 A90 / A -45（单位：度）
       ±号可选，CR/LF 可有可无 ---- */
static void Command_Parse(const uint8_t *buffer, uint8_t length)
{
  uint8_t i;
  uint8_t sign;
  uint8_t digitCount;
  uint8_t cmd;
  uint32_t magnitude;
  int32_t value;

  i = 0u;
  while ((i < length) && (buffer[i] == (uint8_t)' ')) i++;
  if (i >= length)
  {
    return;
  }

  cmd = buffer[i];
  if ((cmd != (uint8_t)'S') && (cmd != (uint8_t)'s') &&
      (cmd != (uint8_t)'A') && (cmd != (uint8_t)'a') &&
      (cmd != (uint8_t)'R') && (cmd != (uint8_t)'r'))
  {
    return;
  }
  i++;
  while ((i < length) && (buffer[i] == (uint8_t)' ')) i++;

  sign = 0u;
  if ((i < length) && (buffer[i] == (uint8_t)'-'))
  {
    sign = 1u;
    i++;
  }
  else if ((i < length) && (buffer[i] == (uint8_t)'+'))
  {
    i++;
  }

  magnitude = 0u;
  digitCount = 0u;
  while ((i < length) && (buffer[i] >= (uint8_t)'0') && (buffer[i] <= (uint8_t)'9'))
  {
    magnitude = (magnitude * 10u) + (uint32_t)(buffer[i] - (uint8_t)'0');
    i++;
    digitCount++;
  }
  if (digitCount == 0u)
  {
    return;
  }
  if (magnitude > 2000000u)
  {
    magnitude = 2000000u;
  }

  value = (int32_t)magnitude;
  if (sign != 0u)
  {
    value = -value;
  }

  if ((cmd == (uint8_t)'S') || (cmd == (uint8_t)'s'))
  {
    WheelSpeed_SetTarget(value);
  }
  else if ((cmd == (uint8_t)'A') || (cmd == (uint8_t)'a'))
  {
    Steer_SetAngle(value);
  }
  else
  {
    Steer_RotateByAngle(value);
  }
}

/* ---- 接收单字节：遇 CR/LF 立即解析；无换行时由 WheelSpeed_Task 超时兜底解析 ---- */
void WheelSpeed_OnByte(uint8_t byte)
{
  wheelSpeed.lastByteTick = HAL_GetTick();

  if ((byte == (uint8_t)'\r') || (byte == (uint8_t)'\n'))
  {
    if (wheelSpeed.cmdIndex != 0u)
    {
      Command_Parse(wheelSpeed.cmdBuffer, wheelSpeed.cmdIndex);
      wheelSpeed.cmdIndex = 0u;
    }
    return;
  }

  if (wheelSpeed.cmdIndex < (uint8_t)(sizeof(wheelSpeed.cmdBuffer) - 1u))
  {
    wheelSpeed.cmdBuffer[wheelSpeed.cmdIndex++] = byte;
  }
  else
  {
    wheelSpeed.cmdIndex = 0u;
  }
}

/* ---- 速度环主任务：主循环每 1ms 调一次，真正的 PI 每 10ms 执行一次 ---- */
void WheelSpeed_Task(void)
{
  uint32_t now;
  uint32_t dt;
  uint32_t windowDt;
  int32_t position;
  int32_t delta;
  float measuredNow;
  float error;
  float duty;
  float feedForward;
  float integralNext;
  float speedLimit;

  if ((wheelSpeed.motor == 0) || (wheelSpeed.encoder == 0))
  {
    return;
  }

  now = HAL_GetTick();

  /* 串口助手没勾"发送新行"时，50ms 无新字节就强制解析一次（与速度环无关，每 1ms 查）。 */
  if ((wheelSpeed.cmdIndex != 0u) && ((now - wheelSpeed.lastByteTick) > 50u))
  {
    Command_Parse(wheelSpeed.cmdBuffer, wheelSpeed.cmdIndex);
    wheelSpeed.cmdIndex = 0u;
  }

  if (wheelSpeed.mode == 0u)
  {
    wheelSpeed.sampleTick = now;
    wheelSpeed.samplePos = AS5600_GetPosition(wheelSpeed.encoder);
    wheelSpeed.historyCount = 0u;
    wheelSpeed.measured = 0.0f;
    wheelSpeed.duty = 0;
    wheelSpeed.dutyTarget = 0;
    Motor_SetDuty(wheelSpeed.motor, 0);
    return;
  }

  /* 每 1ms 都让 PWM 向 PI 目标靠近一小步；PI 本身仍每 10ms 算一次。 */
  WheelSpeed_ApplyDuty();

  /* 【关键】测速与控制严格同节拍：只有攒够一个 WHEEL_SPEED_SAMPLE_MS 窗口
     才算一次速度、算一次 PI、写一次 PWM。旧代码每 1ms 用同一份 20ms 前的
     旧 measured 反复调占空比，积分在这 20ms 里一直累加，导致占空比来回过冲
     ——这就是"快一下慢一下"的根因。 */
  dt = now - wheelSpeed.sampleTick;
  if (dt < WHEEL_SPEED_SAMPLE_MS)
  {
    return;
  }
  wheelSpeed.sampleTick = now;

  /* 速度模式：目标值按斜坡接近 targetCmd，加减速分别限速。 */
  if (wheelSpeed.mode == 1u)
  {
    int32_t absTarget = (wheelSpeed.target >= 0) ? wheelSpeed.target
                                                 : -wheelSpeed.target;
    int32_t absCmd = (wheelSpeed.targetCmd >= 0) ? wheelSpeed.targetCmd
                                                 : -wheelSpeed.targetCmd;
    int32_t rampRate = (absTarget < absCmd) ? WHEEL_SPEED_RAMP_ACCEL
                                            : WHEEL_SPEED_RAMP_DECEL;
    int32_t rampStep = (int32_t)((rampRate * (int32_t)dt) / 1000);

    if (rampStep < 1)
    {
      rampStep = 1;
    }
    if (wheelSpeed.target < wheelSpeed.targetCmd)
    {
      wheelSpeed.target += rampStep;
      if (wheelSpeed.target > wheelSpeed.targetCmd)
      {
        wheelSpeed.target = wheelSpeed.targetCmd;
      }
    }
    else if (wheelSpeed.target > wheelSpeed.targetCmd)
    {
      wheelSpeed.target -= rampStep;
      if (wheelSpeed.target < wheelSpeed.targetCmd)
      {
        wheelSpeed.target = wheelSpeed.targetCmd;
      }
    }
  }

  /* 1) 测速：控制节拍仍为 10ms；低速自动改用 40ms 滑动窗口，提高分辨率。 */
  position = AS5600_GetPosition(wheelSpeed.encoder);
  wheelSpeed.samplePos = position;
  wheelSpeed.posHistory[wheelSpeed.historyIndex] = position;
  wheelSpeed.tickHistory[wheelSpeed.historyIndex] = now;
  wheelSpeed.historyIndex++;
  if (wheelSpeed.historyIndex >= WHEEL_SPEED_HISTORY_SIZE)
  {
    wheelSpeed.historyIndex = 0u;
  }
  if (wheelSpeed.historyCount < WHEEL_SPEED_HISTORY_SIZE)
  {
    wheelSpeed.historyCount++;
  }

  {
    int32_t speedRef = (wheelSpeed.mode == 2u) ? wheelSpeed.target
                                                : wheelSpeed.targetCmd;
    int32_t absRef = (speedRef >= 0) ? speedRef : -speedRef;
    uint8_t intervals = 1u;
    uint8_t oldest;

    if (absRef < WHEEL_SPEED_LOW_WINDOW_THRESHOLD)
    {
      intervals = WHEEL_SPEED_LOW_WINDOW_INTERVALS;
    }
    if (wheelSpeed.historyCount < (uint16_t)(intervals + 1u))
    {
      intervals = (wheelSpeed.historyCount > 1u)
                      ? (uint8_t)(wheelSpeed.historyCount - 1u)
                      : 0u;
    }

    if (intervals == 0u)
    {
      measuredNow = 0.0f;
    }
    else
    {
      oldest = (uint8_t)((wheelSpeed.historyIndex + WHEEL_SPEED_HISTORY_SIZE -
                          (intervals + 1u)) % WHEEL_SPEED_HISTORY_SIZE);
      delta = position - wheelSpeed.posHistory[oldest];
      windowDt = now - wheelSpeed.tickHistory[oldest];
      measuredNow = (windowDt != 0u)
                        ? ((float)delta * 1000.0f) / (float)windowDt
                        : 0.0f;
    }
  }

  /* 位置模式：按剩余距离计算允许速度，提前减速；到位后锁定，不再自动反向修正。 */
  if (wheelSpeed.mode == 2u)
  {
    int32_t currentPos;
    int32_t errorCounts;
    int32_t absError;
    int32_t stopBandCounts;
    int32_t remaining;
    int32_t profileSpeed;
    int32_t maxStep;
    int32_t desired;
    int32_t absDesired;
    int32_t absTarget;
    int32_t rampRate;
    uint32_t vLimit;
    uint32_t vInput;

    if (wheelSpeed.posDone != 0u)
    {
      wheelSpeed.target = 0;
      wheelSpeed.measured = 0.0f;
      wheelSpeed.duty = 0;
      wheelSpeed.dutyTarget = 0;
      Motor_SetDuty(wheelSpeed.motor, 0);
      return;
    }

    currentPos = position - wheelSpeed.positionZero;
    errorCounts = wheelSpeed.posTarget - currentPos;
    absError = (errorCounts >= 0) ? errorCounts : -errorCounts;
    stopBandCounts = Wheel_MmToCounts((int32_t)wheelSpeed.stopBandMm);

    if (absError <= stopBandCounts)
    {
      wheelSpeed.target = 0;
      wheelSpeed.integral = 0.0f;
      wheelSpeed.measured = 0.0f;
      wheelSpeed.duty = 0;
      wheelSpeed.dutyTarget = 0;
      Motor_SetDuty(wheelSpeed.motor, 0);
      wheelSpeed.posDone = 1u;
      return;
    }

    /* 减速距离：v_allow = sqrt(2 * a * 剩余距离)，使用整数开方。 */
    remaining = absError - stopBandCounts;
    if ((uint32_t)remaining >
        (0xFFFFFFFFu / (2u * WHEEL_POS_DECEL_COUNTS)))
    {
      vLimit = (uint32_t)wheelSpeed.posSpeedCounts;
    }
    else
    {
      vInput = (2u * WHEEL_POS_DECEL_COUNTS) * (uint32_t)remaining;
      vLimit = Wheel_ISqrt(vInput);
      if (vLimit > (uint32_t)wheelSpeed.posSpeedCounts)
      {
        vLimit = (uint32_t)wheelSpeed.posSpeedCounts;
      }
    }
    profileSpeed = (int32_t)vLimit;
    if (profileSpeed < 1)
    {
      profileSpeed = 1;
    }

    desired = (errorCounts > 0) ? profileSpeed : -profileSpeed;
    absDesired = (desired >= 0) ? desired : -desired;
    absTarget = (wheelSpeed.target >= 0) ? wheelSpeed.target : -wheelSpeed.target;
    rampRate = (absTarget < absDesired) ? WHEEL_SPEED_RAMP_ACCEL
                                        : WHEEL_SPEED_RAMP_DECEL;
    maxStep = (int32_t)((rampRate * (int32_t)dt) / 1000);
    if (maxStep < 1)
    {
      maxStep = 1;
    }
    if (wheelSpeed.target < desired)
    {
      wheelSpeed.target += maxStep;
      if (wheelSpeed.target > desired)
      {
        wheelSpeed.target = desired;
      }
    }
    else if (wheelSpeed.target > desired)
    {
      wheelSpeed.target -= maxStep;
      if (wheelSpeed.target < desired)
      {
        wheelSpeed.target = desired;
      }
    }
    wheelSpeed.posDone = 0u;
  }

  /* 【归零点抽搐防护】编码器在 0/4095 边界抖动、或磁场过强(MH=1)时，
     会读到假位置跳变，算出离谱的速度尖峰。超过 |目标|×2 且超过下限的
     一律当野值丢弃：位置基准照常推进，但不用它更新 measured、不动 PI，
     占空比维持不变，电机就不会被尖峰"踢"一下。 */
  speedLimit = (float)wheelSpeed.target * WHEEL_SPEED_GLITCH_FACTOR;
  if (speedLimit < WHEEL_SPEED_GLITCH_MIN)
  {
    speedLimit = WHEEL_SPEED_GLITCH_MIN;
  }
  if ((measuredNow > speedLimit) || (measuredNow < -speedLimit))
  {
    return;
  }

  /* 2) 速度低通滤波，抹掉编码器台阶噪声 */
  wheelSpeed.measured += WHEEL_SPEED_FILTER * (measuredNow - wheelSpeed.measured);

  /* 3) 误差死区 + 摩擦前馈 + PI */
  error = (float)wheelSpeed.target - wheelSpeed.measured;
  if ((error < WHEEL_SPEED_ERROR_DEADBAND) &&
      (error > -WHEEL_SPEED_ERROR_DEADBAND))
  {
    error = 0.0f;
  }

  feedForward = 0.0f;
  if ((wheelSpeed.mode == 2u) && (wheelSpeed.posSpeedCounts > 0))
  {
    /* 位置模式：前馈随目标速度成比例减小，接近终点时不会继续猛推。 */
    feedForward = ((float)WHEEL_SPEED_FF_DUTY * (float)wheelSpeed.target) /
                  (float)wheelSpeed.posSpeedCounts;
    if (feedForward > (float)WHEEL_SPEED_FF_DUTY)
    {
      feedForward = (float)WHEEL_SPEED_FF_DUTY;
    }
    else if (feedForward < -(float)WHEEL_SPEED_FF_DUTY)
    {
      feedForward = -(float)WHEEL_SPEED_FF_DUTY;
    }
  }
  else if (wheelSpeed.target > 0)
  {
    feedForward = (float)WHEEL_SPEED_FF_DUTY;
  }
  else if (wheelSpeed.target < 0)
  {
    feedForward = -(float)WHEEL_SPEED_FF_DUTY;
  }

  integralNext = wheelSpeed.integral + error * ((float)dt / 1000.0f);
  if (integralNext > WHEEL_SPEED_I_LIMIT)
  {
    integralNext = WHEEL_SPEED_I_LIMIT;
  }
  else if (integralNext < -WHEEL_SPEED_I_LIMIT)
  {
    integralNext = -WHEEL_SPEED_I_LIMIT;
  }

  /* 4) 积分抗饱和：只有当积分不会把输出推向更深饱和时才接收它。 */
  duty = feedForward + (WHEEL_SPEED_KP * error) +
         (WHEEL_SPEED_KI * integralNext);
  if ((duty <= (float)MOTOR_DUTY_MAX) && (duty >= (float)(-MOTOR_DUTY_MAX)))
  {
    wheelSpeed.integral = integralNext;
  }
  else if ((error > 0.0f && duty < 0.0f) || (error < 0.0f && duty > 0.0f))
  {
    wheelSpeed.integral = integralNext;   /* 误差反向，积分有助于退出饱和 */
  }
  duty = feedForward + (WHEEL_SPEED_KP * error) +
         (WHEEL_SPEED_KI * wheelSpeed.integral);

  /* 5) 输出限幅 */
  if (duty > (float)MOTOR_DUTY_MAX)
  {
    duty = (float)MOTOR_DUTY_MAX;
  }
  else if (duty < (float)(-MOTOR_DUTY_MAX))
  {
    duty = (float)(-MOTOR_DUTY_MAX);
  }

  /* 6) PI 只更新目标占空比；实际 PWM 由 1ms 任务分段逼近。 */
  wheelSpeed.dutyTarget = (int16_t)duty;
}

/* ============================================================
   【中断回调函数】UART 接收完成回调（由 HAL 在 ISR 内调用）
   USART1 -> 速度指令 WheelSpeed_OnByte。工程只用 USART1，
   USART2/RS485 已移除，本函数只处理串口1。
   每次处理完必须重新 HAL_UART_Receive_IT，否则只收一个字节就停。
   ============================================================ */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    WheelSpeed_OnByte(wheelSpeedRxByte);
    (void)HAL_UART_Receive_IT(&huart1, &wheelSpeedRxByte, 1u);
    return;
  }
  if (huart->Instance == USART2)
  {
    Modbus_OnRxByte(modbusRxByte);
    (void)HAL_UART_Receive_IT(&huart2, &modbusRxByte, 1u);
  }
}

/* ============================================================
   转向电机位置环：TIM1_CH3/CH4 + AS5600(PB8/PB9) + PA7 原点
   ============================================================ */

/** @brief 设置回零输出方向 */
static void Steer_HomeApplyDirection(int8_t dir)
{
  steer.homeDir = dir;
  steer.duty = (int16_t)((dir > 0) ? STEER_HOME_DUTY : -STEER_HOME_DUTY);
  Motor_SetDuty(steer.motor, steer.duty);
}

/** @brief 回零失败：立即停转并置错误码 */
static void Steer_HomeAbort(uint8_t errorCode)
{
  Motor_SetDuty(steer.motor, 0);
  steer.duty = 0;
  steer.target = 0;
  steer.homeError = errorCode;
  steer.homeState = STEER_HOME_IDLE;
}

/** @brief PA7 原点边沿中断：只在进入有效电平时置位，窄脉冲也不会漏 */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin != STEER_TURN_INDEX_GPIO_PIN)
  {
    return;
  }
  if (AS5600_SteerIndexRead() != 0u)
  {
    steer.indexEdgePending = 1u;
  }
}

/** @brief 转向位置环初始化：绑定转向 AS5600，进入上电自动回零 */
void Steer_Init(Motor_Handle *motor, AS5600_Handle *encoder)
{
  steer.motor = motor;
  steer.encoder = encoder;
  steer.homeCountBase = (encoder != 0) ? AS5600_GetPosition(encoder) : 0;
  steer.target = 0;
  steer.duty = 0;
  steer.homeDir = (int8_t)STEER_HOME_DIR;
  steer.homeTick = HAL_GetTick();
  steer.homeError = STEER_HOME_ERR_NONE;
  steer.homeSettleActive = 0u;
  steer.homeSettleTick = 0u;
  steer.indexEdgePending = 0u;
  steerPosSettleActive = 0u;
  steerPosSettleTick = 0u;
  steerPosHold = 0u;
  steerPosMoveTick = 0u;
  steerTargetChanged = 0u;

  /* 上电先按默认方向，回零过程中再自动判一次 */
  steerCountSign = STEER_COUNT_SIGN_DEFAULT;
  dirDetectStartPos = steer.homeCountBase;
  dirDetectTick = steer.homeTick;
  dirDetectDone = 0u;

  steer.homeState = STEER_HOME_SEEKING;   /* 上电即开始找原点 */
}

void Steer_Stop(void)
{
  steer.target = Steer_GetCurrentDegrees();
  steer.duty = 0;
  steerPosSettleActive = 0u;
  steerPosHold = 1u;
  steerTargetChanged = 0u;
  if (steer.motor != 0)
  {
    Motor_SetDuty(steer.motor, 0);
  }
}

void Steer_SetDecayMode(Motor_DecayMode mode)
{
  if (steer.motor != 0)
  {
    Motor_SetDecayMode(steer.motor, mode);
  }
}

Motor_DecayMode Steer_GetDecayMode(void)
{
  return Motor_GetDecayMode(steer.motor);
}

void Steer_StartHoming(void)
{
  steer.homeCountBase = (steer.encoder != 0) ? AS5600_GetPosition(steer.encoder) : 0;
  steer.target = 0;
  steer.duty = 0;
  steer.homeDir = (int8_t)STEER_HOME_DIR;
  steer.homeTick = HAL_GetTick();
  steer.homeError = STEER_HOME_ERR_NONE;
  steer.homeSettleActive = 0u;
  steer.homeSettleTick = 0u;
  steer.indexEdgePending = 0u;
  steerPosSettleActive = 0u;
  steerPosSettleTick = 0u;
  steerPosHold = 0u;
  steerPosMoveTick = 0u;
  steerTargetChanged = 0u;
  steerCountSign = STEER_COUNT_SIGN_DEFAULT;
  dirDetectStartPos = steer.homeCountBase;
  dirDetectTick = steer.homeTick;
  dirDetectDone = 0u;
  steer.homeState = STEER_HOME_SEEKING;
  if (steer.motor != 0)
  {
    Motor_SetDuty(steer.motor, 0);
  }
}

/** @brief 把角度归一化到 0~359° */
static int32_t Steer_NormalizeDegrees(int32_t degrees)
{
  degrees %= STEER_ANGLE_FULL_DEG;
  if (degrees < 0)
  {
    degrees += STEER_ANGLE_FULL_DEG;
  }
  return degrees;
}

/** @brief 当前相对 PA7 原点的绝对角度，单位：度（0~359，分辨率 1°） */
int32_t Steer_GetCurrentDegrees(void)
{
  int32_t counts;
  int32_t magnitude;
  int32_t degrees;

  if (steer.encoder == 0)
  {
    return 0;
  }
  counts = (int32_t)steerCountSign *
           (AS5600_GetPosition(steer.encoder) - steer.homeCountBase);
  magnitude = (counts >= 0) ? counts : -counts;
  degrees = (magnitude + (STEER_COUNTS_PER_DEGREE / 2)) / STEER_COUNTS_PER_DEGREE;
  if (counts < 0)
  {
    degrees = -degrees;
  }
  return Steer_NormalizeDegrees(degrees);
}

/** @brief 回零过程中自动判断“电机正转方向”对应的编码器计数方向
  *        force=1 时不再等待起转，用于刚找到原点但还没采够变化量的兜底。
  */
static void Steer_DirectionDetect(uint8_t force)
{
  int32_t delta;

  if (dirDetectDone != 0u)
  {
    return;
  }
  if ((force == 0u) &&
      ((HAL_GetTick() - dirDetectTick) < STEER_DIR_DETECT_WAIT_MS))
  {
    return;   /* 给电机一点起转时间 */
  }

  delta = AS5600_GetPosition(steer.encoder) - dirDetectStartPos;
  if (delta > STEER_DIR_DETECT_DELTA)
  {
    steerCountSign = 1;
  }
  else if (delta < -STEER_DIR_DETECT_DELTA)
  {
    steerCountSign = -1;
  }
  else if (force == 0u)
  {
    return;   /* 变化太小，继续观察 */
  }
  /* force=1 且变化量不足时保留默认值，避免用噪声猜方向。 */
  dirDetectDone = 1u;
}

/** @brief 设置绝对目标角度（整数度，自动归一化到 0~359），未回零完成则忽略 */
void Steer_SetAngle(int32_t degrees)
{
  if (steer.homeState != STEER_HOME_DONE)
  {
    return;   /* 还没回零，不接受位置指令 */
  }
  steer.target = Steer_NormalizeDegrees(degrees);
  steerTargetChanged = 1u;
}

/** @brief 相对当前位置转动指定角度（整数度），未回零完成则忽略 */
void Steer_RotateByAngle(int32_t degrees)
{
  int32_t target;

  if (steer.homeState != STEER_HOME_DONE)
  {
    return;   /* 还没回零，不接受位置指令 */
  }

  /* 相对角以“上一次目标角”为基准，而不是实际反馈角。
     这样即使某次没有完全走到位，后续相对指令也不会累积误差。 */
  target = steer.target + degrees;
  steer.target = Steer_NormalizeDegrees(target);
  steerTargetChanged = 1u;
}

/** @brief 转向任务：回零状态机 + 位置环，主循环 1ms 调用 */
void Steer_Task(void)
{
  int32_t current;
  int32_t error;
  int32_t absError;
  int16_t duty;
  uint8_t feedbackOK;

  if ((steer.motor == 0) || (steer.encoder == 0))
  {
    return;
  }

  feedbackOK = AS5600_IsDataValid(steer.encoder);

  /* ---- 状态 1：上电回零——朝 STEER_HOME_DIR 转，找 PA7 每圈原点 ----
     1) PA7 由 EXTI 捕获边沿，窄脉冲也不会漏；
     2) 一旦出现原点有效边沿立即停转，并以当前编码器位置为零位基准；
     3) 回零过程中顺便判编码器方向，避免电机方向与计数方向相反时一直跑飞。 */
  if (steer.homeState == STEER_HOME_SEEKING)
  {
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = now - steer.homeTick;

    if (feedbackOK != 0u)
    {
      Steer_DirectionDetect(0u);
    }

    if (steer.indexEdgePending != 0u)
    {
      steer.indexEdgePending = 0u;
      Motor_SetDuty(steer.motor, 0);
      steer.duty = 0;
      /* 编码器此时若还读不到，零位基准无效，报错停转 */
      if (feedbackOK == 0u)
      {
        Steer_HomeAbort(STEER_HOME_ERR_NO_FEEDBACK);
        return;
      }
      Steer_DirectionDetect(1u);
      steer.homeCountBase = AS5600_GetPosition(steer.encoder);
      steer.target = 0;
      steer.homeError = STEER_HOME_ERR_NONE;
      steer.homeSettleActive = 1u;
      steer.homeSettleTick = now;
      steer.homeState = STEER_HOME_DONE;
      return;
    }

    if (elapsed >= STEER_HOME_PHASE_MS)
    {
      Steer_HomeAbort(STEER_HOME_ERR_NO_INDEX);
      return;
    }

    Steer_HomeApplyDirection(steer.homeDir);
    return;
  }

  /* ---- 状态 2：回零未完成（失败/未校准），不输出 ---- */
  if (steer.homeState != STEER_HOME_DONE)
  {
    return;
  }

  /* ---- 回零后稳定窗口：停住不动，结束后重新建立零位基准 ---- */
  if (steer.homeSettleActive != 0u)
  {
    if ((HAL_GetTick() - steer.homeSettleTick) < STEER_HOME_SETTLE_MS)
    {
      Motor_SetDuty(steer.motor, 0);
      steer.duty = 0;
      return;
    }
    steer.homeSettleActive = 0u;
    steer.homeCountBase = AS5600_GetPosition(steer.encoder);
  }

  /* 编码器失效时立即停转，避免无反馈空转 */
  if (feedbackOK == 0u)
  {
    steer.duty = 0;
    Motor_SetDuty(steer.motor, 0);
    return;
  }

  /* 到位确认窗口：进入到位带后先停机保持，避免临界抖动导致立刻反转 */
  if (steerPosSettleActive != 0u)
  {
    if ((HAL_GetTick() - steerPosSettleTick) < STEER_POS_SETTLE_MS)
    {
      steer.duty = 0;
      Motor_SetDuty(steer.motor, 0);
      return;
    }
    steerPosSettleActive = 0u;
    steerPosHold = 1u;
  }

  /* 新目标到达时解除保持，重新开始一次完整动作 */
  if (steerTargetChanged != 0u)
  {
    steerTargetChanged = 0u;
    steerPosHold = 0u;
    steerPosMoveTick = HAL_GetTick();
  }

  /* ---- 状态 3：正常位置环（A<角度> 是 0~359° 的绝对角度，走最短路径） ---- */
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
  absError = (error >= 0) ? error : -error;

  /* 已到位并保持：只有误差超过“到位带 + 迟滞”才重新动作，避免回差抖动 */
  if (steerPosHold != 0u)
  {
    if (absError <= ((int32_t)steerStopBandDeg + (int32_t)STEER_POS_HYSTERESIS_DEG))
    {
      steer.duty = 0;
      Motor_SetDuty(steer.motor, 0);
      return;
    }
    steerPosHold = 0u;
    steerPosMoveTick = HAL_GetTick();
  }

  /* 进入到位带立即停机，并保持一段确认窗口 */
  if (absError <= (int32_t)steerStopBandDeg)
  {
    steer.duty = 0;
    Motor_SetDuty(steer.motor, 0);
    if (steerPosSettleActive == 0u)
    {
      steerPosSettleActive = 1u;
      steerPosSettleTick = HAL_GetTick();
    }
    return;
  }
  steerPosSettleActive = 0u;

  /* 起步短时增力，随后固定占空比运行，保证大于电机启动死区 */
  if ((HAL_GetTick() - steerPosMoveTick) < STEER_POS_BOOST_MS)
  {
    duty = (error > 0) ? (int16_t)STEER_POS_BOOST_DUTY
                       : (int16_t)-STEER_POS_BOOST_DUTY;
  }
  else
  {
    duty = (error > 0) ? (int16_t)STEER_POS_RUN_DUTY
                       : (int16_t)-STEER_POS_RUN_DUTY;
  }
  steer.duty = duty;
  Motor_SetDuty(steer.motor, duty);
}
