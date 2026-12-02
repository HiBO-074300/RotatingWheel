/**
  ******************************************************************************
  * @file    control.h
  * @brief   车轮速度闭环控制（USART1 串口指令 "S<速度>"）
  *          本工程唯一控制环：串口给速度，AS5600 测速，PI 输出 PWM。
  ******************************************************************************
  */

#ifndef __CONTROL_H
#define __CONTROL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "stm32f1xx_hal.h"
#include "as5600.h"
#include "motor.h"

/* ---- RS485/Modbus 使用的整车参数 ---- */
#define WHEEL_COUNTS_PER_REV        4096u
#define WHEEL_CIRCUMFERENCE_MM      383u
#define WHEEL_MAX_SPEED_DEFAULT     1000u
#define WHEEL_STOP_BAND_DEFAULT     5u

/* ---- 速度环参数（就这几个，直接调） ---- */

/* 测速窗口 ms：每 N ms 统计一次位置差再算速度。
   AS5600 一圈 4096 counts，10ms 窗口分辨率约 100 counts/s，靠滤波抑制台阶。
   它同时是 PI 控制周期；控制周期保持 10ms，保证动态响应速度。 */
#define WHEEL_SPEED_SAMPLE_MS        10u

/* PI 参数，duty 范围 [-1000,1000]，速度单位 counts/s（一圈 4096）。 */
#define WHEEL_SPEED_KP               1.90f
#define WHEEL_SPEED_KI               0.10f
#define WHEEL_SPEED_I_LIMIT          1000.0f
/* 速度滤波：越大越平滑但越滞后。 */
#define WHEEL_SPEED_FILTER           0.35f

/* 摩擦前馈：先给一个基础占空比，PI 只做小幅修正，减少积分来回积/退。 */
#define WHEEL_SPEED_FF_DUTY          500
/* 目标速度斜坡：counts/s²，加速度和减速度分开，适应大惯量。 */
#define WHEEL_SPEED_RAMP_ACCEL       5000
#define WHEEL_SPEED_RAMP_DECEL       4000
/* 误差死区：小误差不再动 PI；不宜过大，否则会留下明显稳态误差。 */
#define WHEEL_SPEED_ERROR_DEADBAND   10.0f

/* 低速测速：控制周期仍为 10ms，但低速时用更长的滑动窗口提高分辨率。 */
#define WHEEL_SPEED_HISTORY_SIZE         6u
#define WHEEL_SPEED_LOW_WINDOW_THRESHOLD 1500   /* counts/s，低于此值用长窗口 */
#define WHEEL_SPEED_LOW_WINDOW_INTERVALS 4u     /* 4×10ms=40ms 测速窗口 */

/* 位置模式减速：按剩余距离计算允许速度，提前刹车，避免大惯量冲过目标。 */
#define WHEEL_POS_DECEL_COUNTS       6000

/* 归零点野值剔除：单次速度超过 |目标|×4 且超过下限，判为编码器边界干扰。
   启动时真实超调不应被误删，因此门限适当放宽。 */
#define WHEEL_SPEED_GLITCH_FACTOR    4.0f
#define WHEEL_SPEED_GLITCH_MIN       4000.0f
/* PWM 分段逼近：步长随“当前 PWM 与目标 PWM 的差值”自适应。
   差值大时步长大，接近目标时步长自动变小。 */
#define WHEEL_DUTY_STEP_MIN          1
#define WHEEL_DUTY_STEP_MAX          4
#define WHEEL_DUTY_STEP_DIV          32

typedef struct
{
  Motor_Handle *motor;       /* 车轮电机 TIM1_CH1/CH2 */
  AS5600_Handle *encoder;    /* 车轮测速编码器 encoderAux（软件 I2C） */
  int32_t target;            /* 当前斜坡后的目标速度 counts/s */
  int32_t targetCmd;         /* 外部请求目标速度 counts/s，0 = 停车 */
  int32_t samplePos;         /* 测速窗口起点位置 */
  uint32_t sampleTick;       /* 测速窗口起点时刻 ms */
  int32_t posHistory[WHEEL_SPEED_HISTORY_SIZE];  /* 滑动测速位置历史 */
  uint32_t tickHistory[WHEEL_SPEED_HISTORY_SIZE];/* 滑动测速时刻历史 */
  uint8_t historyIndex;      /* 历史缓冲区写位置 */
  uint8_t historyCount;      /* 已填充的历史样本数 */
  float measured;            /* 滤波后实测速度 counts/s */
  float integral;            /* PI 积分项 */
  int16_t duty;              /* 当前实际输出占空比 */
  int16_t dutyTarget;        /* PI 计算出的目标占空比，1ms 分段逼近 */
  uint32_t lastByteTick;     /* 最近字节到达时刻，用于无换行指令兜底解析 */
  uint8_t cmdIndex;          /* 指令缓冲写位置 */
  uint8_t cmdBuffer[16];     /* 指令缓冲 */
  uint8_t mode;              /* 0=停止 1=恒速 2=定距恒速 */
  int32_t positionZero;      /* 位置清零基准，counts */
  int32_t posStart;          /* 本次位置指令起点，counts */
  int32_t posTarget;         /* 本次位置指令目标，counts */
  int32_t posSpeedCounts;    /* 位置模式恒速，counts/s */
  uint8_t posDone;           /* 位置到位标志 */
  uint16_t maxSpeedMmS;      /* Modbus 可配置，掉电保存 */
  uint16_t stopBandMm;       /* Modbus 可配置，掉电保存 */
} WheelSpeed_Handle;

extern WheelSpeed_Handle wheelSpeed;
extern uint8_t wheelSpeedRxByte;        /* USART1 中断写入的单字节 */

void WheelSpeed_Init(Motor_Handle *motor, AS5600_Handle *encoder);
void WheelSpeed_SetTarget(int32_t countsPerSec);
void WheelSpeed_OnByte(uint8_t byte);
void WheelSpeed_Task(void);
void WheelSpeed_Stop(void);
void WheelSpeed_SetPositionCommand(int32_t distanceMm, uint16_t speedMmS);
void WheelSpeed_ClearPosition(void);
int32_t WheelSpeed_GetPositionMm(void);
int16_t WheelSpeed_GetSpeedMmS(void);
uint8_t WheelSpeed_IsPositionDone(void);
void WheelSpeed_SetDecayMode(Motor_DecayMode mode);
Motor_DecayMode WheelSpeed_GetDecayMode(void);

/* ---- 转向电机位置环（TIM1_CH3/CH4，AS5600 软件 I2C PB8/PB9 + PA7 每圈原点） ----
   A<角度> 是机构整圈内的绝对角度（0~359°），PA7 原点为 0°。编码器一圈 4096 counts，
   转向机构一圈编码器约 3 圈，所以 1° ≈ 4096*3/360 ≈ 34 counts；换算不要求很精确。
   AS5600 累计位置负责跨编码器 0/4095 边界，PA7 只负责上电建立整圈零点。 */

#define STEER_ANGLE_FULL_DEG         360      /* 机构一整圈 */
#define STEER_COUNTS_PER_DEGREE      34L      /* 1° 对应的编码器 counts（近似） */
/* 编码器方向：+1=正转时累计值增加，-1=减少。回零过程中自动检测一次。 */
#define STEER_COUNT_SIGN_DEFAULT     1
/* 方向检测：正转命令发出后等待电机起转，再看累计位置变化方向。 */
#define STEER_DIR_DETECT_WAIT_MS     150u
#define STEER_DIR_DETECT_DELTA       30L

/* 位置环参数：电机启动死区约 650，按误差比例算出的小占空比根本推不动。
   起步先短时增力，随后固定占空比运行；到位后进入保持，靠迟滞避免回差抖动。 */
#define STEER_POS_RUN_DUTY          850      /* 运行占空比，必须大于启动死区 */
#define STEER_POS_BOOST_DUTY        850      /* 起步增力，帮助克服静摩擦和回差 */
#define STEER_POS_BOOST_MS          150u     /* 起步增力持续时间 */
#define STEER_POS_STOP_BAND_DEG     3        /* 到位带：进入后停机 */
#define STEER_POS_HYSTERESIS_DEG    3        /* 到位后允许的额外漂移，超过才重新动作 */
#define STEER_POS_SETTLE_MS         200u     /* 停机确认窗口，防止临界处反复补脉冲 */

extern int8_t steerCountSign;    /* 当前编码器方向（上电自动检测） */
extern uint16_t steerStopBandDeg; /* Modbus 可配置，不保存 */

/* 上电自动回零：朝 STEER_HOME_DIR 转，直到 PA7 原点有效边沿（EXTI 硬件捕获）；15s 兜底超时报错。 */
#define STEER_HOME_DIR            1      /* +1 正转 / -1 反转 */
#define STEER_HOME_DUTY           850
#define STEER_HOME_PHASE_MS       15000u
#define STEER_HOME_SETTLE_MS      10u   /* 找到原点后屏蔽机械反冲 */

/* 回零错误码：0=无，1=超时未找到原点，2=编码器数据无效 */
#define STEER_HOME_ERR_NONE       0u
#define STEER_HOME_ERR_NO_INDEX   1u
#define STEER_HOME_ERR_NO_FEEDBACK 2u

/* 回零状态 */
typedef enum
{
  STEER_HOME_IDLE = 0,     /* 未回零 / 回零失败 */
  STEER_HOME_SEEKING,      /* 正在找原点 */
  STEER_HOME_DONE          /* 已找到原点，位置环可用 */
} SteerHomeState;

typedef struct
{
  Motor_Handle *motor;       /* 转向电机 TIM1_CH3/CH4 */
  AS5600_Handle *encoder;    /* 转向 AS5600（PB8/PB9 软件 I2C） */
  int32_t homeCountBase;     /* PA7 原点处的编码器累计位置 */
  int32_t target;            /* 目标角度，单位：度 */
  int16_t duty;              /* 当前输出占空比 */
  SteerHomeState homeState;
  uint32_t homeTick;         /* 回零起始时刻 */
  int8_t homeDir;            /* 当前回零方向 */
  uint8_t homeError;
  uint8_t homeSettleActive;
  uint32_t homeSettleTick;
  volatile uint8_t indexEdgePending; /* PA7 EXTI 捕获到原点有效边沿 */
} Steer_Handle;

extern Steer_Handle steer;

void Steer_Init(Motor_Handle *motor, AS5600_Handle *encoder);
int32_t Steer_GetCurrentDegrees(void);     /* 当前绝对角度，0~359 */
void Steer_SetAngle(int32_t degrees);      /* 绝对目标角度，整数度，自动归一化 */
void Steer_RotateByAngle(int32_t degrees); /* 相对上一次目标角转动整数度，避免误差累积 */
void Steer_Stop(void);                     /* 停止并保持当前角度 */
void Steer_SetDecayMode(Motor_DecayMode mode);
Motor_DecayMode Steer_GetDecayMode(void);
void Steer_StartHoming(void);              /* 重新启动回零 */
void Steer_Task(void);                  /* 回零状态机 + 位置环，主循环 1ms 调用 */

#ifdef __cplusplus
}
#endif

#endif /* __CONTROL_H */
