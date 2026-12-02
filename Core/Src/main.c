/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : 车轮速度闭环主程序
  *
 *  系统做两件事：车轮速度环 + 转向位置环。
 *  - 车轮测速：AS5600，第一路软件 I2C（PB10/PB11，encoderAux）
 *  - 转向编码器：AS5600，第二路软件 I2C（PB8/PB9，encoderSteer）
 *  - 转向位置反馈：AS5600 累计位置换算整圈角度（0~359°），PA7 上电回零；LED2 指示 PA7
 *  - 指令与上报：USART1（PB6/PB7 无线模块），中断收字节；5Hz 上报 AS5600 原始角度 R 与整圈绝对角度 A
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */
#include "as5600.h"       /* AS5600 角度/位置读取 */
#include "motor.h"        /* 电机 PWM 驱动 */
#include "control.h"      /* 车轮速度闭环 */
#include "led.h"          /* LED 指示 */
#include "rf_module.h"    /* 无线模块配置与诊断上报 */
#include "config_store.h" /* Modbus 配置掉电保存 */
#include "modbus_slave.h" /* RS485 Modbus RTU 从机 */
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
AS5600_Handle encoderAux;       /* 车轮测速编码器：第一路软件 I2C (PB10/PB11) */
AS5600_Handle encoderSteer;     /* 转向编码器：第二路软件 I2C (PB8/PB9) */
Motor_Handle motorTurntable;    /* 车轮电机：TIM1_CH1/CH2 (PA8/PA9) */
Motor_Handle motorSteer;        /* 转向电机：TIM1_CH3/CH4 (PA10/PA11) */
uint32_t encoderTick;           /* 编码器读取节拍 */
uint32_t wheelTick;             /* 速度环节拍 */
uint32_t steerTick;             /* 转向位置环节拍 */
uint32_t ledTick;               /* LED 刷新节拍 */
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  程序入口
  * @retval int
  */
int main(void)
{
  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU 配置：复位外设、Flash 接口、SysTick */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* 配置系统时钟 72MHz */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* 外设初始化：只保留速度环真正用到的 */
  MX_GPIO_Init();        /* LED / 电机使能 / 无线模块控制脚 */
  MX_TIM1_Init();        /* 车轮 PWM */
  MX_USART1_UART_Init(); /* 无线模块 + 调试（PB6/PB7） */
  MX_USART2_UART_Init(); /* RS485 Modbus（PA2/PA3，115200） */
  /* USER CODE BEGIN 2 */

  /* TIM1 自动重装载值设为 3599 -> 72MHz/3600 = 20kHz PWM */
  __HAL_TIM_SET_AUTORELOAD(&htim1, MOTOR_PWM_ARR);

  /* 车轮电机：TIM1_CH1/CH2 (PA8/PA9) */
  Motor_Init(&motorTurntable, &htim1, TIM_CHANNEL_1, TIM_CHANNEL_2);

  /* 转向电机：TIM1_CH3/CH4 (PA10/PA11) */
  Motor_Init(&motorSteer, &htim1, TIM_CHANNEL_3, TIM_CHANNEL_4);

  /* 测速编码器：第一路软件 I2C (PB10/PB11，AS5600_Init 内部配置 GPIO) */
  (void)AS5600_Init(&encoderAux);

  /* 转向编码器：第二路软件 I2C (PB8/PB9)，PA7 是转向每圈原点输入。 */
  (void)AS5600_InitOnPins(&encoderSteer, STEER_SW_SCL_PORT, STEER_SW_SCL_PIN,
                          STEER_SW_SDA_PORT, STEER_SW_SDA_PIN);
  AS5600_SteerIndexInit();

  /* 加载掉电保存配置 */
  ConfigStore_Init();

  /* 速度环初始化 + 开启 USART1 单字节接收中断。
     收字节链路：USART1_IRQHandler -> HAL_UART_RxCpltCallback -> WheelSpeed_OnByte */
  WheelSpeed_Init(&motorTurntable, &encoderAux);
  wheelSpeed.maxSpeedMmS = configStore.maxSpeedMmS;
  wheelSpeed.stopBandMm = configStore.stopBandMm;
  (void)HAL_UART_Receive_IT(&huart1, &wheelSpeedRxByte, 1u);

  /* 转向位置环：AS5600 反馈 + PA7 原点，A<角度> 指令控制 */
  Steer_Init(&motorSteer, &encoderSteer);

  /* LED 与无线模块 */
  LED_Init();
  RF_Init();             /* 上电保持 CS 使能（模块不使能时收不到数据） */

  /* RS485 Modbus 从机：PA4=DE，USART2 中断接收 */
  Modbus_Init();
  /* USER CODE END 2 */

  /* 主循环 */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now = HAL_GetTick();

    /* 1ms：刷新两路编码器位置（车轮速度环 + 转向编码器） */
    if ((now - encoderTick) >= AS5600_READ_PERIOD_MS)
    {
      encoderTick = now;
      (void)AS5600_Update(&encoderAux);
      (void)AS5600_Update(&encoderSteer);
    }

    /* 1ms：车轮速度环 */
    if ((now - wheelTick) >= 1u)
    {
      wheelTick = now;
      WheelSpeed_Task();
    }

    /* 1ms：转向位置环（AS5600 反馈 + PA7 原点） */
    if ((now - steerTick) >= 1u)
    {
      steerTick = now;
      Steer_Task();
    }

    /* Modbus 帧处理 */
    Modbus_Task();

    /* 10ms：LED 指示，降低无意义刷新开销 */
    if ((now - ledTick) >= 10u)
    {
      ledTick = now;
      LED_MirrorInputs();
    }

  }
  /* USER CODE END 3 */
}

/**
  * @brief 系统时钟配置：HSE 8MHz -> PLL x9 = 72MHz
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.HSEPredivValue = RCC_HSE_PREDIV_DIV1;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLMUL = RCC_PLL_MUL9;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  错误发生时的处理（关中断死循环）
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
