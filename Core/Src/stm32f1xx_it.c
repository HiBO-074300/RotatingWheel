/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32f1xx_it.c
  * @brief   中断服务函数（ISR）入口：SysTick 与 USART1
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32f1xx_it.h"
/* USER CODE BEGIN Includes */
#include "usart.h"
#include "as5600.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M3 Processor Interruption and Exception Handlers          */
/******************************************************************************/

/** @brief 不可屏蔽中断 */
void NMI_Handler(void)
{
  while (1) {}
}

/** @brief 硬件错误中断 */
void HardFault_Handler(void)
{
  while (1) {}
}

/** @brief 内存管理错误中断 */
void MemManage_Handler(void)
{
  while (1) {}
}

/** @brief 总线错误中断 */
void BusFault_Handler(void)
{
  while (1) {}
}

/** @brief 指令错误中断 */
void UsageFault_Handler(void)
{
  while (1) {}
}

/** @brief 系统服务调用 */
void SVC_Handler(void)
{
}

/** @brief 调试监视器 */
void DebugMon_Handler(void)
{
}

/** @brief 可挂起系统调用 */
void PendSV_Handler(void)
{
}

/** @brief 系统节拍中断：提供 HAL_GetTick() 毫秒时基 */
void SysTick_Handler(void)
{
  HAL_IncTick();
}

/******************************************************************************/
/* STM32F1xx Peripheral Interrupt Handlers                                    */
/******************************************************************************/

/**
  * @brief USART1 全局中断（速度指令接收）
  *
  * 调用链：硬件中断 -> 本函数 -> HAL_UART_IRQHandler -> HAL_UART_RxCpltCallback
  *         (位于 control.c) -> WheelSpeed_OnByte -> 解析 S<速度>。
  */
void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

/** @brief USART2 全局中断（RS485 Modbus 接收） */
void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

/* USER CODE BEGIN 1 */
/** @brief EXTI9_5：PA7 转向原点边沿捕获 */
void EXTI9_5_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(STEER_TURN_INDEX_GPIO_PIN);
}
/* USER CODE END 1 */
/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
