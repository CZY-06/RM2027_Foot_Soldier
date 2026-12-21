/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "cmsis_os.h"
#include "can.h"
#include "dma.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "Common/Uart1_Buffer.h"
#include "Board_Config.h"
#ifdef CAN_AUTOBOOT
#include "auto_boot.h"
#endif
#include "Remote_Control_test.h"
#if defined(RM2027_IMU_DIAG)
#include "Imu_Diagnostic.h"
#elif defined(RM2027_FOLD_UPPER_APP)
#include "Gimbal/Upper_Gimbal.h"
#elif defined(RM2027_FOLD_ANGLE_TEST)
#include "Fold_Angle_Test.h"
#endif
#if defined(RM2027_GIMBAL_RELAY)
#include "Gimbal_Relay.h"
#endif
#if RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
#include "Board/LowerBoard.h"
#else
#include "Board/UpperBoard.h"
#if defined(RM2027_FOLD_OBSERVE_TEST)
#include "Gimbal/Gimbal_App.h"
#elif defined(RM2027_SHOOT_TEST)
#include "Shoot_Observe.h"
#endif
#endif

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

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_DMA_Init();
  MX_CAN1_Init();
  MX_USART1_UART_Init();
  MX_USART3_UART_Init();
  MX_SPI1_Init();
  MX_TIM10_Init();
  MX_CAN2_Init();
  /* USER CODE BEGIN 2 */
  if (Uart1_Buffer_Init(&huart1) != HAL_OK) Error_Handler();
#if defined(RM2027_IMU_DIAG)
  ImuDiagnostic_Init();
#elif defined(RM2027_FOLD_UPPER_APP)
  NeckPitch_InitTypeDef config;
  NeckPitch_StructInit(&config);
  if (UpperGimbal_Init(&hcan1, &hcan2, &config) != HAL_OK) Error_Handler();
#elif defined(RM2027_FOLD_ANGLE_TEST)
  FoldAngle_InitTypeDef config;
  FoldAngle_StructInit(&config);
  if (FoldAngle_Init(&hcan1, &hcan2, &huart1, &config) != HAL_OK) Error_Handler();
#elif defined(RM2027_GIMBAL_RELAY)
  if (GimbalRelay_Init(&hcan1, &huart1) != HAL_OK) Error_Handler();
#if RM2027_BOARD_ROLE == RM2027_ROLE_UPPER
  if (GimbalApp_Init(&hcan2, &huart1) != HAL_OK) Error_Handler();
#endif
#elif RM2027_BOARD_ROLE == RM2027_ROLE_LOWER
  if (RemoteControlTest_Init(&huart3, RC_ET08) != HAL_OK) Error_Handler();
  if (LowerBoard_Init(&hcan2) != HAL_OK) Error_Handler();
#else
#if !defined(RM2027_FOLD_OBSERVE_TEST)
  if (UpperBoard_Init(&hcan1) != HAL_OK) Error_Handler();
#endif
#if defined(RM2027_FOLD_OBSERVE_TEST)
  if (GimbalApp_Init(&hcan2, &huart1) != HAL_OK) Error_Handler();
#elif defined(RM2027_SHOOT_TEST)
  if (ShootObserve_Init(&hcan2, &huart1) != HAL_OK) Error_Handler();
#endif
#endif

#ifdef CAN_AUTOBOOT
  AutoBoot_Init();
#endif
  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  Error_Handler();  /* 调度器启动失败时停在错误处理。 */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 6;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM6 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM6)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
