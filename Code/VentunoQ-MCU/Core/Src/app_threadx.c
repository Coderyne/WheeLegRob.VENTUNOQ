/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    app_threadx.c
  * @author  MCD Application Team
  * @brief   ThreadX applicative file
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
#include "app_threadx.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "communication_config.h"
#include "app_status.h"
#ifdef MOTOR_POLL
#include "app_chassis.h"
#ifndef MOTOR_ZERO_ONLY
#include "app_buzzer.h"
#endif
#endif
#include "fault_diag.h"
#ifdef UART5_LOOPBACK
#include "uart5_loopback.h"
#else
#include "app_imu.h"
#endif
#if ENABLE_VOFA
#include "app_vofa.h"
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
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/**
  * @brief  Application ThreadX Initialization.
  * @param memory_ptr: memory pointer
  * @retval int
  */
UINT App_ThreadX_Init(VOID *memory_ptr)
{
  UINT ret = TX_SUCCESS;
  /* USER CODE BEGIN App_ThreadX_MEM_POOL */

  /* USER CODE END App_ThreadX_MEM_POOL */
  /* USER CODE BEGIN App_ThreadX_Init */
  if (tx_thread_stack_error_notify(Diag_StackError) != TX_SUCCESS) return TX_THREAD_ERROR;
#ifdef UART5_LOOPBACK
  if (UART5_Loopback_Init() != TX_SUCCESS) return TX_THREAD_ERROR;
#else
  if (App_IMU_Init() != TX_SUCCESS) return TX_THREAD_ERROR;
#endif
#if ENABLE_VOFA
  if (App_Vofa_Init() != TX_SUCCESS) return TX_THREAD_ERROR;
#endif
#ifdef MOTOR_POLL
#ifndef MOTOR_ZERO_ONLY
  if (App_Buzzer_Init() != TX_SUCCESS) return TX_THREAD_ERROR;
#endif
  if (App_Chassis_Init() != TX_SUCCESS) return TX_THREAD_ERROR;
#endif
  /* 初始化状态灯和 USB CDC。 */
  if (App_Status_Init(memory_ptr) != TX_SUCCESS)
  {
    ret = TX_THREAD_ERROR;
  }
  /* USER CODE END App_ThreadX_Init */

  return ret;
}

  /**
  * @brief  Function that implements the kernel's initialization.
  * @param  None
  * @retval None
  */
void MX_ThreadX_Init(void)
{
  /* USER CODE BEGIN Before_Kernel_Start */

  /* USER CODE END Before_Kernel_Start */

  tx_kernel_enter();

  /* USER CODE BEGIN Kernel_Start_Error */

  /* USER CODE END Kernel_Start_Error */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
