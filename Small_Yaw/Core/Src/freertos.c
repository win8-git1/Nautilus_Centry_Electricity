/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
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
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "FreeRTOS.h"
#include "cmsis_os2.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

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
/* USER CODE BEGIN Variables */
/* Definitions for Imu_Updata_Task */

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Transmit_Task */
osThreadId_t Transmit_TaskHandle;
const osThreadAttr_t Transmit_Task_attributes = {
  .name = "Transmit_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for system_Task */
osThreadId_t system_TaskHandle;
const osThreadAttr_t system_Task_attributes = {
  .name = "system_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for Detect_Task */
osThreadId_t Detect_TaskHandle;
const osThreadAttr_t Detect_Task_attributes = {
  .name = "Detect_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};
/* Definitions for INS_Task */
osThreadId_t INS_TaskHandle;
const osThreadAttr_t INS_Task_attributes = {
  .name = "INS_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for Small_Yaw_Task */
osThreadId_t Small_Yaw_TaskHandle;
const osThreadAttr_t Small_Yaw_Task_attributes = {
  .name = "Small_Yaw_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Shoot_Task */
osThreadId_t Shoot_TaskHandle;
const osThreadAttr_t Shoot_Task_attributes = {
  .name = "Shoot_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Trigger_Task */
osThreadId_t Trigger_TaskHandle;
const osThreadAttr_t Trigger_Task_attributes = {
  .name = "Trigger_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Imu_Updata_Task */
osThreadId_t Imu_Updata_TaskHandle;
const osThreadAttr_t Imu_Updata_Task_attributes = {
  .name = "Imu_Updata_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for VOFA_Task */
osThreadId_t VOFA_TaskHandle;
const osThreadAttr_t VOFA_Task_attributes = {
  .name = "VOFA_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_Transmit_Task(void *argument);
void Start_System_Task(void *argument);
void Start_Detect_Task(void *argument);
void Start_INS_Task(void *argument);
void Start_Small_Yaw_Task(void *argument);
void Start_Shoot_Task(void *argument);
void Start_Trigger_Task(void *argument);
void Start_Imu_Task(void *argument);
void Start_VOFA_Task(void *argument);

extern void MX_USB_DEVICE_Init(void);
void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Transmit_Task */
  Transmit_TaskHandle = osThreadNew(Start_Transmit_Task, NULL, &Transmit_Task_attributes);

  /* creation of system_Task */
  system_TaskHandle = osThreadNew(Start_System_Task, NULL, &system_Task_attributes);

  /* creation of Detect_Task */
  Detect_TaskHandle = osThreadNew(Start_Detect_Task, NULL, &Detect_Task_attributes);

  /* creation of INS_Task */
  INS_TaskHandle = osThreadNew(Start_INS_Task, NULL, &INS_Task_attributes);

  /* creation of Small_Yaw_Task */
  Small_Yaw_TaskHandle = osThreadNew(Start_Small_Yaw_Task, NULL, &Small_Yaw_Task_attributes);

  /* creation of Shoot_Task */
  Shoot_TaskHandle = osThreadNew(Start_Shoot_Task, NULL, &Shoot_Task_attributes);

  /* creation of Trigger_Task */
  Trigger_TaskHandle = osThreadNew(Start_Trigger_Task, NULL, &Trigger_Task_attributes);

  /* creation of Imu_Updata_Task */
  Imu_Updata_TaskHandle = osThreadNew(Start_Imu_Task, NULL, &Imu_Updata_Task_attributes);

  /* creation of VOFA_Task */
  VOFA_TaskHandle = osThreadNew(Start_VOFA_Task, NULL, &VOFA_Task_attributes);

  /* USER CODE BEGIN RTOS_THREADS */

  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* init code for USB_DEVICE */
  MX_USB_DEVICE_Init();
  /* USER CODE BEGIN StartDefaultTask */
  /* Infinite loop */
  for(;;)
  {
    vTaskDelete(NULL);
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Start_Transmit_Task */
/**
* @brief Function implementing the Transmit_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Transmit_Task */
__weak void Start_Transmit_Task(void *argument)
{
  /* USER CODE BEGIN Start_Transmit_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Transmit_Task */
}

/* USER CODE BEGIN Header_Start_System_Task */
/**
* @brief Function implementing the system_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_System_Task */
__weak void Start_System_Task(void *argument)
{
  /* USER CODE BEGIN Start_System_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_System_Task */
}

/* USER CODE BEGIN Header_Start_Detect_Task */
/**
* @brief Function implementing the Detect_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Detect_Task */
__weak void Start_Detect_Task(void *argument)
{
  /* USER CODE BEGIN Start_Detect_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Detect_Task */
}

/* USER CODE BEGIN Header_Start_INS_Task */
/**
* @brief Function implementing the INS_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_INS_Task */
__weak void Start_INS_Task(void *argument)
{
  /* USER CODE BEGIN Start_INS_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_INS_Task */
}

/* USER CODE BEGIN Header_Start_Small_Yaw_Task */
/**
* @brief Function implementing the Small_Yaw_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Small_Yaw_Task */
__weak void Start_Small_Yaw_Task(void *argument)
{
  /* USER CODE BEGIN Start_Small_Yaw_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Small_Yaw_Task */
}

/* USER CODE BEGIN Header_Start_Shoot_Task */
/**
* @brief Function implementing the Shoot_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Shoot_Task */
__weak void Start_Shoot_Task(void *argument)
{
  /* USER CODE BEGIN Start_Shoot_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Shoot_Task */
}

/* USER CODE BEGIN Header_Start_Trigger_Task */
/**
* @brief Function implementing the Trigger_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Trigger_Task */
__weak void Start_Trigger_Task(void *argument)
{
  /* USER CODE BEGIN Start_Trigger_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Trigger_Task */
}

/* USER CODE BEGIN Header_Start_Imu_Task */
/**
* @brief Function implementing the Imu_Updata_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Imu_Task */
__weak void Start_Imu_Task(void *argument)
{
  /* USER CODE BEGIN Start_Imu_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Imu_Task */
}

/* USER CODE BEGIN Header_Start_VOFA_Task */
/**
* @brief Function implementing the VOFA_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_VOFA_Task */
__weak void Start_VOFA_Task(void *argument)
{
  /* USER CODE BEGIN Start_VOFA_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_VOFA_Task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

