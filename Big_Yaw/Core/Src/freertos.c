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

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for INS_Task */
osThreadId_t INS_TaskHandle;
const osThreadAttr_t INS_Task_attributes = {
  .name = "INS_Task",
  .stack_size = 512 * 4,
  .priority = (osPriority_t) osPriorityRealtime,
};
/* Definitions for System_Up_Data_ */
osThreadId_t System_Up_Data_Handle;
const osThreadAttr_t System_Up_Data__attributes = {
  .name = "System_Up_Data_",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal4,
};
/* Definitions for Referee_Task */
osThreadId_t Referee_TaskHandle;
const osThreadAttr_t Referee_Task_attributes = {
  .name = "Referee_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityHigh,
};
/* Definitions for Big_yaw_Task */
osThreadId_t Big_yaw_TaskHandle;
const osThreadAttr_t Big_yaw_Task_attributes = {
  .name = "Big_yaw_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for Chassis_Task */
osThreadId_t Chassis_TaskHandle;
const osThreadAttr_t Chassis_Task_attributes = {
  .name = "Chassis_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityAboveNormal,
};
/* Definitions for System_Task */
osThreadId_t System_TaskHandle;
const osThreadAttr_t System_Task_attributes = {
  .name = "System_Task",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal4,
};
/* Definitions for Decision_Task */
osThreadId_t Decision_TaskHandle;
const osThreadAttr_t Decision_Task_attributes = {
  .name = "Decision_Task",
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
/* Definitions for Detect_Task */
osThreadId_t Detect_TaskHandle;
const osThreadAttr_t Detect_Task_attributes = {
  .name = "Detect_Task",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityBelowNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_INS_Task(void *argument);
void Start_System_Up_Data_Task(void *argument);
void Start_Referee_Task(void *argument);
void Start_Big_Yaw_Task(void *argument);
void Start_Chassis_Task(void *argument);
void Start_System_Task(void *argument);
void Start_Decision_Task(void *argument);
void Start_Transmit_Task(void *argument);
void Start_Detect_Task(void *argument);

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

  /* creation of INS_Task */
  INS_TaskHandle = osThreadNew(Start_INS_Task, NULL, &INS_Task_attributes);

  /* creation of System_Up_Data_ */
  System_Up_Data_Handle = osThreadNew(Start_System_Up_Data_Task, NULL, &System_Up_Data__attributes);

  /* creation of Referee_Task */
  Referee_TaskHandle = osThreadNew(Start_Referee_Task, NULL, &Referee_Task_attributes);

  /* creation of Big_yaw_Task */
  Big_yaw_TaskHandle = osThreadNew(Start_Big_Yaw_Task, NULL, &Big_yaw_Task_attributes);

  /* creation of Chassis_Task */
  Chassis_TaskHandle = osThreadNew(Start_Chassis_Task, NULL, &Chassis_Task_attributes);

  /* creation of System_Task */
  System_TaskHandle = osThreadNew(Start_System_Task, NULL, &System_Task_attributes);

  /* creation of Decision_Task */
  Decision_TaskHandle = osThreadNew(Start_Decision_Task, NULL, &Decision_Task_attributes);

  /* creation of Transmit_Task */
  Transmit_TaskHandle = osThreadNew(Start_Transmit_Task, NULL, &Transmit_Task_attributes);

  /* creation of Detect_Task */
  Detect_TaskHandle = osThreadNew(Start_Detect_Task, NULL, &Detect_Task_attributes);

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

/* USER CODE BEGIN Header_Start_System_Up_Data_Task */
/**
* @brief Function implementing the System_Up_Data_ thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_System_Up_Data_Task */
__weak void Start_System_Up_Data_Task(void *argument)
{
  /* USER CODE BEGIN Start_System_Up_Data_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_System_Up_Data_Task */
}

/* USER CODE BEGIN Header_Start_Referee_Task */
/**
* @brief Function implementing the Referee_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Referee_Task */
__weak void Start_Referee_Task(void *argument)
{
  /* USER CODE BEGIN Start_Referee_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Referee_Task */
}

/* USER CODE BEGIN Header_Start_Big_Yaw_Task */
/**
* @brief Function implementing the Big_yaw_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Big_Yaw_Task */
__weak void Start_Big_Yaw_Task(void *argument)
{
  /* USER CODE BEGIN Start_Big_Yaw_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Big_Yaw_Task */
}

/* USER CODE BEGIN Header_Start_Chassis_Task */
/**
* @brief Function implementing the Chassis_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Chassis_Task */
__weak void Start_Chassis_Task(void *argument)
{
  /* USER CODE BEGIN Start_Chassis_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Chassis_Task */
}

/* USER CODE BEGIN Header_Start_System_Task */
/**
* @brief Function implementing the System_Task thread.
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

/* USER CODE BEGIN Header_Start_Decision_Task */
/**
* @brief Function implementing the Decision_Task thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_Decision_Task */
__weak void Start_Decision_Task(void *argument)
{
  /* USER CODE BEGIN Start_Decision_Task */
  /* Infinite loop */
  for(;;)
  {
    osDelay(1);
  }
  /* USER CODE END Start_Decision_Task */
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

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */
/* configCHECK_FOR_STACK_OVERFLOW = 2 / configUSE_MALLOC_FAILED_HOOK = 1 配套的钩子。
   跑到这里就是真溢出了：此时暂停调试器，从调用栈就能看出是哪个任务。 */
void vApplicationStackOverflowHook(TaskHandle_t xTask, char *pcTaskName)
{
  (void)xTask;
  (void)pcTaskName;
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}

void vApplicationMallocFailedHook(void)
{
  taskDISABLE_INTERRUPTS();
  for (;;)
  {
  }
}
/* USER CODE END Application */

