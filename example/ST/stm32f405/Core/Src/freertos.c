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
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stdio.h>
#include "as5600.h"
#include "adc.h"
#include "current_sense.h"
#include "foc_controller.h"
#include "tim.h"
#include "motor.h"
#include "speed_controller.h"
#include "qdebug.h"
#include "ec11.h"
#include <stdio.h>
#include <stdint.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
data_t g_data;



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
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};
/* Definitions for debug */
osThreadId_t debugHandle;
const osThreadAttr_t debug_attributes = {
  .name = "debug",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void debug_task(void *argument);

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

  /* creation of debug */
  debugHandle = osThreadNew(debug_task, NULL, &debug_attributes);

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
  /* USER CODE BEGIN StartDefaultTask */
	/* Infinite loop */
//	printf("hello motor\r\n");
	
			g_data.tar_rpm = 0.0f;
	
	/* 读取配置 -> 修改滤波 -> 回读验证 */
//		if (AS5600_ConfigFilterDebug() != HAL_OK)
//		{
//				printf("AS5600 config failed!\r\n");
//		}

		qdebug_init();


			Motor_Init();
			SpeedController_Init();
			CurrentSense_Init();

			HAL_TIM_Base_Start_IT(&htim5);

			HAL_Delay(100);

			Motor_Start();

			HAL_Delay(200);

			CurrentSense_CalibrateOffset();


			Motor_Align();


			SpeedController_Reset();

			/* 20RPM = 2.0944rad/s */
			SpeedController_SetTargetRadS(10.0f);


			HAL_TIM_Base_Start_IT(&htim2);


	for (;;)
	{
			g_data.tar_rpm = (float)ec11_get_count()*0.05 + 8.0f;
		SpeedController_SetTargetRadS(g_data.tar_rpm);
		osDelay(100);
		
		osDelay(100);
		
		

		
		

	}
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_debug_task */
/**
* @brief Function implementing the debug thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_debug_task */
void debug_task(void *argument)
{
  /* USER CODE BEGIN debug_task */
	
		const FOC_State_t *foc =
		FOC_GetState();

	osDelay(1000);
		
  /* Infinite loop */
  for(;;)
  {
		
//		osKernelLock();
//			printf("%f,%f,%f,%f,%f,%f,%f,%f\r\n",
//       SpeedController_GetTargetRadS(),
//       SpeedController_GetRawSpeedRadS(),
//				foc->id_ref,	
//				foc->iq_ref,
//				foc->i_dq.d,
//				foc->i_dq.q,
//				
//				Motor_GetElectricalAngle(),
//				Motor_GetMechanicalAngle()	
//		
//		);
//		osKernelUnlock();
//        osDelay(10);   
				

		qdebug_process();
		osDelay(1);  
		
  }
  /* USER CODE END debug_task */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

