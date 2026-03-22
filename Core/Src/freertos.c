/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "./usart/yuanzi_usart.h"
#include "semphr.h"
#include "string.h"
#include <stdlib.h>   // strtof
#include <ctype.h>    // isdigit
#include <stdint.h>
#include "ESP8266.h"
#include "./delay/delay.h"
#include "motion_mode.h"
#include "motion_ai.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
extern volatile uint8_t  g_fused_row_ready;
extern volatile uint64_t g_fused_ts_us;
extern volatile float    g_fused_upper_yaw;
extern volatile float    g_fused_upper_pitch;
extern volatile float    g_fused_upper_roll;
extern volatile float    g_fused_fore_yaw;
extern volatile float    g_fused_fore_pitch;
extern volatile float    g_fused_fore_roll;
extern volatile uint32_t g_fused_seq_u;
extern volatile uint32_t g_fused_seq_f;
extern volatile uint32_t g_fused_lost_u;
extern volatile uint32_t g_fused_lost_f;
extern volatile uint32_t g_align_fail_count;
extern volatile uint8_t  g_motion_ai_restart_req;
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */
extern TIM_HandleTypeDef htim2;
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
/* Definitions for Task1 */
osThreadId_t Task1Handle;
const osThreadAttr_t Task1_attributes = {
  .name = "Task1",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for Task2 */
osThreadId_t Task2Handle;
const osThreadAttr_t Task2_attributes = {
  .name = "Task2",
  .stack_size = 256 * 4,
  .priority = (osPriority_t) osPriorityLow,
};
/* Definitions for myQueue01 */
osMessageQueueId_t myQueue01Handle;
const osMessageQueueAttr_t myQueue01_attributes = {
  .name = "myQueue01"
};
/* Definitions for myBinarySem01 */
osSemaphoreId_t myBinarySem01Handle;
const osSemaphoreAttr_t myBinarySem01_attributes = {
  .name = "myBinarySem01"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

QueueHandle_t Semaphore;
static uint8_t task1_consume_ai_restart_request(void);
static uint8_t task1_try_take_fused_frame(motion_fused_frame_t *frame);
static void task1_process_fused_frame(const motion_fused_frame_t *frame);
static void task1_output_capture_csv(const motion_fused_frame_t *frame);
static void task1_output_recognition_csv(
  const motion_fused_frame_t *frame,
  const motion_ai_result_t *result);

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void StartTask1(void *argument);
void StartTask2(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

    Semaphore = xSemaphoreCreateBinary();
    
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of myBinarySem01 */
  myBinarySem01Handle = osSemaphoreNew(1, 1, &myBinarySem01_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of myQueue01 */
  myQueue01Handle = osMessageQueueNew (16, sizeof(uint16_t), &myQueue01_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of Task1 */
  Task1Handle = osThreadNew(StartTask1, NULL, &Task1_attributes);

  /* creation of Task2 */
  Task2Handle = osThreadNew(StartTask2, NULL, &Task2_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
HAL_TIM_Base_Start_IT(&htim2);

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
  for(;;)
  {
    
    osDelay(1);
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_StartTask1 */
/**
* @brief Function implementing the Task1 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask1 */
void StartTask1(void *argument)
{
  /* USER CODE BEGIN StartTask1 */
  MotionAi_Init();
  /* Infinite loop */
  for(;;)
  {
    motion_fused_frame_t fused_frame;

    if (task1_consume_ai_restart_request())
    {
      MotionAi_Reset();
      continue;
    }

    if (task1_try_take_fused_frame(&fused_frame))
    {
      task1_process_fused_frame(&fused_frame);
    }

    osDelay(10);
  }
  /* USER CODE END StartTask1 */
}

/* USER CODE BEGIN Header_StartTask2 */
/**
* @brief Function implementing the Task2 thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_StartTask2 */
void StartTask2(void *argument)
{
  /* USER CODE BEGIN StartTask2 */
  uint8_t onenet_started = 0U;
  /* Infinite loop */
  for(;;)
  {
//      printf("TEST剩余栈：%d\r\n",(int)uxTaskGetStackHighWaterMark(NULL));
      if (onenet_started == 0U)
      {
        osDelay(500);
        OneNET_RunMinimalImageFlow();
        onenet_started = 1U;
      }
      osDelay(1000);
  }
  /* USER CODE END StartTask2 */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

static uint8_t task1_consume_ai_restart_request(void)
{
  uint8_t requested = 0U;

  taskENTER_CRITICAL();
  if (g_motion_ai_restart_req != 0U)
  {
    g_motion_ai_restart_req = 0U;
    g_fused_row_ready = 0U;
    requested = 1U;
  }
  taskEXIT_CRITICAL();

  return requested;
}

static uint8_t task1_try_take_fused_frame(motion_fused_frame_t *frame)
{
  uint8_t has_row = 0U;

  if (frame == NULL)
  {
    return 0U;
  }

  taskENTER_CRITICAL();
  if (g_fused_row_ready)
  {
    frame->ts_us = g_fused_ts_us;
    frame->upper_yaw = g_fused_upper_yaw;
    frame->upper_pitch = g_fused_upper_pitch;
    frame->upper_roll = g_fused_upper_roll;
    frame->fore_yaw = g_fused_fore_yaw;
    frame->fore_pitch = g_fused_fore_pitch;
    frame->fore_roll = g_fused_fore_roll;
    frame->seq_u = g_fused_seq_u;
    frame->seq_f = g_fused_seq_f;
    frame->lost_u = g_fused_lost_u;
    frame->lost_f = g_fused_lost_f;
    frame->align_fail_count = g_align_fail_count;
    g_fused_row_ready = 0U;
    has_row = 1U;
  }
  taskEXIT_CRITICAL();

  return has_row;
}

static void task1_process_fused_frame(const motion_fused_frame_t *frame)
{
  const motion_ai_result_t *result;

  switch (MOTION_RUN_MODE_SELECT)
  {
    case MOTION_RUN_MODE_CAPTURE:
      task1_output_capture_csv(frame);
      break;

    case MOTION_RUN_MODE_RECOGNITION:
      result = MotionAi_ProcessFusedFrame(frame);
      task1_output_recognition_csv(frame, result);
      break;

    default:
      task1_output_capture_csv(frame);
      break;
  }
}

static void task1_output_capture_csv(const motion_fused_frame_t *frame)
{
  static uint8_t header_printed = 0U;

  if (frame == NULL)
  {
    return;
  }

  if (!header_printed)
  {
    printf("ts_ms,upper_yaw,upper_pitch,upper_roll,fore_yaw,fore_pitch,fore_roll,seq_u,seq_f,lost_u,lost_f,align_fail_count\r\n");
    header_printed = 1U;
  }

  printf("%llu,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%lu,%lu,%lu,%lu,%lu\r\n",
         (unsigned long long)(frame->ts_us / 1000ULL),
         frame->upper_yaw,
         frame->upper_pitch,
         frame->upper_roll,
         frame->fore_yaw,
         frame->fore_pitch,
         frame->fore_roll,
         (unsigned long)frame->seq_u,
         (unsigned long)frame->seq_f,
         (unsigned long)frame->lost_u,
         (unsigned long)frame->lost_f,
         (unsigned long)frame->align_fail_count);
}

static void task1_output_recognition_csv(
  const motion_fused_frame_t *frame,
  const motion_ai_result_t *result)
{
  static uint8_t header_printed = 0U;
  static uint8_t done_reported = 0U;

  if ((frame == NULL) || (result == NULL))
  {
    return;
  }

  if (result->test_done == 0U)
  {
    done_reported = 0U;
  }
  else if (done_reported != 0U)
  {
    return;
  }

  if (!header_printed)
  {
    printf("ts_ms,ai_state,infer_count,smooth_ready,test_done,motion_energy,latest_label,latest_prob,top1_label,top1_prob_avg,final_label,abnormal_flag,align_fail_total,align_fail_delta,p_rest,p_elbow_flex,p_front_raise,p_side_raise,p_shoulder_raise\r\n");
    header_printed = 1U;
  }

  printf("%llu,%s,%u,%u,%u,%.4f,%s,%.4f,%s,%.4f,%s,%u,%lu,%lu,%.4f,%.4f,%.4f,%.4f,%.4f\r\n",
         (unsigned long long)(frame->ts_us / 1000ULL),
         MotionAi_StateName(result->ai_state),
         (unsigned int)result->infer_count,
         (unsigned int)result->smooth_ready,
         (unsigned int)result->test_done,
         result->motion_energy,
         MotionAi_LabelName(result->latest_label),
         result->latest_prob,
         MotionAi_LabelName(result->top1_label),
         result->top1_prob_avg,
         MotionAi_LabelName(result->final_label),
         (unsigned int)result->abnormal_flag,
         (unsigned long)result->align_fail_total,
         (unsigned long)result->align_fail_delta,
         result->probs[0],
         result->probs[1],
         result->probs[2],
         result->probs[3],
         result->probs[4]);

  if (result->test_done != 0U)
  {
    printf("TEST_DONE,stable_label=%s,stable_prob=%.4f,latest_label=%s,latest_prob=%.4f,abnormal_flag=%u\r\n",
           MotionAi_LabelName(result->final_label),
           result->top1_prob_avg,
           MotionAi_LabelName(result->latest_label),
           result->latest_prob,
           (unsigned int)result->abnormal_flag);
    done_reported = 1U;
  }
}

/* USER CODE END Application */

