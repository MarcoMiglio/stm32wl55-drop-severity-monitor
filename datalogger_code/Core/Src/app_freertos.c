/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : app_freertos.c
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
#include "cmsis_os2.h"
#include "FreeRTOS.h"

#include "app_lorawan.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stm32_timer.h"
#include "sys_app.h"
#include "stdio.h"
#include "imu_app.h"
#include "sd_app.h"
#include "imu_process.h"
#include "usr_lora_app.h"
#include "serialTask.h"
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
  .priority = (osPriority_t) osPriorityLow2,
  .stack_size = 256 * 4
};
/* Definitions for test_sdTask */
osThreadId_t test_sdTaskHandle;
const osThreadAttr_t test_sdTask_attributes = {
  .name = "test_sdTask",
  .priority = (osPriority_t) osPriorityLow4,
  .stack_size = 256 * 4
};
/* Definitions for test_imuTask */
osThreadId_t test_imuTaskHandle;
const osThreadAttr_t test_imuTask_attributes = {
  .name = "test_imuTask",
  .priority = (osPriority_t) osPriorityBelowNormal,
  .stack_size = 256 * 4
};
/* Definitions for serialCliTask */
osThreadId_t serialCliTaskHandle;
const osThreadAttr_t serialCliTask_attributes = {
  .name = "serialCliTask",
  .priority = (osPriority_t) osPriorityLow,
  .stack_size = 256 * 4
};
/* Definitions for processImuTask */
osThreadId_t processImuTaskHandle;
const osThreadAttr_t processImuTask_attributes = {
  .name = "processImuTask",
  .priority = (osPriority_t) osPriorityLow6,
  .stack_size = 512 * 4
};
/* Definitions for serCliQueue */
osMessageQueueId_t serCliQueueHandle;
const osMessageQueueAttr_t serCliQueue_attributes = {
  .name = "serCliQueue"
};
/* Definitions for sdWriteQueue */
osMessageQueueId_t sdWriteQueueHandle;
const osMessageQueueAttr_t sdWriteQueue_attributes = {
  .name = "sdWriteQueue"
};
/* Definitions for processingImuQueue */
osMessageQueueId_t processingImuQueueHandle;
const osMessageQueueAttr_t processingImuQueue_attributes = {
  .name = "processingImuQueue"
};
/* Definitions for imu_tilt_timer */
osTimerId_t imu_tilt_timerHandle;
const osTimerAttr_t imu_tilt_timer_attributes = {
  .name = "imu_tilt_timer"
};
/* Definitions for imu_gyr_timer */
osTimerId_t imu_gyr_timerHandle;
const osTimerAttr_t imu_gyr_timer_attributes = {
  .name = "imu_gyr_timer"
};
/* Definitions for startLoggingTimerHandle */
osTimerId_t startLoggingTimerHandleHandle;
const osTimerAttr_t startLoggingTimerHandle_attributes = {
  .name = "startLoggingTimerHandle"
};
/* Definitions for sdMutex */
osMutexId_t sdMutexHandle;
const osMutexAttr_t sdMutex_attributes = {
  .name = "sdMutex"
};
/* Definitions for fatfs_data_xfer */
osSemaphoreId_t fatfs_data_xferHandle;
const osSemaphoreAttr_t fatfs_data_xfer_attributes = {
  .name = "fatfs_data_xfer"
};
/* Definitions for imu_data_xfer */
osSemaphoreId_t imu_data_xferHandle;
const osSemaphoreAttr_t imu_data_xfer_attributes = {
  .name = "imu_data_xfer"
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */
extern void MX_SPI2_Init();
extern void MX_SPI1_Init();

extern SPI_HandleTypeDef SD_SPI_HANDLE;

extern osThreadId_t Thd_LoraSendProcessId;  // Access Lora thread in lora_app

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);
void Start_sdTask(void *argument);
void Start_imuTask(void *argument);
void Start_CliTask(void *argument);
void ProcessigIMU_Entry(void *argument);
void imu_tilt_timer_callback(void *argument);
void imu_gyr_timer_callback(void *argument);
void StartLoggingTimerCallback(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/* USER CODE BEGIN VPORT_SUPPORT_TICKS_AND_SLEEP */
__weak void vPortSuppressTicksAndSleep( TickType_t xExpectedIdleTime )
{
  // Generated when configUSE_TICKLESS_IDLE == 2.
  // Function called in tasks.c (in portTASK_FUNCTION).
  // TO BE COMPLETED or TO BE REPLACED by a user one, overriding that weak one.
}
/* USER CODE END VPORT_SUPPORT_TICKS_AND_SLEEP */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */

  /* USER CODE END Init */
  /* Create the mutex(es) */
  /* creation of sdMutex */
  sdMutexHandle = osMutexNew(&sdMutex_attributes);

  /* USER CODE BEGIN RTOS_MUTEX */
	/* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* Create the semaphores(s) */
  /* creation of fatfs_data_xfer */
  fatfs_data_xferHandle = osSemaphoreNew(1, 0, &fatfs_data_xfer_attributes);

  /* creation of imu_data_xfer */
  imu_data_xferHandle = osSemaphoreNew(1, 0, &imu_data_xfer_attributes);

  /* USER CODE BEGIN RTOS_SEMAPHORES */
	/* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */

  /* Create the timer(s) */
  /* creation of imu_tilt_timer */
  imu_tilt_timerHandle = osTimerNew(imu_tilt_timer_callback, osTimerOnce, NULL, &imu_tilt_timer_attributes);

  /* creation of imu_gyr_timer */
  imu_gyr_timerHandle = osTimerNew(imu_gyr_timer_callback, osTimerOnce, NULL, &imu_gyr_timer_attributes);

  /* creation of startLoggingTimerHandle */
  startLoggingTimerHandleHandle = osTimerNew(StartLoggingTimerCallback, osTimerOnce, NULL, &startLoggingTimerHandle_attributes);

  /* USER CODE BEGIN RTOS_TIMERS */
	/* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* Create the queue(s) */
  /* creation of serCliQueue */
  serCliQueueHandle = osMessageQueueNew (128, sizeof(uint8_t), &serCliQueue_attributes);

  /* creation of sdWriteQueue */
  sdWriteQueueHandle = osMessageQueueNew (8, sizeof(sd_raw_msg_t), &sdWriteQueue_attributes);

  /* creation of processingImuQueue */
  processingImuQueueHandle = osMessageQueueNew (8, sizeof(imu_raw_msg_t), &processingImuQueue_attributes);

  /* USER CODE BEGIN RTOS_QUEUES */
	/* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* creation of test_sdTask */
  test_sdTaskHandle = osThreadNew(Start_sdTask, NULL, &test_sdTask_attributes);

  /* creation of test_imuTask */
  test_imuTaskHandle = osThreadNew(Start_imuTask, NULL, &test_imuTask_attributes);

  /* creation of serialCliTask */
  serialCliTaskHandle = osThreadNew(Start_CliTask, NULL, &serialCliTask_attributes);

  /* creation of processImuTask */
  processImuTaskHandle = osThreadNew(ProcessigIMU_Entry, NULL, &processImuTask_attributes);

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
  /* init code for LoRaWAN */
  MX_LoRaWAN_Init();
  /* USER CODE BEGIN StartDefaultTask */

#if DEBUGGER_ENABLED
  HAL_DBGMCU_EnableDBGStopMode(); // Enable debugging in low power modes
  __HAL_DBGMCU_FREEZE_LPTIM1();   // STOP LPTIM CLK while debugging
  __HAL_DBGMCU_FREEZE_RTC();      // STOP RTC CLK while debugging
#endif

  /*
   * Needed to prevent entering sleep mode while programming:
   * Error: "Timeout while programming..."
   */
  HAL_Delay(1000);

  /* Init USR LoRaWAN APP */
  lora_OS_Context_t lora_init_t = {
      .lora_LL_task = Thd_LoraSendProcessId,
      .task_handle  = defaultTaskHandle,
      .sd_queue_id  = sdWriteQueueHandle
  };
  initLoraHandler(lora_init_t);

  /* Infinite loop */
  for(;;)
  {
    handleLoRaTask();
  }
  /* USER CODE END StartDefaultTask */
}

/* USER CODE BEGIN Header_Start_sdTask */
/**
* @brief Function implementing the test_sdTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_sdTask */
void Start_sdTask(void *argument)
{
  /* USER CODE BEGIN Start_sdTask */
  uint8_t res = 0x00;
  sd_raw_msg_t sd_data_p = {0};
  size_t heapLeft = 0, minHeap = 0xFFFFFFFF;
  size_t sd_stackMonitor = 0xFFFFFFFF;

  sdInit(sdMutexHandle);

  /* Avoid supplying SD card through protection diodes */
	if(HAL_SPI_DeInit(&SD_SPI_HANDLE) != HAL_OK) while(1);
	HAL_GPIO_WritePin(SD_SPI_CS_GPIO_Port, SD_SPI_CS_Pin, GPIO_PIN_RESET);

  /* Infinite loop */
  for(;;)
  {
    res = 0x00;

    /* Wait for data evt */
  	osMessageQueueGet(sdWriteQueueHandle, &sd_data_p, NULL, osWaitForever);
    heapLeft = xPortGetMinimumEverFreeHeapSize();
    if (heapLeft < minHeap) {
      minHeap = heapLeft;
    }

    size_t minStack = uxTaskGetStackHighWaterMark(NULL);
    if (minStack < sd_stackMonitor){
      sd_stackMonitor = minStack;
      if(minStack*4 < 100){
        while(1){

        }
      }
    }

  	/* Hanlde tasks for SD */
  	res |= sdTaskHandle(sd_data_p);

  	/* Notify other tasks if needed */
  	if ((sd_data_p.op_code == SD_CMD_READ) && (res == 0x00)){
  	  osThreadFlagsSet(sd_data_p.caller_id, sd_data_p.wkup_flag);
  	}

  }
  /* USER CODE END Start_sdTask */
}

/* USER CODE BEGIN Header_Start_imuTask */
/**
* @brief Function implementing the test_imuTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_imuTask */
void Start_imuTask(void *argument)
{
  /* USER CODE BEGIN Start_imuTask */
	uint8_t stat = 0;
	uint32_t r_flags = 0;
	size_t imu_stackMonitor = 0xFFFFFFFF;

	/* Initialize sensors */
	IMU_Os_Context_t imu_ctx = {
	    .ser_task_handle = serialCliTaskHandle,
	    .task_handle     = test_imuTaskHandle,
	    .task_timer      = imu_tilt_timerHandle,
			.gyr_off_timer   = imu_gyr_timerHandle,
	    .dma_sem         = imu_data_xferHandle,
	    .fifo_queue      = processingImuQueueHandle,

	    .rtc_callback = imu_log_rtc,
			.gyr_stop_callback = IMU_Processing_GyroNormDps
	};

	/* Store calibration data to share with other tasks */
	static ImuCalibParams_t imu_calib = {0};

	/* If requested wait for USR input before stsarting */
	if (IMU_LOG_WAIT_FOR_SERIAL_TRIGGER) {
	  BUS_IF_SPI_Release(&hspi1);

	  while(!(r_flags & IMU_THREAD_FLAG_START_LOGGING))
	  {
	  	r_flags = osThreadFlagsWait(
	  				IMU_THREAD_FLAG_START_LOGGING | IMU_THREAD_FLAG_STOP_LOGGING,
						osFlagsWaitAny,
						osWaitForever
					);

	  	/* IMU ALready IDLE -> notify SD task */
	  	if (r_flags & IMU_THREAD_FLAG_STOP_LOGGING)
	  	{
	  		osThreadFlagsSet(serialCliTaskHandle, SER_THREAD_FLAG_IMU_STOP_DONE);
	  	}
	  }

	  /* Initialization CMD received -> Startup IMU sensor */
	  BUS_IF_SPI_Acquire();
	}

	stat = IMU_Init(imu_ctx, &imu_calib);
	if (stat != 0) while(1);

	/* Reset SPI interface for proper reinitialization after stop mode */
	BUS_IF_SPI_Release(&hspi1);

	/* Before starting notify processing task with calibration parameters */
	imu_raw_msg_t imu_queue_msg = {
    .op_code = IMU_OP_CALIB_PARAMS,
    .raw_buffer_ptr = (uint8_t*) &imu_calib,
    .raw_bytes = sizeof(ImuCalibParams_t)
  };
	osMessageQueuePut(processingImuQueueHandle, &imu_queue_msg, 0U, osWaitForever);

  /* Infinite loop */
  for(;;)
  {
  	r_flags = osThreadFlagsWait(
								IMU_THREAD_FLAG_INT | IMU_THREAD_FLAG_TILT_TIM | IMU_THREAD_FLAG_GY_TIM |
								IMU_THREAD_FLAG_CAL | IMU_THREAD_FLAG_CAL_START | IMU_THREAD_FLAG_CAL_STOP | IMU_THREAD_FLAG_STOP_LOGGING,
								osFlagsWaitAny,
								osWaitForever
							);

  	/* SPI in use -> Prevent STOP modes while DMA running */
  	BUS_IF_SPI_Acquire();

		/* Do all the job here... */
		stat = IMU_handle_Evt(r_flags);
		if (stat != 0) {
		  while(1);
		  // RFU... Error occurred, do something
		}

		/* memory monitor */
		size_t minStack = uxTaskGetStackHighWaterMark(NULL);
    if (minStack < imu_stackMonitor){
      imu_stackMonitor = minStack;
      if(minStack*4 < 100){
        while(1){

        }
      }
    }

		/* SPI JOB done, sleep enabled again */
		BUS_IF_SPI_Release(&hspi1);
  }
  /* USER CODE END Start_imuTask */
}

/* USER CODE BEGIN Header_Start_CliTask */
/**
* @brief Function implementing the serialCliTask thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_Start_CliTask */
void Start_CliTask(void *argument)
{
  /* USER CODE BEGIN Start_CliTask */
	uint32_t r_flags;

	uint8_t rx_byte;
  static serial_frame_t rx_frame;

	/* Initialize serial client task */
	static CliContext_t serCli_init_data = {0};
	serCli_init_data.sdMutex = sdMutexHandle;
	serCli_init_data.loraTaskHandle = defaultTaskHandle;         							// Ser CLI blocks LoRa task to avoid conflicts in usart serial
	serCli_init_data.imuTaskHandle  = test_imuTaskHandle;        							// ser CLI shared cmds with IMU for calibration
	serCli_init_data.processTaskHandle = processImuTaskHandle;   							// Ser CLI blocks Process task to avoid conflicts in IMU raw data buffs
	serCli_init_data.serialCliTaskHandle = serialCliTaskHandle;
	serCli_init_data.serQueue = serCliQueueHandle;
	serCli_init_data.sdQueue  = sdWriteQueueHandle;
	serCli_init_data.imuQueue = processingImuQueueHandle;        							// IMU queue for RAW data XFER
	serCli_init_data.startLoggingTimerHandle = startLoggingTimerHandleHandle; // Start logging timer

	if(init_SerialCLI(&serCli_init_data) != 0){
		/* Err during serial initialization */
		while(1);
	}

	/* To readout the serial USART must remain active */
#if SER_CLI_ENABLED
	vUlpOnPeripheralsActive(ulpPERIPHERAL_SERIAL_CLI);
#endif

  /* Infinite loop */
  for(;;)
  {
  	/* Wait for a byte on serial port */
  	//r_flags = osThreadFlagsWait(SER_THREAD_FLAG_UI, osFlagsWaitAny, osWaitForever);
    //handleSerialCLI();

    osMessageQueueGet(
        serCliQueueHandle,
        &rx_byte,
        0U,
        osWaitForever
    );

    if (Serial_ParseByte(rx_byte, &rx_frame)){
      serial_status_t status;

      status = Serial_HandleCommand(
        rx_frame.cmd,
        rx_frame.payload,
        rx_frame.len
      );

      Serial_SendResponse(
        rx_frame.cmd,
        status
      );
    }
  }
  /* USER CODE END Start_CliTask */
}

/* USER CODE BEGIN Header_ProcessigIMU_Entry */
/**
* @brief Function implementing the process_imu_tsa thread.
* @param argument: Not used
* @retval None
*/
/* USER CODE END Header_ProcessigIMU_Entry */
void ProcessigIMU_Entry(void *argument)
{
  /* USER CODE BEGIN ProcessigIMU_Entry */
  sd_raw_msg_t  sd_data_p  = {0}; // used to talk with SD task
  imu_raw_msg_t imu_data_p = {0}; // used to gather info from IMU task

  size_t process_stackMonitor = 0xFFFFFFFF;

  ImuProcess_Os_Context_t init_process_ctxt = {
      .sd_queue = sdWriteQueueHandle,
      .imu_proc_task = processImuTaskHandle
  };

  uint8_t stat;

  init_processing_task(init_process_ctxt);

  uint16_t batch_seq = 0;

  /* Infinite loop */
  for(;;)
  {
    stat = 0x00;
    osMessageQueueGet(processingImuQueueHandle, &imu_data_p, 0U, osWaitForever);

    /* Process IMU data when available */

//    // DEBUG timer blocks from here
//    uint32_t process_time = osKernelGetTickCount();
//    stat = handle_imu_data_batch(imu_data_p);
//    process_time = osKernelGetTickCount() - process_time;

    if (stat != 0x00){
      // Err... RFU
    }

    /* Trigger SD write to log raw data */
    if (imu_data_p.op_code == IMU_FIFO_RAW_DATA_RDY) {
      sd_data_p.op_code    = SD_CMD_WRITE_RAW;
      sd_data_p.buffer_ptr = imu_data_p.raw_buffer_ptr;
      sd_data_p.bytes_len_write = imu_data_p.raw_bytes;

//      // DEBUG - SD ERR
//      sd_data_p.batch_seq = imu_data_p.batch_seq;
//      sd_data_p.process_time = process_time;
//      sd_data_p.tick_pp_buff = imu_data_p.tick_pp_buff;
//      sd_data_p.rtc_s    = imu_data_p.rtc_s;

      osMessageQueuePut(sdWriteQueueHandle, &sd_data_p, 0U, osWaitForever);
    }

    size_t minStack = uxTaskGetStackHighWaterMark(NULL);
    if (minStack < process_stackMonitor){
      process_stackMonitor = minStack;
      if(minStack*4 < 100){
        while(1){

        }
      }
    }

  }
  /* USER CODE END ProcessigIMU_Entry */
}

/* imu_tilt_timer_callback function */
void imu_tilt_timer_callback(void *argument)
{
  /* USER CODE BEGIN imu_tilt_timer_callback */
	osThreadFlagsSet(test_imuTaskHandle, IMU_THREAD_FLAG_TILT_TIM);
  /* USER CODE END imu_tilt_timer_callback */
}

/* imu_gyr_timer_callback function */
void imu_gyr_timer_callback(void *argument)
{
  /* USER CODE BEGIN imu_gyr_timer_callback */
	osThreadFlagsSet(test_imuTaskHandle, IMU_THREAD_FLAG_GY_TIM);
  /* USER CODE END imu_gyr_timer_callback */
}

/* StartLoggingTimerCallback function */
void StartLoggingTimerCallback(void *argument)
{
  /* USER CODE BEGIN StartLoggingTimerCallback */
	osThreadFlagsSet(test_imuTaskHandle, IMU_THREAD_FLAG_START_LOGGING);
  /* USER CODE END StartLoggingTimerCallback */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */
