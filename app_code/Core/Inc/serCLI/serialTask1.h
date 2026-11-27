/*
 * serialTask.h
 *
 *  Created on: 4 mag 2026
 *      Author: LabMeas
 */

#ifndef INC_SERCLI_SERIALTASK1_H_
#define INC_SERCLI_SERIALTASK1_H_

#include "string.h"
#include "stdbool.h"
#include "stdint.h"
//#include "stdio.h"
#include "stm32_adv_trace.h"
#include "cmsis_os2.h"				/* Support for FreeRTOS */
#include "app_fatfs.h"        /* Support for FatFS*/
#include "sd_service.h"       /* Support for SD Hardware */
#include "imu_calib.h"        /* Support for IMU calib routines */
#include "stm32_systime.h"    /* Support for time sync*/

#include "usart.h"


/*-----------------------------------------------------------------------*/
/* Constants                                                             */
/*-----------------------------------------------------------------------*/

/* Handle local copy of existing files in the SD memory */
#define MAX_FILES 3
#define MAX_FILENAME_LEN 13

#define CLI_SD_LIST_NOT_READY  255  // User didn't trigger sd file listing yet
#define SD_SER_CLI_BUFF_SIZE   256  // Max buff size compatible with serial application log


/*-----------------------------------------------------------------------*/
/* variables and Handlers                                                */
/*-----------------------------------------------------------------------*/

/*
 * OS variables to interact with free Rtos
 */
typedef struct {
		osThreadId_t 				serialCliTaskHandle;
		osThreadId_t        loraTaskHandle;       // Ser CLI shares serial with LoRa -> Block LoRa messaging while using serial
		osThreadId_t        imuTaskHandle;        // Handle calibration process
		osThreadId_t        processTaskHandle;    // Ser CLI blocks processing task (avoid sharing imu raw data buffers)
    osMutexId_t  				sdMutex;
    osMessageQueueId_t  serQueue;
    osMessageQueueId_t  sdQueue;
    osMessageQueueId_t  imuQueue;
} CliContext_t;



/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

void UART_RxCpltCallback_Handler(uint8_t *rxChar, uint16_t size, uint8_t error);

uint8_t init_SerialCLI(CliContext_t *init_data);
uint8_t handleSerialCLI();

#endif /* INC_SERCLI_SERIALTASK1_H_ */
