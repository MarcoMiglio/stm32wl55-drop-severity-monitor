/*
 * serialTask.h
 *
 *  Created on: 11 ago 2026
 *      Author: marcomiglio
 */

#ifndef INC_SERCLI_SERIALTASK_H_
#define INC_SERCLI_SERIALTASK_H_


#include "string.h"
#include "stdbool.h"
#include "stdint.h"
//#include "stdio.h"
#include "stm32_adv_trace.h"
#include "cmsis_os2.h"        /* Support for FreeRTOS */
#include "app_fatfs.h"        /* Support for FatFS*/
#include "sd_service.h"       /* Support for SD Hardware */
#include "imu_calib.h"        /* Support for IMU calib routines */
#include "stm32_systime.h"    /* Support for time sync*/

#include "usart.h"

/*-----------------------------------------------------------------------*/
/* Constants                                                             */
/*-----------------------------------------------------------------------*/

/* Synchronization bytes between python & ST side */
#define SERIAL_SOF_1          0xAA
#define SERIAL_SOF_2          0x55
#define SERIAL_RESPONSE_BIT   0x80

/* SD INTERFACE CONSTANTS */

/* Serial Stream params during file read */
#define SERIAL_STREAM_READY   0xA5
#define SERIAL_STREAM_DONE    0x5A

#define SERIAL_DEFAULT_BAUD   115200U
#define SERIAL_STREAM_BAUD    941176U

/* Handle local copy of existing files in the SD memory */
#define MAX_FILES 3
#define MAX_FILENAME_LEN 13

#define CLI_SD_LIST_NOT_READY  255  // User didn't trigger sd file listing yet
#define SD_SER_CLI_BUFF_SIZE   256  // Max buff size compatible with serial application log

/* IMU CALIBRATION INTERFACE CONSTANTS */
#define IMU_CAL_FIFO_CHUNKS    5

#define MAG_CAL_RESULT_FLOATS   12U
#define MAG_CAL_RESULT_SIZE     (MAG_CAL_RESULT_FLOATS * sizeof(float))


/*-----------------------------------------------------------------------*/
/* variables and Handlers                                                */
/*-----------------------------------------------------------------------*/

/* Serial CMDs parser */
typedef enum {
  RX_WAIT_SOF1,
  RX_WAIT_SOF2,
  RX_WAIT_CMD,
  RX_WAIT_LEN,
  RX_WAIT_PAYLOAD,
  RX_WAIT_CRC
} serial_rx_state_t;

typedef struct {
  uint8_t cmd;
  uint8_t len;
  uint8_t payload[128];

} serial_frame_t;


/* Interface commands with python serial handler */
typedef enum {

  /* START COMMAND */
  CMD_START_LOGGING = 0x03,

  /* SD */
  CMD_SD_ENTER  = 0x10,
  CMD_SD_LIST   = 0x11,
  CMD_SD_DELETE = 0x12,
  CMD_SD_READ   = 0x13,
  CMD_SD_EXIT   = 0x14,

  /* IMU Calibration */
  CMD_IMU_CAL_ENTER    = 0x20,
  CMD_IMU_CAL_CAPTURE  = 0x21,
  CMD_IMU_CAL_RESULT   = 0x22,
  CMD_IMU_CAL_EXIT     = 0x23,

  /* MAGNETOMETER Calibration */
  CMD_IMU_MAG_CAPTURE  = 0x24,
  CMD_IMU_MAG_RESULT   = 0x25,

} serial_cmd_t;

/* Track IMU calibration axis */
typedef enum {
    IMU_CAL_AXIS_X = 0x00,
    IMU_CAL_AXIS_Y = 0x01,
    IMU_CAL_AXIS_Z = 0x02,
    IMU_CAL_MAG    = 0x03,

} imu_cal_axis_t;

/* Serial status shared with python's interface */
typedef enum {
  SER_OK                = 0x00,
  SER_ERR_GENERIC       = 0x01,
  SER_ERR_BUSY          = 0x02,
  SER_ERR_INVALID_STATE = 0x03,
  SER_ERR_INVALID_PARAM = 0x04,
  SER_ERR_FATFS         = 0x05,
  SER_ERR_INVALID_CMD   = 0x06,
} serial_status_t;

/*
 * OS variables to interact with free Rtos
 */
typedef struct {
    osThreadId_t        serialCliTaskHandle;
    osThreadId_t        loraTaskHandle;       // Ser CLI shares serial with LoRa -> Block LoRa messaging while using serial
    osThreadId_t        imuTaskHandle;        // Handle calibration process
    osThreadId_t        processTaskHandle;    // Ser CLI blocks processing task (avoid sharing imu raw data buffers)
    osMutexId_t         sdMutex;
    osMessageQueueId_t  serQueue;
    osMessageQueueId_t  sdQueue;
    osMessageQueueId_t  imuQueue;
    osTimerId_t         startLoggingTimerHandle;
} CliContext_t;



/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

void UART_RxCpltCallback_Handler(uint8_t *rxChar, uint16_t size, uint8_t error);

uint8_t init_SerialCLI(CliContext_t *init_data);
bool Serial_ParseByte(uint8_t byte, serial_frame_t *frame);
void Serial_SendResponse(uint8_t cmd, serial_status_t status);
serial_status_t Serial_HandleCommand(uint8_t cmd, const uint8_t *payload, uint16_t payload_len);

#endif /* INC_SERCLI_SERIALTASK_H_ */
