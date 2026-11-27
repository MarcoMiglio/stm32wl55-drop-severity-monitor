/*
 * usr_lora_app.h
 *
 *  Created on: 20 mag 2026
 *      Author: marcomiglio
 */

#ifndef INC_USR_LORA_USR_LORA_APP_H_
#define INC_USR_LORA_USR_LORA_APP_H_


#include "cmsis_os2.h"
#include "imu_app_msgs.h"
#include "stdbool.h"
#include "lora_app.h"
#include "stm32_timer.h"
#include "stm32_systime.h"
#include "stdlib.h"
#include "sd_service.h"
#include "main.h"


/* Local settings */
#define LORA_FSM_PING_DUTY_CYCLE_MS 10000
#define LORA_FSM_TX_DUTY_CYCLE_MS   1000
#define LORA_FSM_PING_ATTEMPTS      10
#define LORA_SD_READ_BUFF_SIZE      SD_READ_BUFF_SIZE
#define LORA_SD_TX_BUFF_SIZE        51

/* CONSTANTS */
#define SECONDS_PER_DAY 86400

/*-----------------------------------------------------------------*/
/* variables and Handlers                                          */
/*-----------------------------------------------------------------*/


/*
 * TODO
 */
typedef struct {
  osThreadId_t        task_handle;   // USR LoRa task handler
  osThreadId_t        lora_LL_task;  // USR LoRa task handler

  osMessageQueueId_t  sd_queue_id;   // Queue to interact with SD task
} lora_OS_Context_t;


/*
 * State machine
 */
typedef enum {
  FSM_STATE_IDLE,
  FSM_STATE_SEND_PING,
  FSM_STATE_WAIT_PING,
  FSM_STATE_CHECK_DATA,
  FSM_STATE_STREAM_DATA
} AppState_t;


/*-----------------------------------------------------------------*/
/* Public Functions                                                */
/*-----------------------------------------------------------------*/

uint8_t initLoraHandler(lora_OS_Context_t lora_init_t);
uint8_t handleLoRaTask();



#endif /* INC_USR_LORA_USR_LORA_APP_H_ */
