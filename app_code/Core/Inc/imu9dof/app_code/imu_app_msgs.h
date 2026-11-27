/*
 * imu_app_msgs.h
 *
 *  Created on: 19 mag 2026
 *      Author: marcomiglio
 */

#ifndef INC_IMU9DOF_APP_CODE_IMU_APP_MSGS_H_
#define INC_IMU9DOF_APP_CODE_IMU_APP_MSGS_H_

#include "stdint.h"
#include "cmsis_os2.h"


/*-------------------------------------------*/
/* SER CLI Thread FLAGS                      */
/*-------------------------------------------*/

/* Define flags to wake client serial task */
#define SER_THREAD_FLAG_UI            (1U << 0)    // Interrupt on serial
#define SER_THREAD_FLAG_IMU_STOP_DONE (1U << 1)    // IMU suspend request correctly processed

/*-------------------------------------------*/
/* Msg queue between IMU -> Processing tasks */
/*-------------------------------------------*/

/* TAG to identify RTC timestamp within IMU FIFO PKTs */
#define IMU_MARKER_TAG_RTC  (0x1Fu)

/* Flags for waking IMU Thread */
#define IMU_THREAD_FLAG_INT 			 (1U << 0)
#define IMU_THREAD_FLAG_TILT_TIM 	 (1U << 1)
#define IMU_THREAD_FLAG_GY_TIM		 (1U << 2)

#define IMU_THREAD_FLAG_CAL 			 (1U << 3)
#define IMU_THREAD_FLAG_CAL_START  (1U << 4)
#define IMU_THREAD_FLAG_CAL_STOP   (1U << 5)
#define IMU_THREAD_FLAGS_CALIB_MSK (IMU_THREAD_FLAG_CAL | IMU_THREAD_FLAG_CAL_START | IMU_THREAD_FLAG_CAL_STOP) // detect if any calib is set

#define IMU_THREAD_FLAG_START_LOGGING (1U << 6)

#define IMU_THREAD_FLAG_STOP_LOGGING  (1U << 7) // When received, IMU will stop working at next rest condition


/*
 * Identify IMU msg type.
 * This queue is used for both processing task (while normal application is running)
 * and calibration routine (share raw data with serial task)
 */
typedef enum {
  IMU_EVT_START,
  IMU_EVT_STOP,
  IMU_FIFO_RAW_DATA_RDY,
  IMU_OP_CALIB_PARAMS,
  IMU_CALIB_DATA_RDY,
  IMU_FORCE_SAVE_RESULTS,
  // RFU...
} imu_opcode_t;

// Used to pass data from IMU task -> Processing task
typedef struct {
  imu_opcode_t op_code;
  uint8_t* raw_buffer_ptr;
  uint32_t raw_bytes;
  uint32_t     batch_seq;         // TODO remove here (debug)
  uint32_t     tick_pp_buff;      // TODO remove here (debug)
  uint32_t     rtc_s;          // TODO remove here (debug)
} imu_raw_msg_t;

/*---------------------------------*/
/* Msg queue to talk with SD task  */
/*---------------------------------*/

// Identify msg type on SD queue
typedef enum {
    SD_CMD_WRITE_RAW,
    SD_CMD_WRITE_RES,
    SD_CMD_READ,
    // RFU...
} sd_opcode_t;

typedef struct {
  sd_opcode_t  op_code;
  uint8_t*     buffer_ptr;
  uint32_t*    bytes_len;
  uint32_t     bytes_len_write;
  uint16_t     max_bytes_len;
  uint32_t     batch_seq;          // TODO remove here (debug)
  uint32_t     process_time;       // TODO remove here (debug)
  uint32_t     tick_pp_buff;       // TODO remove here (debug)
  uint32_t     rtc_s;          // TODO remove here (debug)

  osThreadId_t caller_id;
  uint8_t      wkup_flag;
} sd_raw_msg_t;


/*---------------------------------*/
/* Thread Flags for USR LORA TASK  */
/*---------------------------------*/

#define LORA_DAILY_WKUP_THD_FLAG (1U << 0)
#define LORA_PING_ACK_THD_FLAG   (1U << 1)
#define LORA_SD_READ_DONE        (1U << 2)


#endif /* INC_IMU9DOF_APP_CODE_IMU_APP_MSGS_H_ */
