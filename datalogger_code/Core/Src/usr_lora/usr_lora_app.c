/*
 * usr_lora_app.c
 *
 *  Created on: 20 mag 2026
 *      Author: marcomiglio
 */


#include "usr_lora_app.h"


/*-----------------------------------------------------------------------*/
/* Internal handlers                                                     */
/*-----------------------------------------------------------------------*/

static osThreadId_t       lora_thd_id;      // trigger usr task
static osThreadId_t       lora_LL_thd_id;   // trigger LL HW
static osMessageQueueId_t sd_queue_id;      // queue to interface with SD tak


AppState_t lora_fsm_state;
uint8_t ping_cnt;

//static uint8_t  sd_read_buff[512];        // local storage for res buff
static uint32_t sd_read_bytes;              // actual number of bytes read from sd mem
static uint32_t sd_read_p;                  // track point up to which file was read

static uint16_t tx_idx;                     // track point up to which bytes were TX

/*-----------------------------------------------------------------------*/
/* Hardware handlers and variables                                       */
/*-----------------------------------------------------------------------*/

static UTIL_TIMER_Object_t DailyWakeupTimer;

static void OnDailyWakeupTimerEvent(void *context) {
  UTIL_TIMER_SetPeriod(&DailyWakeupTimer, SECONDS_PER_DAY*1000);
  UTIL_TIMER_Start(&DailyWakeupTimer);

  osThreadFlagsSet(lora_thd_id, LORA_DAILY_WKUP_THD_FLAG);
}


/*-----------------------------------------------------------------------*/
/* Static Function APIs                                                  */
/*-----------------------------------------------------------------------*/

static void updateLoRaFSM();
static void Set_Time_From_Compiler(void);
static void Lora_App_Start_Daily_Timer(uint8_t target_hour, uint8_t target_minute);
static void OnDailyWakeupTimerEvent(void *context);


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
uint8_t initLoraHandler(lora_OS_Context_t lora_init_t){
  uint8_t stat = 0x00;

  /* Link up os handlers */
  lora_thd_id    = lora_init_t.task_handle;
  lora_LL_thd_id = lora_init_t.lora_LL_task;
  sd_queue_id    = lora_init_t.sd_queue_id;

  sd_read_bytes = 0;
  sd_read_p = 0;

  /* start FSM*/
  lora_fsm_state = FSM_STATE_IDLE;

  /* Trigger daily timer */
  //Set_Time_From_Compiler();
  Lora_App_Start_Daily_Timer(23, 40);

  return stat;
}

/*
 * TODO
 */
uint8_t handleLoRaTask(){
  uint8_t stat = 0x00;

  updateLoRaFSM();

  return stat;
}


/*-----------------------------------------------------------------------*/
/* Static Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static void updateLoRaFSM(){
  uint32_t os_flags = 0;

  switch (lora_fsm_state) {

    /* FSM IDLE: wait for daily wkup*/
    case FSM_STATE_IDLE:

      os_flags = osThreadFlagsWait(LORA_DAILY_WKUP_THD_FLAG, osFlagsWaitAny, osWaitForever);

      /* If wakeup RX -> send PING */
      if (os_flags & LORA_DAILY_WKUP_THD_FLAG) {
        lora_fsm_state = FSM_STATE_SEND_PING;
        Lora_App_Rx_Off(false);  // ensure RX windows are ON
      }

      break;

    /* FSM sending ping for gateway accessibility */
    case FSM_STATE_SEND_PING:

      /* Setup TX buffer here */
      uint8_t dummy_buff[4] = {0xDE,0xAD,0xBE,0xEF};
      while(!Lora_App_Prepare_Payload(dummy_buff, 4, true)) {
        // wait for stack ready
        osDelay(500);
      }

      /* Flag lorawan TX */
      os_flags = osThreadFlagsSet(lora_LL_thd_id, 1);

      if (os_flags != osOK){
        // something wrong
      }

      os_flags = osThreadFlagsWait(LORA_PING_ACK_THD_FLAG, osFlagsWaitAny, LORA_FSM_PING_DUTY_CYCLE_MS);

      // TODO remove here otherwise it will always ACK!!!
      os_flags = LORA_PING_ACK_THD_FLAG;

      if (os_flags == LORA_PING_ACK_THD_FLAG) {
        /* ACK received */

        /* remove RX windows */
        Lora_App_Rx_Off(true);

        lora_fsm_state = FSM_STATE_CHECK_DATA;
        ping_cnt = 0;
        break;
      } else {
        ping_cnt++;
      }

      if (ping_cnt > LORA_FSM_PING_ATTEMPTS) {
        /* Too many attempts */
        lora_fsm_state = FSM_STATE_IDLE;
        ping_cnt = 0;
      }

      break;

    case FSM_STATE_CHECK_DATA:

      /* Check if some Results are pending in SD or RES BUFF */
      sd_read_bytes = sd_read_p;
      sd_raw_msg_t sd_read_req = {
          .op_code        = SD_CMD_READ,
          .buffer_ptr     = sd_read_buff,
          .bytes_len      = &sd_read_bytes,            // here bytes read represents start reading point in SD
          .max_bytes_len  = LORA_SD_READ_BUFF_SIZE,    // SD will attempt reading this amount if available

          .caller_id      = lora_thd_id,
          .wkup_flag      = LORA_SD_READ_DONE
      };
      osMessageQueuePut(sd_queue_id, &sd_read_req, 1U, osWaitForever);

      /* Wait for SD task response */
      osThreadFlagsWait(LORA_SD_READ_DONE, osFlagsWaitAny, osWaitForever);
      // Here bytes read represents actual number of bytes read from SD

      /* Something available in memory */
      if (sd_read_bytes > 0){
        sd_read_p += sd_read_bytes;  // Advance read pointer
        lora_fsm_state = FSM_STATE_STREAM_DATA;

        tx_idx = 0; // ensure to reset idx

      } else {
        /* Read buffer empty */
        lora_fsm_state = FSM_STATE_IDLE;
      }

      break;

    case FSM_STATE_STREAM_DATA:

      // If TX big-buff empty -> flag read operation and wait for data
      if (tx_idx >= sd_read_bytes){

        /* Last reading didn't fill buff -> (EOF) */
        if (sd_read_bytes < LORA_SD_READ_BUFF_SIZE) {
          lora_fsm_state = FSM_STATE_IDLE;
          break; // Work done...
        }

        /* Prev buff was full -> Ask SD if there's other */
        sd_read_bytes = sd_read_p;

        sd_raw_msg_t sd_read_req = {
            .op_code        = SD_CMD_READ,
            .buffer_ptr     = sd_read_buff,
            .bytes_len      = &sd_read_bytes,         // IN: offset, OUT: read bytes
            .max_bytes_len  = LORA_SD_READ_BUFF_SIZE,

            .caller_id      = lora_thd_id,
            .wkup_flag      = LORA_SD_READ_DONE
        };

        osMessageQueuePut(sd_queue_id, &sd_read_req, 1U, osWaitForever);

        /* Wait for SD response */
        osThreadFlagsWait(LORA_SD_READ_DONE, osFlagsWaitAny, osWaitForever);

        /* If no bytes are left */
        if (sd_read_bytes == 0) {
          lora_fsm_state = FSM_STATE_IDLE;  // Work done...
        } else {
          /* Bytes present -> start new TX cycle */
          tx_idx = 0;
        }

      } else {

        /* Setup TX buffer here */
        uint16_t bytes_left_to_tx = sd_read_bytes - tx_idx;
        uint8_t curr_tx_buff_len = (bytes_left_to_tx >= LORA_SD_TX_BUFF_SIZE) ? LORA_SD_TX_BUFF_SIZE : (uint8_t)bytes_left_to_tx;
        while(!Lora_App_Prepare_Payload(&sd_read_buff[tx_idx], curr_tx_buff_len, false)) {
          // wait for stack ready
          osDelay(500);
        }

        /* Flag lorawan TX */
        os_flags = osThreadFlagsSet(lora_LL_thd_id, 1);

        /* Update TX idx */
        tx_idx += curr_tx_buff_len;

      }

      /* Wait for next TX tine slot */
      osDelay(LORA_FSM_TX_DUTY_CYCLE_MS);

      break;

    default:
      break;
  }
}


/*
 * TODO
 */
static void Set_Time_From_Compiler(void){
    /* Get curr time from compiler */
    const char *time_str = __TIME__; // "HH:MM:SS"

    uint32_t hh = atoi(time_str);
    uint32_t mm = atoi(time_str + 3);
    uint32_t ss = atoi(time_str + 6);

    /* Common ref = midnight of prev day -> DAY0 s*/
    uint32_t seconds_from_midnight = (hh * 3600) + (mm * 60) + ss;

    /* Update RTC calendar with current timing */
    SysTime_t init_time = {
        .Seconds = seconds_from_midnight,
        .SubSeconds = 0
    };

    SysTimeSet(init_time);
}


/*
 * TODO
 */
static void Lora_App_Start_Daily_Timer(uint8_t target_hour, uint8_t target_minute){

  /* Get current time in seconds */
  SysTime_t curr_time = SysTimeGet();
  uint32_t  curr_sec  = curr_time.Seconds % SECONDS_PER_DAY;

  /* define next target window */
  uint32_t sec_target = (target_hour * 3600) + (target_minute * 60);

  uint32_t sec_left;

  if (sec_target > curr_sec) {
    /* Target will be today*/
    sec_left = sec_target - curr_sec;
  } else {
      /* Target is tomorrow */
      sec_left = SECONDS_PER_DAY - (curr_sec - sec_target);
  }

  /* Create and launch daily timer */
  UTIL_TIMER_Create(&DailyWakeupTimer,
                    sec_left * 1000,
                    UTIL_TIMER_ONESHOT,
                    OnDailyWakeupTimerEvent,
                    NULL);

  UTIL_TIMER_Start(&DailyWakeupTimer);
}







