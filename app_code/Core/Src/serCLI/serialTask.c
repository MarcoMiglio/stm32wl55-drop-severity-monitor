/*
 * serialTask.c
 *
 *  Created on: 11 ago 2026
 *      Author: marcomiglio
 */


#include "serialTask.h"

/*------------------------------------------------------------*/
/* Handlers for CLI modules                                   */
/*------------------------------------------------------------*/

/* SD subsystem */
static char file_table[MAX_FILES][MAX_FILENAME_LEN];  // [MAX FILES][MAX_FILE_NAME_LEN]
static uint8_t total_files_found = CLI_SD_LIST_NOT_READY;

/*------------------------------------------------------------*/
/* Static function prototypes                                 */
/*------------------------------------------------------------*/

static void CLI_Print(const char *text);
static uint8_t fast_u32toa(uint32_t val, char *out);

static void modifySerBaud(uint32_t baud);

static serial_status_t SD_EnterSession(void);
static serial_status_t SD_ExitSession(void);
static uint8_t CLI_listSDFiles();
static serial_status_t SD_DeleteFile(uint8_t idx);
static serial_status_t SD_ReadFile(uint8_t idx);

static serial_status_t IMU_CalEnter(void);
static serial_status_t IMU_CalCapture(void);
static serial_status_t IMU_CalStoreResult(const uint8_t *payload, uint16_t payload_len);
static serial_status_t IMU_CalExit(void);

static serial_status_t IMU_CalCaptureMAG(void);
static serial_status_t IMU_CalStoreMAGResult(const uint8_t *payload, uint16_t payload_len);

static serial_status_t StartLogging(const uint8_t *payload, uint16_t payload_len);

/*------------------------------------------------------------*/
/* Callbacks                                                  */
/*------------------------------------------------------------*/

/* TODO comments in here */
static CliContext_t cli_context_t = {0};

/* SD INTERFACE */
static bool sd_session_active = false;

/* IMU CALIB */
static bool imu_cal_session_active = false;



/*
 * TODO
 */
void UART_RxCpltCallback_Handler(
    uint8_t *rxChar,
    uint16_t size,
    uint8_t error
)
{
  if ((error != 0) || (size == 0)) {
    return;
  }

  for (uint16_t k = 0; k < size; k++) {
    osMessageQueuePut(
        cli_context_t.serQueue,
        &rxChar[k],
        0U,
        0U
    );
  }
}


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 *
 * @return 0 if no errors happened
 */
uint8_t init_SerialCLI(CliContext_t *init_data){
  uint8_t stat = 0;

  /* Attach freertos handler */
  cli_context_t.serialCliTaskHandle     = init_data->serialCliTaskHandle;
  cli_context_t.sdMutex                 = init_data->sdMutex;
  cli_context_t.serQueue                = init_data->serQueue;
  cli_context_t.sdQueue                 = init_data->sdQueue;
  cli_context_t.loraTaskHandle          = init_data->loraTaskHandle;    			// Make sure no other task is using serial while UI is active
	cli_context_t.processTaskHandle       = init_data->processTaskHandle;				// Make sure no other task is reading IMU FIFO queue
  cli_context_t.imuTaskHandle           = init_data->imuTaskHandle;     			// send CMDs to IMU task for calibration
  cli_context_t.imuQueue                = init_data->imuQueue;          			// share RAW data between IMU and serial (to python code)
  cli_context_t.startLoggingTimerHandle = init_data->startLoggingTimerHandle; // start logging timer

  /* RFU: init other things in here... */

  /* Start listening on serial port */
  if(UTIL_ADV_TRACE_StartRxProcess(UART_RxCpltCallback_Handler) != UTIL_ADV_TRACE_OK) stat = 1;

  return stat;
}


/*
 * TODO
 */
bool Serial_ParseByte(
    uint8_t byte,
    serial_frame_t *frame
)
{
  static serial_rx_state_t state = RX_WAIT_SOF1;

  static uint8_t payload_idx = 0;
  static uint8_t crc = 0;

  switch (state)
  {
    case RX_WAIT_SOF1:
    {
      if (byte == SERIAL_SOF_1)
      {
          state = RX_WAIT_SOF2;
      }

      break;
    }

    case RX_WAIT_SOF2:
    {
      if (byte == SERIAL_SOF_2)
      {
          state = RX_WAIT_CMD;
      }
      else
      {
          state = RX_WAIT_SOF1;
      }

      break;
    }

    case RX_WAIT_CMD:
    {
      frame->cmd = byte;

      crc = byte;

      state = RX_WAIT_LEN;

      break;
    }

    case RX_WAIT_LEN:
    {
      frame->len = byte;

      crc ^= byte;

      payload_idx = 0;

      if (frame->len == 0)
      {
          state = RX_WAIT_CRC;
      }
      else
      {
          state = RX_WAIT_PAYLOAD;
      }

      break;
    }

    case RX_WAIT_PAYLOAD:
    {
      frame->payload[payload_idx++] = byte;

      crc ^= byte;

      if (payload_idx >= frame->len)
      {
          state = RX_WAIT_CRC;
      }

      break;
    }

    case RX_WAIT_CRC:
    {
      state = RX_WAIT_SOF1;

      if (byte == crc)
      {
          return true;
      }

      /* CRC error */
      break;
    }
  }

  return false;
}


/*
 * TODO
 */
void Serial_SendResponse(
    uint8_t cmd,
    serial_status_t status
)
{
  uint8_t frame[6];

  /*
   * Response format:
   *
   * SOF1 | SOF2 | CMD | LEN | STATUS | CRC
   *
   * CMD response = original CMD | 0x80
   * LEN = 1 because payload contains only STATUS
   */

  uint8_t response_cmd = cmd | SERIAL_RESPONSE_BIT;
  uint8_t len = 1;

  /*
   * Same checksum used in Python:
   *
   * CRC = CMD XOR LEN XOR PAYLOAD
   */
  uint8_t crc = response_cmd ^ len ^ (uint8_t)status;

  frame[0] = SERIAL_SOF_1;
  frame[1] = SERIAL_SOF_2;
  frame[2] = response_cmd;
  frame[3] = len;
  frame[4] = (uint8_t)status;
  frame[5] = crc;

  UTIL_ADV_TRACE_Send(frame, 6);
}


/*
 * TODO
 */
serial_status_t Serial_HandleCommand(
    uint8_t cmd,
    const uint8_t *payload,
    uint16_t payload_len
)
{
  switch (cmd)
  {

    /* SD INTERFACE COMMANDS */

    case CMD_SD_ENTER:
    {
      return SD_EnterSession();
    }

    case CMD_SD_LIST:
    {
      if (!sd_session_active)
      {
        return SER_ERR_INVALID_STATE;
      }

      uint8_t stat = CLI_listSDFiles();

      if (stat != 0)
      {
        return SER_ERR_FATFS;
      }

      return SER_OK;
    }

    case CMD_SD_DELETE:
    {
      if (!sd_session_active || (total_files_found == CLI_SD_LIST_NOT_READY))
      {
        return SER_ERR_INVALID_STATE;
      }

      if (payload_len != 1)
      {
        return SER_ERR_INVALID_PARAM;
      }

      uint8_t idx = payload[0];

      return SD_DeleteFile(idx);
    }

    case CMD_SD_READ:
    {

      if (!sd_session_active)
      {
        return SER_ERR_INVALID_STATE;
      }

      if (payload_len != 1)
      {
        return SER_ERR_INVALID_PARAM;
      }

      return SD_ReadFile(payload[0]);
    }

    case CMD_SD_EXIT:
    {
      return SD_ExitSession();
    }


    /* IMU CALIBRATION COMMANDS */

    case CMD_IMU_CAL_ENTER:
    {
      return IMU_CalEnter();
    }

    case CMD_IMU_CAL_CAPTURE:
    {
      if (payload_len != 0)
      {
        return SER_ERR_INVALID_PARAM;
      }

      return IMU_CalCapture();
    }

    case CMD_IMU_CAL_RESULT:
    {
      return IMU_CalStoreResult(
          payload,
          payload_len
      );
    }

    case CMD_IMU_CAL_EXIT:
    {
      return IMU_CalExit();
    }


    /* MAGNETOMETER CALIBRATION COMMANDS */

    case CMD_IMU_MAG_CAPTURE:
    {
      if (payload_len != 0)
      {
        return SER_ERR_INVALID_PARAM;
      }

      return IMU_CalCaptureMAG();
    }


    case CMD_IMU_MAG_RESULT:
    {
      return IMU_CalStoreMAGResult(
          payload,
          payload_len
      );
    }


    /* START LOGGING COMMAND */

    case CMD_START_LOGGING:
    {
      return StartLogging(
          payload,
          payload_len
      );
    }


    /* DEFAULT -> INVALID */

    default:
      return SER_ERR_INVALID_CMD;
  }
}



/*-----------------------------------------------------------------------*/
/* Static Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static void CLI_Print(const char *text) {
  UTIL_ADV_TRACE_Send((const uint8_t *)text, (uint16_t)strlen(text));
}

/*
 * Convert number into string (Integer to Ascii).
 *
 * @parameter uint32_t val: integer value you want to convert
 *            char    *out: pointer to output buffer
 *
 * @return uint8_t index defining output buffer's length
 */
static uint8_t fast_u32toa(uint32_t val, char *out) {
  char temp[10];
  uint8_t i = 0, j = 0;
  if (val == 0) { out[0] = '0'; return 1; }
  while (val > 0) { temp[i++] = (val % 10) + '0'; val /= 10; }
  while (i > 0) { out[j++] = temp[--i]; }
  return j;
}

/*
 * Modify serial baudrate.
 * This is useful in case many bytes are expected to travel over the serial port.
 *
 * @param uint32_t baud new baudrate value for the serial port
 */
static void modifySerBaud(uint32_t baud){
  /* Temporarely increase BAUD speed */
  while (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TC) == RESET) {
      /* Wait for xfer done */
  }

  /* BAUD to new value */
  HAL_UART_DeInit(&huart1);
  huart1.Init.BaudRate = baud;
  if (HAL_UART_Init(&huart1) != HAL_OK) {
      Error_Handler();
  }

  if(UTIL_ADV_TRACE_StartRxProcess(UART_RxCpltCallback_Handler) != UTIL_ADV_TRACE_OK){
    // Restart listening process
  }

  HAL_Delay(10);
}



/*-----------------------------------------------------------------------*/
/* SD Handling Interface Menu                                            */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static serial_status_t SD_EnterSession(void) {
  uint8_t stat;

  if (sd_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  /* Ask IMU task to stop */
  osThreadFlagsSet(
    cli_context_t.imuTaskHandle,
    IMU_THREAD_FLAG_STOP_LOGGING
  );

  /* Wait until IMU confirms that acquisition is stopped */
  osThreadFlagsWait(
    SER_THREAD_FLAG_IMU_STOP_DONE,
    osFlagsWaitAll,
    osWaitForever
  );

  /*
   * At this point:
   * 1. IMU is stopped
   * 2. processing is completed
   * 3. pending data has been flushed
   */

  stat = TakeSDControl(
    cli_context_t.sdMutex,
    2000
  );

  if (stat != 0) {
    return SER_ERR_BUSY;
  }

  sd_session_active = true;

  return SER_OK;
}

/*
 * TODO
 */
static serial_status_t SD_ExitSession(void) {
  uint8_t stat;

  if (!sd_session_active) {
    return SER_ERR_INVALID_STATE;
  }

  stat = ReleaseSDControl(
    cli_context_t.sdMutex
  );

  if (stat != 0) {
    return SER_ERR_GENERIC;
  }

  sd_session_active = false;

  return SER_OK;
}


/*
 * TODO
 */
static uint8_t CLI_listSDFiles() {
  uint8_t stat = 0x00;

  FRESULT fres;
  DIR dir;
  FILINFO fno;

  fres = f_opendir(&dir, "/");

  if (fres == FR_OK) {
    total_files_found = 0;

    CLI_Print("\r\nFiles\r\n");

    while (total_files_found < MAX_FILES) {
      fres = f_readdir(&dir, &fno);

      if (fres != FR_OK || fno.fname[0] == 0)
      {
          break;
      }

      if (!(fno.fattrib & AM_DIR)) {
        static char line_buf[64];
        char *p = line_buf;

        /* [idx] */
        *p++ = '[';
        p += fast_u32toa(total_files_found, p);
        *p++ = ']';
        *p++ = ' ';

        /* Copy filename in table + serial string */
        char *name_src = fno.fname;
        char *table_dest = file_table[total_files_found];
        uint8_t count = 0;

        while ((*name_src != '\0') &&
               (count < (MAX_FILENAME_LEN - 1)))
        {
          *table_dest++ = *name_src;
          *p++ = *name_src;

          name_src++;
          count++;
        }

        *table_dest = '\0';

        /* File size */
        *p++ = ' ';
        *p++ = '-';
        *p++ = ' ';

        p += fast_u32toa(fno.fsize, p);

        *p++ = '\r';
        *p++ = '\n';
        *p = '\0';

        CLI_Print(line_buf);

        total_files_found++;
      }
    }

    f_closedir(&dir);

    /* No files found */
    if (total_files_found == 0)
    {
        CLI_Print("NOFILES\r\n");
    }

    /* Explicit end of list */
    CLI_Print("ENDLIST\r\n");
  }
  else {
    stat = 1;
  }

  return stat;
}


/*
 * TODO
 */
static serial_status_t SD_DeleteFile(uint8_t idx) {

  /* File list must have been generated first */
  if (total_files_found == CLI_SD_LIST_NOT_READY)
  {
    return SER_ERR_INVALID_STATE;
  }

  /* Validate index */
  if (idx >= total_files_found)
  {
    return SER_ERR_INVALID_PARAM;
  }

  /* Delete file */
  FRESULT fres = f_unlink(file_table[idx]);

  if (fres != FR_OK)
  {
    return SER_ERR_FATFS;
  }

  /*
   * File table is no longer synchronized with SD content.
   * Force a new LIST before another indexed operation.
   */
  total_files_found = CLI_SD_LIST_NOT_READY;

  return SER_OK;
}


/*
 * TODO
 */
static serial_status_t SD_ReadFile(uint8_t idx) {
  FRESULT fres;
  UINT readBytes;
  uint32_t file_size;

  uint8_t sync_buff[8];
  uint8_t ctrl_byte;

  /* File list not available */
  if (total_files_found == CLI_SD_LIST_NOT_READY) {
    return SER_ERR_INVALID_STATE;
  }

  /* Validate index */
  if (idx >= total_files_found) {
    return SER_ERR_INVALID_PARAM;
  }

  /* Open requested file */
  fres = f_open(
      &global_sd_fil,
      file_table[idx],
      FA_READ
  );

  if (fres != FR_OK) {
    return SER_ERR_FATFS;
  }

  /*
   * Shared buffer with LoRa:
   * prevent concurrent access.
   */
  osThreadSuspend(cli_context_t.loraTaskHandle);

  file_size = (uint32_t)f_size(&global_sd_fil);

  /*
   * 8-byte header:
   *
   * DE AD BE EF
   * SIZE[0]
   * SIZE[1]
   * SIZE[2]
   * SIZE[3]
   */

  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xEF;

  sync_buff[4] = (uint8_t)(file_size);
  sync_buff[5] = (uint8_t)(file_size >> 8);
  sync_buff[6] = (uint8_t)(file_size >> 16);
  sync_buff[7] = (uint8_t)(file_size >> 24);

  /*
   * Send header at normal baud.
   */
  while (
    UTIL_ADV_TRACE_Send(sync_buff, sizeof(sync_buff))
    != UTIL_ADV_TRACE_OK
  ) {
    osDelay(1);
  }

  /*
   * Ensure header has physically left UART.
   */
  while (huart1.gState != HAL_UART_STATE_READY) {
    osDelay(1);
  }

  /*
   * Wait until Python has read the header
   * and is ready to switch baud.
   */
  ctrl_byte = 0;

  if (osMessageQueueGet(
          cli_context_t.serQueue,
          &ctrl_byte,
          NULL,
          2000U
      ) != osOK)
  {
    f_close(&global_sd_fil);
    osThreadResume(cli_context_t.loraTaskHandle);
    return SER_ERR_GENERIC;
  }

  if (ctrl_byte != SERIAL_STREAM_READY) {
    f_close(&global_sd_fil);
    osThreadResume(cli_context_t.loraTaskHandle);
    return SER_ERR_GENERIC;
  }

  /* Switch to high speed */
  modifySerBaud(SERIAL_STREAM_BAUD);

  /*
   * Give Python some time to switch its UART too.
   */
  osDelay(20);

  /* Stream file */
  while (1)
  {
    fres = f_read(
        &global_sd_fil,
        sd_read_buff,
        SD_SER_CLI_BUFF_SIZE,
        &readBytes
    );

    if (fres != FR_OK) {
      f_close(&global_sd_fil);
      modifySerBaud(SERIAL_DEFAULT_BAUD);
      osThreadResume(cli_context_t.loraTaskHandle);

      return SER_ERR_FATFS;
    }

    if (readBytes == 0) {
      break;
    }

    while (
        UTIL_ADV_TRACE_Send(sd_read_buff, readBytes)
        != UTIL_ADV_TRACE_OK
    ) {
      osDelay(1);
    }

    while (huart1.gState != HAL_UART_STATE_READY) {
      osDelay(1);
    }
  }

  /*
   * Python knows file_size, therefore it knows
   * exactly when the transfer has finished.
   *
   * It sends STREAM_DONE at high baud.
   */
  ctrl_byte = 0;

  if (osMessageQueueGet(
          cli_context_t.serQueue,
          &ctrl_byte,
          NULL,
          2000U
      ) != osOK)
  {
    f_close(&global_sd_fil);
    modifySerBaud(SERIAL_DEFAULT_BAUD);
    osThreadResume(cli_context_t.loraTaskHandle);

    return SER_ERR_GENERIC;
  }

  if (ctrl_byte != SERIAL_STREAM_DONE)
  {
    f_close(&global_sd_fil);
    modifySerBaud(SERIAL_DEFAULT_BAUD);
    osThreadResume(cli_context_t.loraTaskHandle);

    return SER_ERR_GENERIC;
  }

  f_close(&global_sd_fil);

  /* Back to command baud */
  modifySerBaud(SERIAL_DEFAULT_BAUD);

  osDelay(20);

  osThreadResume(cli_context_t.loraTaskHandle);

  return SER_OK;
}



/*-----------------------------------------------------------------------*/
/* IMU Handling Interface Menu                                           */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static serial_status_t IMU_CalEnter(void) {
  if (imu_cal_session_active)
  {
      return SER_ERR_INVALID_STATE;
  }

  /*
   * Avoid other serial traffic.
   */
  osThreadSuspend(
      cli_context_t.loraTaskHandle
  );

  /*
   * Processing must not consume IMU raw packets.
   */
  osThreadSuspend(
      cli_context_t.processTaskHandle
  );

  /*
   * Ensure IMU task is active.
   */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_START_LOGGING
  );

  /*
   * Put IMU in calibration mode.
   */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL
  );

  /*
   * Let IMU configure itself.
   */
  osDelay(2000);

  /*
   * Remove stale raw packets.
   */
  osMessageQueueReset(
      cli_context_t.imuQueue
  );

  imu_cal_session_active = true;

  return SER_OK;
}

/*
 * TODO
 */
static serial_status_t IMU_CalCapture(void)
{
  imu_raw_msg_t imu_data = {0};

  uint8_t rx_chunks = 0;
  uint8_t sync_buff[4];

  if (!imu_cal_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  /*
   * Tell Python that raw calibration stream starts now.
   */
  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xEF;

  while (
      UTIL_ADV_TRACE_Send(sync_buff, 4)
      != UTIL_ADV_TRACE_OK
  )
  {
    osDelay(1);
  }

  /*
   * Start acquisition.
   */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL_START
  );

  while (rx_chunks < IMU_CAL_FIFO_CHUNKS)
  {
    osMessageQueueGet(
        cli_context_t.imuQueue,
        &imu_data,
        NULL,
        osWaitForever
    );

    uint16_t bytes = imu_data.raw_bytes;
    uint16_t ser_tx_idx = 0;

    /*
     * Chunk length, uint32 little endian.
     *
     * raw_bytes is currently uint16, but we keep
     * the old 4-byte protocol.
     */
    sync_buff[0] = (uint8_t)(bytes);
    sync_buff[1] = (uint8_t)(bytes >> 8);
    sync_buff[2] = 0;
    sync_buff[3] = 0;

    while (
        UTIL_ADV_TRACE_Send(sync_buff, 4)
        != UTIL_ADV_TRACE_OK
    )
    {
      osDelay(1);
    }

    /*
     * Send raw FIFO content in small UART chunks.
     */
    while (ser_tx_idx < bytes)
    {
      while (huart1.gState != HAL_UART_STATE_READY)
      {
        osDelay(1);
      }

      uint16_t remaining = bytes - ser_tx_idx;

      uint16_t tx_size = (remaining > 256) ? 256 : remaining;

      while (
          UTIL_ADV_TRACE_Send(
              &imu_data.raw_buffer_ptr[ser_tx_idx],
              tx_size
          ) != UTIL_ADV_TRACE_OK
      )
      {
        osDelay(1);
      }

      ser_tx_idx += tx_size;
    }

    rx_chunks++;
  }

  /*
   * Make sure last UART transfer has completed
   * before the framed ACK is generated.
   */
  while (huart1.gState != HAL_UART_STATE_READY)
  {
    osDelay(1);
  }

  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL_STOP
  );

  return SER_OK;
}

/*
 * TODO
 */
static serial_status_t IMU_CalStoreResult(
    const uint8_t *payload,
    uint16_t payload_len
)
{
  if (!imu_cal_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  if (payload_len != 13)
  {
    return SER_ERR_INVALID_PARAM;
  }

  uint8_t axis = payload[0];

  if (axis > IMU_CAL_AXIS_Z)
  {
    return SER_ERR_INVALID_PARAM;
  }

  int16_t offset_xl;
  float gain_xl;

  int16_t gy_x;
  int16_t gy_y;
  int16_t gy_z;

  /*
   * Cortex-M STM32 is little endian, same format
   * used by Python struct.pack("<...").
   */

  memcpy(
      &offset_xl,
      &payload[1],
      sizeof(offset_xl)
  );

  memcpy(
      &gain_xl,
      &payload[3],
      sizeof(gain_xl)
  );

  memcpy(
      &gy_x,
      &payload[7],
      sizeof(gy_x)
  );

  memcpy(
      &gy_y,
      &payload[9],
      sizeof(gy_y)
  );

  memcpy(
      &gy_z,
      &payload[11],
      sizeof(gy_z)
  );

  /*
   * Store accelerometer axis calibration.
   */
  switch (axis)
  {
    case IMU_CAL_AXIS_X:

      sys_calib_data.acc_off_x = offset_xl;
      sys_calib_data.acc_gain_x = gain_xl;

      break;

    case IMU_CAL_AXIS_Y:

      sys_calib_data.acc_off_y = offset_xl;
      sys_calib_data.acc_gain_y = gain_xl;

      break;

    case IMU_CAL_AXIS_Z:

      sys_calib_data.acc_off_z = offset_xl;
      sys_calib_data.acc_gain_z = gain_xl;

      break;

    default:
      return SER_ERR_INVALID_PARAM;
  }

  /*
   * Gyro calibration is obtained from every
   * complementary static acquisition.
   */
  sys_calib_data.gy_off_x = gy_x;
  sys_calib_data.gy_off_y = gy_y;
  sys_calib_data.gy_off_z = gy_z;

  sys_calib_data.magic_word = CALIB_MAGIC_WORD;

  Save_Calib_To_Flash();

  return SER_OK;
}

/*
 * TODO
 */
static serial_status_t IMU_CalExit(void)
{
  if (!imu_cal_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  /*
   * Ensure acquisition is stopped.
   */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL_STOP
  );

  /*
   * If these tasks may safely resume after calibration.
   *
   * If your system policy requires RESET after calibration,
   * we can instead leave them suspended.
   */
//  osThreadResume(
//      cli_context_t.processTaskHandle
//  );
//
//  osThreadResume(
//      cli_context_t.loraTaskHandle
//  );

  imu_cal_session_active = false;

  return SER_OK;
}


/*
 * TODO
 */
static serial_status_t IMU_CalCaptureMAG(void)
{
  imu_raw_msg_t imu_data = {0};

  uint8_t rx_chunks = 0;
  uint8_t sync_buff[4];

  if (!imu_cal_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  /* MAG calibration sync */
  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xC0;

  while (
      UTIL_ADV_TRACE_Send(sync_buff, 4)
      != UTIL_ADV_TRACE_OK
  )
  {
    osDelay(1);
  }

  /* Start calibration acquisition */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL_START
  );

  while (rx_chunks < IMU_CAL_FIFO_CHUNKS)
  {
    osMessageQueueGet(
        cli_context_t.imuQueue,
        &imu_data,
        NULL,
        osWaitForever
    );

    uint16_t bytes = imu_data.raw_bytes;
    uint16_t ser_tx_idx = 0;

    /*
     * Send chunk size as uint32 little endian.
     */
    sync_buff[0] = (uint8_t)(bytes);
    sync_buff[1] = (uint8_t)(bytes >> 8);
    sync_buff[2] = 0;
    sync_buff[3] = 0;

    while (
        UTIL_ADV_TRACE_Send(sync_buff, 4)
        != UTIL_ADV_TRACE_OK
    )
    {
      osDelay(1);
    }

    /*
     * Send FIFO content.
     */
    while (ser_tx_idx < bytes)
    {
      while (huart1.gState != HAL_UART_STATE_READY)
      {
        osDelay(1);
      }

      uint16_t remaining =
          bytes - ser_tx_idx;

      uint16_t tx_size =
          (remaining > 256)
          ? 256
          : remaining;

      while (
          UTIL_ADV_TRACE_Send(
              &imu_data.raw_buffer_ptr[ser_tx_idx],
              tx_size
          ) != UTIL_ADV_TRACE_OK
      )
      {
        osDelay(1);
      }

      ser_tx_idx += tx_size;
    }

    rx_chunks++;
  }

  /* Ensure last UART transmission has completed */
  while (huart1.gState != HAL_UART_STATE_READY)
  {
    osDelay(1);
  }

  /* Stop acquisition */
  osThreadFlagsSet(
      cli_context_t.imuTaskHandle,
      IMU_THREAD_FLAG_CAL_STOP
  );

  return SER_OK;
}

/*
 * TODO
 */
static serial_status_t IMU_CalStoreMAGResult(
    const uint8_t *payload,
    uint16_t payload_len
)
{
  if (!imu_cal_session_active)
  {
    return SER_ERR_INVALID_STATE;
  }

  if (payload_len != MAG_CAL_RESULT_SIZE)
  {
    return SER_ERR_INVALID_PARAM;
  }

  uint16_t offset = 0;

  /*
   * First 3 float:
   * hard iron compensation.
   */
  for (uint8_t i = 0; i < 3; i++)
  {
    memcpy(
        &sys_calib_data.mag_offset[i],
        &payload[offset],
        sizeof(float)
    );

    offset += sizeof(float);
  }

  /*
   * Following 9 float:
   * 3x3 soft iron matrix.
   */
  for (uint8_t i = 0; i < 3; i++)
  {
    for (uint8_t j = 0; j < 3; j++)
    {
      memcpy(
          &sys_calib_data.mag_matrix[i][j],
          &payload[offset],
          sizeof(float)
      );

      offset += sizeof(float);
    }
  }

  sys_calib_data.magic_word =
      CALIB_MAGIC_WORD;

  Save_Calib_To_Flash();

  return SER_OK;
}




/*-----------------------------------------------------------------------*/
/* IMU Start Logging Command                                             */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static serial_status_t StartLogging(
    const uint8_t *payload,
    uint16_t payload_len
)
{
  uint32_t seconds_from_midnight;

  uint32_t current_time;
  uint32_t start_delay;

  /* Expected uint32_t */
  if (payload_len != 8)
  {
    return SER_ERR_INVALID_PARAM;
  }

  /*
   * Decode little-endian uint32_t.
   */
  current_time =
        ((uint32_t)payload[0])
      | ((uint32_t)payload[1] << 8)
      | ((uint32_t)payload[2] << 16)
      | ((uint32_t)payload[3] << 24);

  /*
   * Start delay
   */
  start_delay =
          ((uint32_t)payload[4])
        | ((uint32_t)payload[5] << 8)
        | ((uint32_t)payload[6] << 16)
        | ((uint32_t)payload[7] << 24);

  /*
   * Maximum valid value:
   * 23:59:59 = 86399 seconds
   */
  if (current_time >= 86400U)
  {
    return SER_ERR_INVALID_PARAM;
  }

  /* Update RTC/reference time */
  SysTime_t init_time = {
      .Seconds = current_time,
      .SubSeconds = 0
  };

  SysTimeSet(init_time);

  /*
   * delay == 0.
   * start NOW
   */
  if (start_delay == 0U){
  	/* Start actual logging */
		osThreadFlagsSet(
				cli_context_t.imuTaskHandle,
				IMU_THREAD_FLAG_START_LOGGING
		);

		return SER_OK;
  }

  /*
   * Setup one-shot timer
   */
  if(osTimerStart(
				cli_context_t.startLoggingTimerHandle,
				start_delay * osKernelGetTickFreq()
  	) != osOK)
  {
  	return SER_ERR_GENERIC;
  }

  return SER_OK;
}


