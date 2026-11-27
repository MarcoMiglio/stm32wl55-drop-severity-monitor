/*
 * serialTask.c
 *
 *  Created on: 4 mag 2026
 *      Author: LabMeas
 */


#include <serialTask1.h>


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

static uint8_t handleSDMenu();
static uint8_t CLI_readSDFile();
static uint8_t CLI_deleteSDFile();
static uint8_t CLI_listSDFiles();

static uint8_t calibrate_IMU_menu();
static uint8_t IMU_calib_XL();
static uint8_t IMU_get_MAG_chunk();

static void start_log_menu();

/* TODO new commands */
static serial_status_t Serial_HandleSDCommand(uint8_t cmd, const uint8_t *payload, uint16_t payload_len);
static serial_status_t SD_EnterSession(void);
static serial_status_t SD_ExitSession(void);

/*------------------------------------------------------------*/
/* Callbacks                                                  */
/*------------------------------------------------------------*/

static CliContext_t cli_context_t = {0};

static const uint8_t serCmdTrig[3] = {'u','i','\r'};
static volatile uint8_t cmd_idx = 0;
static volatile bool ui_on = false;


/*
 * TODO
 */
void UART_RxCpltCallback_Handler(uint8_t *rxChar, uint16_t size, uint8_t error) {

	if (error == 0 && size > 0) {

		/* If UI is not activated -> Wait for start cmd */
		if(!ui_on){
			if(rxChar[0] == serCmdTrig[cmd_idx]){
				/* Full sequence matched -> wake up*/
				if(cmd_idx == 2) {
					osThreadFlagsSet(cli_context_t.serialCliTaskHandle, SER_THREAD_FLAG_UI);
					ui_on = true;
					cmd_idx = 0;
				} else {
					cmd_idx++;
				}

			} else {
				cmd_idx = 0;
			}
		} else {
			/* UI is active -> register USR choice */
			//osMessageQueuePut(cli_context_t.serQueue, rxChar, 0U, 0U);
			for (uint8_t k = 0; k < size; k++) {
        osMessageQueuePut(cli_context_t.serQueue, &rxChar[k], 0U, 0U);
      }
		}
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
	cli_context_t.serialCliTaskHandle = init_data->serialCliTaskHandle;
	cli_context_t.sdMutex 						= init_data->sdMutex;
	cli_context_t.serQueue						= init_data->serQueue;
	cli_context_t.sdQueue             = init_data->sdQueue;
	cli_context_t.loraTaskHandle      = init_data->loraTaskHandle;    // Make sure no other task is using serial while UI is active
	cli_context_t.processTaskHandle   = init_data->processTaskHandle; // Make sure no other task is reading IMU FIFO queue
	cli_context_t.imuTaskHandle       = init_data->imuTaskHandle;     // send CMDs to IMU task for calibration
	cli_context_t.imuQueue            = init_data->imuQueue;          // share RAW data between IMU and serial (to python code)

	/* RFU: init other things in here... */

	/* Start listening on serial port */
	if(UTIL_ADV_TRACE_StartRxProcess(UART_RxCpltCallback_Handler) != UTIL_ADV_TRACE_OK) stat = 1;

	return stat;
}

/*
 * TODO
 */
uint8_t handleSerialCLI(){
	uint8_t stat = 0;

	/* Flag if calibration calibration or SD action have been used -> reset required */
	bool sys_dirty = false;

	while(ui_on){

		/* Show possible choices */
		CLI_Print("\r\n==UI MENU ==\r\n");
		CLI_Print("[0] Action on SD\r\n");
		CLI_Print("[1] Calibrate IMU\r\n");

		/* Mostra start solo se il sistema è ancora integro */
    if (!sys_dirty) {
        CLI_Print("[2] Start logging\r\n");
    } else {
        CLI_Print("[2] Start logging  [NOT AVAILABLE - reset required]\r\n");
    }

		CLI_Print("[3] RFU\r\n");
		CLI_Print("[Q] Quit & RESET\r\n");

		uint8_t rx_char = 0x00;
		osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);

		/* switch across possible user actions */
		switch (rx_char) {

			/* Action on SD card required */
			case '0':
				stat |= handleSDMenu();
				if (stat == 1) CLI_Print("SD not available\r\n");
				sys_dirty = true; // SD perturbs sys operation
				break;

      /* Action on SD card required */
      case '1':
        stat |= calibrate_IMU_menu();
        if (stat == 1) CLI_Print("IMU ERR\r\n");
        sys_dirty = true; // IMU Calib perturbs sys operation
        break;

      case '2':
        if (sys_dirty) {
          CLI_Print("\r\nERR: reset required before starting\r\n");
          break;
        }
        start_log_menu();
        stat = 0;  // Clear stat before leaving, no reset required
        break;

			/* RFU: implement here new commands */
			case '3':
				CLI_Print("\r\nRFU\r\n");
				break;

			/* Quit UI -> Serial state machine reset */
			case 'Q':
				CLI_Print("\r\nQuit & RESET\r\n");
				ui_on = false;

				HAL_Delay(1000);
				NVIC_SystemReset();

				HAL_Delay(10000);

				break;

			/* Invalid selection */
			default:
				/* wrong char... ignore*/

				break;
		}

		/* Flush queue content */
		osMessageQueueReset(cli_context_t.serQueue);
	}

	return stat;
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

/* TODO comments in here */
static bool sd_session_active = false;

/*
 * TODO
 */
static serial_status_t Serial_HandleSDCommand(
    uint8_t cmd,
    const uint8_t *payload,
    uint16_t payload_len
)
{
  switch (cmd)
  {
    case CMD_SD_ENTER:
      return SD_EnterSession();

    case CMD_SD_LIST:
      return SD_SendFileList();

    case CMD_SD_DELETE:
      return SD_DeleteFile(
          payload,
          payload_len
      );

    case CMD_SD_READ:
      return SD_ReadFile(
          payload,
          payload_len
      );

    case CMD_SD_EXIT:
      return SD_ExitSession();

    default:
        return SER_ERR_INVALID_COMMAND;
  }
}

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
 *
 * @return status ....  - 1 SD busy, cannot take control
 */
static uint8_t handleSDMenu(){
	uint8_t stat = 0;

	/* Suspend IMU task at first occasion */
	osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_STOP_LOGGING);

	/* Wait for suspension confirmation */
	osThreadFlagsWait(SER_THREAD_FLAG_IMU_STOP_DONE, osFlagsWaitAll, osWaitForever);

	/*
	 * At this point processing task is done for sure
	 * 1. IMU task suspended with sensors OFF
	 * 2. Partial processing results moved into external memory
	 */

	/* If writing done, take bus control */
  stat |= TakeSDControl(cli_context_t.sdMutex, 2000);
  if(stat != 0) return stat;

	bool sd_menu_on = 1;
	while(sd_menu_on){

    /* Show possible choices */
    CLI_Print("\r\n==SD MENU ==\r\n");
    CLI_Print("[0] list files\r\n");
    CLI_Print("[1] delete file\r\n");
    CLI_Print("[2] read file\r\n");
    CLI_Print("[3] RFU\r\n");
    CLI_Print("[Q] Quit\r\n");

    uint8_t rx_char = 0x00;
    osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);

    /* switch across possible user actions */
    switch (rx_char) {

      /* List existing files */
      case '0':
        stat |= CLI_listSDFiles();
        if (stat == 1) CLI_Print("\r\nFatFs Err\r\n");
        break;

      /* Delete file */
      case '1':
        stat |= CLI_deleteSDFile();
        if (stat == 0) CLI_Print("\r\nOk!\r\n");
        else if (stat == 1) CLI_Print("\r\nErr - list file\r\n");
        else if (stat == 2) CLI_Print("\r\nInvalid Idx\r\n");
        else if (stat == 3) CLI_Print("\r\nFatFs Err\r\n");
        break;

      /* Read entire file */
      case '2':
        stat |= CLI_readSDFile();
        if (stat == 0) CLI_Print("\r\nOk!\r\n");
        else if (stat == 1) CLI_Print("\r\nErr - list file\r\n");
        else if (stat == 2) CLI_Print("\r\nInvalid Idx\r\n");
        else if (stat == 3) CLI_Print("\r\nFatFs Err\r\n");
        break;

      /* RFU: implement here new commands */
      case '3':
        CLI_Print("\r\nRFU\r\n");
        break;

      /* Quit UI -> Serial state machine reset */
      case 'Q':
        CLI_Print("\r\nQuit SD menu\r\n");
        sd_menu_on = false;
        break;

      /* Invalid selection */
      default:
        /* wrong char... ignore*/

        break;
    }

    /* reset local status */
    stat = 0x00;

    /* Flush queue content */
    osMessageQueueReset(cli_context_t.serQueue);
  }

	stat |= ReleaseSDControl(cli_context_t.sdMutex);

  return stat;

}

/*
 * TODO
 *
 * @return task status: - 0 = No errors
 *                      - 1 = SD FATFS error
 */
static uint8_t CLI_listSDFiles(){
  uint8_t stat = 0x00;

  FRESULT fres;
  DIR dir;
  FILINFO fno;

  fres = f_opendir(&dir, "/");
  if (fres == FR_OK) {
    total_files_found = 0; // Reset counting

    CLI_Print("\r\nFiles\r\n");

    while (total_files_found < MAX_FILES) {
      fres = f_readdir(&dir, &fno);
      if (fres != FR_OK || fno.fname[0] == 0) break;

      if (!(fno.fattrib & AM_DIR)) {
        static char line_buf[64];
        char *p = line_buf;

        // Start serial string
        *p++ = '[';
        p += fast_u32toa(total_files_found, p);
        *p++ = ']'; *p++ = ' ';

        // -----  Copy both on table and serial -----
        char *name_src = fno.fname;
        char *table_dest = file_table[total_files_found];
        uint8_t count = 0;

        while (*name_src != '\0' && count < (MAX_FILENAME_LEN - 1)) {
          *table_dest++ = *name_src; // local copy for table
          *p++ = *name_src;          // copy for serial
          name_src++;
          count++;
        }
        *table_dest = '\0'; // Close string
        // -----------------------------------------

        *p++ = ' '; *p++ = '-'; *p++ = ' ';
        p += fast_u32toa(fno.fsize, p);
        *p++ = '\r'; *p++ = '\n';
        *p = '\0';

        CLI_Print(line_buf);
        total_files_found++;
      }
    }
    f_closedir(&dir);
  } else {
    stat = 1;
  }

  return stat;
}

/*
 * TODO
 *
 * @return uint8_t status flag - 0 = no errors
 *                             - 1 = user didn't performed file lising (or no file present)
 *                             - 2 = invalid idx
 *                             - 3 = FatFs Err
 */
static uint8_t CLI_readSDFile(){
  uint8_t stat = 0x00;

  FRESULT fres;
  UINT readBytes;
  UINT fsize;

  uint8_t sync_buff[8];

  /* Check if any file exist */
  if (total_files_found == CLI_SD_LIST_NOT_READY) return 1;

  CLI_Print("\r\nIdx to read: ");
  uint8_t rx_char = 0x00;
  osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);

  uint8_t idx = rx_char - '0';  // Convert ASCII to number

  /* Validate Idx */
  if (idx >= total_files_found) return 2;

  /* Now let's try to read back */
  fres = f_open(&global_sd_fil, file_table[idx], FA_READ);
  if(fres != FR_OK) return 3;

  /* To save memory we are using a common read buffer shared
   * between SER CLI and LORA task. While using SER CLI, LoRa must be
   * blocked to prevent data corruption.
   */
  osThreadSuspend(cli_context_t.loraTaskHandle);

  /* Send synchronization string */
  fsize = f_size(&global_sd_fil);

  /* magic sequence */
  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xEF;

  /* Total bytes */
  sync_buff[4] = (uint8_t)(fsize & 0xFF);
  sync_buff[5] = (uint8_t)((fsize >> 8) & 0xFF);
  sync_buff[6] = (uint8_t)((fsize >> 16) & 0xFF);
  sync_buff[7] = (uint8_t)((fsize >> 24) & 0xFF);

  // Invia Header
  UTIL_ADV_TRACE_Send(sync_buff, 8);

  /* Temporarily increase serial baud */
  modifySerBaud(941176U);

  /* Read entire File content and send on serial */
  while (1) {

    while (huart1.gState != HAL_UART_STATE_READY) osDelay(1);

    fres = f_read(&global_sd_fil, sd_read_buff, SD_SER_CLI_BUFF_SIZE, &readBytes);

    if (fres != FR_OK) {
      stat = 3;
      break;
    } else if (readBytes == 0){
      break;
    } else {
      /* Flush on serial */
      while(UTIL_ADV_TRACE_Send(sd_read_buff, readBytes) != UTIL_ADV_TRACE_OK) osDelay(1);

      /* Entire content was read -> conclude */
      if (readBytes < SD_SER_CLI_BUFF_SIZE) break;
    }
  }

  f_close(&global_sd_fil); // Chiude il file

  /* Bring serial baud back to previous value */
  modifySerBaud(115200U);

  return stat;
}

/*
 * TODO
 *
 * @return uint8_t status flag - 0 = no errors
 *                             - 1 = user didn't performed file lising
 *                             - 2 = invalid idx
 *                             - 3 = FatFs Err
 */
static uint8_t CLI_deleteSDFile(){
  uint8_t stat = 0x00;

  /* Check if any file exist */
  if (total_files_found == CLI_SD_LIST_NOT_READY) return 1;

  CLI_Print("\r\nIdx to delete: ");
  uint8_t rx_char = 0x00;
  osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);

  uint8_t idx = rx_char - '0';  // Convert ASCII to number

  /* Validate Idx */
  if (idx >= total_files_found) return 2;

  // 3. Richiesta conferma
  CLI_Print("\r\nConfirm delete: ");
  CLI_Print(file_table[idx]); // Usiamo il nome salvato in RAM
  CLI_Print("? ");

  rx_char = 0x00;
  osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);
  if (rx_char != 'y' && rx_char != 'Y') return 0;

  /* FatFs drivers call for deletion */
  FRESULT fres = f_unlink(file_table[idx]);

  if (fres == FR_OK) {
    CLI_Print(" File deleted\r\n");
    total_files_found = CLI_SD_LIST_NOT_READY;
    if(fres != FR_OK) stat = 3;
  } else {
    stat = 3;
  }


  return stat;
}





/*-----------------------------------------------------------------------*/
/* IMU Calibration Inerface                                              */
/*-----------------------------------------------------------------------*/

/*
 * Calibration routine for IMU
 *
 * TODO
 */
static uint8_t calibrate_IMU_menu(){
  uint8_t res = 0x00;

  /*
   * There's only one serial port in the device, now it's being used for
   * sending data to the host pc for calibration.
   * Avoid having any other string passing in the serial in the meanwhile!!!
   */
  osThreadSuspend(cli_context_t.loraTaskHandle);

  /* If processing task reads the queue, pkts will no longer arrive to serial! */
  osThreadSuspend(cli_context_t.processTaskHandle);

  /* Ensure IMU task has been unlocked */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_START_LOGGING);

  /* Send notification to IMU task */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_CAL);

  /* Let IMU start with correct settings */
  HAL_Delay(2000);

  /* Clean IMU queue before starting */
  osMessageQueueReset(cli_context_t.imuQueue);

  bool imu_calib_menu_on = true;
  while(imu_calib_menu_on){

    /* Show possible choices */
    CLI_Print("\r\n==IMU CALIB. MENU ==\r\n");
    CLI_Print("[0] calib. XL - X\r\n");
    CLI_Print("[1] calib. XL - Y\r\n");
    CLI_Print("[2] calib. XL - Z\r\n");
    CLI_Print("[3] calib MAG.\r\n");
    CLI_Print("[4] RFU\r\n");
    CLI_Print("[Q] Quit\r\n");

    uint8_t rx_char = 0x00;
    osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);

    /* switch across possible user actions */
    switch (rx_char) {

      /* Calib XL */
      case '0':
      case '1':
      case '2':
      {

        uint8_t calib_ax = 0x00;

        if (rx_char == '0') {
            CLI_Print("\nX-POS, press enter when rdy\r\n");
        } else if (rx_char == '1') {
            CLI_Print("\nY-POS, press enter when rdy\r\n");
            calib_ax = 0x01;
        } else {
            CLI_Print("\nZ-POS, press enter when rdy\r\n");
            calib_ax = 0x02;
        }

        /* Wait for USR ready */
        rx_char = 0x00;
        while(rx_char != '\r'){
          osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);
        }

        /* Calib positive side*/
        IMU_calib_XL();

        /* Calib other direction */
        CLI_Print("\nFlip sensor axis, press enter when rdy\r\n");

        rx_char = 0x00;
        while(rx_char != '\r'){
          osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);
        }

        /* Calib negative side*/
        IMU_calib_XL();

        /* Wait for results... */
        calib_packet_t rx_packet;
        uint8_t *packet_ptr = (uint8_t *)&rx_packet;

        /* Read results from the queue coming from python' side */
        for (uint16_t i = 0; i < sizeof(calib_packet_t); i++) {
          osMessageQueueGet(cli_context_t.serQueue, &packet_ptr[i], NULL, osWaitForever);
        }

        /* Store calib results in NVM memory*/
        if (calib_ax == 0x00) {
          sys_calib_data.acc_off_x  = rx_packet.offset_xl;
          sys_calib_data.acc_gain_x = rx_packet.gain_xl;
        } else if (calib_ax == 0x01) {
          sys_calib_data.acc_off_y  = rx_packet.offset_xl;
          sys_calib_data.acc_gain_y = rx_packet.gain_xl;
        } else {
          sys_calib_data.acc_off_z  = rx_packet.offset_xl;
          sys_calib_data.acc_gain_z = rx_packet.gain_xl;
        }

        sys_calib_data.gy_off_x = rx_packet.offset_gy_x;
        sys_calib_data.gy_off_y = rx_packet.offset_gy_y;
        sys_calib_data.gy_off_z = rx_packet.offset_gy_z;

        /* Magic word */
        sys_calib_data.magic_word = CALIB_MAGIC_WORD;
        Save_Calib_To_Flash();

        break;
      }

      /* Calib Magnetometer */
      case '3':
      {
        rx_char = 0x00;

        /* Wait for USR rdy command */
        CLI_Print("\nPress enter when rdy, then move sensor following 8 shape\r\n");

        while(rx_char != '\r'){
          osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);
        }

        rx_char = 0x00;
        /* Repeat until user is happy!  */
        while(rx_char != 'n'){
          /* Read chunk of data from the IMU and send it to python side*/
          IMU_get_MAG_chunk();

          /* Wait for USR feedback: if yes acquire more samples, if no, stop and wait for calib data */
          osMessageQueueGet(cli_context_t.serQueue, &rx_char, NULL, osWaitForever);
        }

        /* Wait for results... */
        mag_calib_packet_t mag_packet;
        uint8_t *packet_ptr = (uint8_t *)&mag_packet;

        /* Read results from the queue coming from python' side */
        for (uint16_t i = 0; i < sizeof(mag_calib_packet_t); i++) {
          osMessageQueueGet(cli_context_t.serQueue, &packet_ptr[i], NULL, osWaitForever);
        }

        /* First 3 bytes Hard Iron compensation */
        for(int i = 0; i < 3; i++) {
          sys_calib_data.mag_offset[i] = mag_packet.offset[i];
        }

        /* Copy 3x3 soft iron Matrix */
        for(int i = 0; i < 3; i++) {
          for(int j = 0; j < 3; j++) {
            sys_calib_data.mag_matrix[i][j] = mag_packet.W[i][j];
          }
        }

        /* Magic word */
        sys_calib_data.magic_word = CALIB_MAGIC_WORD;
        Save_Calib_To_Flash();

        break;
      }

      /* RFU: implement here new commands */
      case '4':
      {
        CLI_Print("\r\nRFU\r\n");
        break;
      }

      /* Quit IMU menu */
      case 'Q':
      {
        CLI_Print("\r\nQuit IMU menu\r\n");
        imu_calib_menu_on = false;
        break;
      }

      /* Invalid selection */
      default:
      {
        /* wrong char... ignore*/

        break;
      }
    }

    /* reset local status */
    res = 0x00;

    /* Flush queue content */
    osMessageQueueReset(cli_context_t.serQueue);
  }

  return res;
}


/*
 * TODO
 */
static uint8_t IMU_calib_XL(){
  uint8_t res = 0;
  imu_raw_msg_t imu_data = {0};
  uint8_t rx_chunks  = 0;

  uint8_t sync_buff[4];

  /* magic sequence */
  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xEF;

  /* TX sync for python side */
  UTIL_ADV_TRACE_Send(sync_buff, 4);

  /* Start calibration */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_CAL_START);

  /* Read at least 5 IMU FIFOs (i.e. ~ 5*7000 bytes) */
  while(rx_chunks < 5){

    /* Read data */
    osMessageQueueGet(cli_context_t.imuQueue, &imu_data, NULL, osWaitForever);

    uint16_t bytes = imu_data.raw_bytes;
    uint16_t ser_tx_bytes_idx = 0;

    /* Total bytes */
    sync_buff[0] = (uint8_t)( bytes & 0xFF);
    sync_buff[1] = (uint8_t)((bytes >> 8) & 0xFF);
    sync_buff[2] = (uint8_t)((bytes >> 16) & 0xFF);
    sync_buff[3] = (uint8_t)((bytes >> 24) & 0xFF);

    /* TX sync header for this chunk */
    UTIL_ADV_TRACE_Send(sync_buff, 4);

    /* TX on serial the new buff */
    while(ser_tx_bytes_idx < bytes){

      while (huart1.gState != HAL_UART_STATE_READY) osDelay(1);

      /* Flush on serial */
      uint16_t remaining_bytes = bytes-ser_tx_bytes_idx;
      uint16_t tx_chunck_size  = (remaining_bytes > 256) ? 256 : remaining_bytes;
      while(UTIL_ADV_TRACE_Send(&imu_data.raw_buffer_ptr[ser_tx_bytes_idx], tx_chunck_size) != UTIL_ADV_TRACE_OK) osDelay(1);

      ser_tx_bytes_idx+=tx_chunck_size;
    }

    rx_chunks++;

  }

  /* Stop calibration */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_CAL_STOP);

  return res;
}


/*
 * TODO
 */
static uint8_t IMU_get_MAG_chunk(){
  uint8_t res = 0x00;
  imu_raw_msg_t imu_data = {0};
  uint8_t sync_buff[4];
  uint8_t rx_chunks = 0x00;

  /* magic sequence */
  sync_buff[0] = 0xDE;
  sync_buff[1] = 0xAD;
  sync_buff[2] = 0xBE;
  sync_buff[3] = 0xC0;

  /* TX sync for python side */
  UTIL_ADV_TRACE_Send(sync_buff, 4);

  /* Start calibration */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_CAL_START);

  /* Read at least 5 IMU FIFOs (i.e. ~ 5*7000 bytes) */
  while(rx_chunks < 5){

    /* Wait for IMU data */
    osMessageQueueGet(cli_context_t.imuQueue, &imu_data, NULL, osWaitForever);

    /* Tx amount of bytes received from sensors */
    uint16_t bytes = imu_data.raw_bytes;
    uint16_t ser_tx_bytes_idx = 0;

    /* Total bytes */
    sync_buff[0] = (uint8_t)( bytes & 0xFF);
    sync_buff[1] = (uint8_t)((bytes >> 8) & 0xFF);
    sync_buff[2] = (uint8_t)((bytes >> 16) & 0xFF);
    sync_buff[3] = (uint8_t)((bytes >> 24) & 0xFF);

    /* TX sync header for this chunk */
    UTIL_ADV_TRACE_Send(sync_buff, 4);

    /* TX on serial the new buff */
    while(ser_tx_bytes_idx < bytes){

      while (huart1.gState != HAL_UART_STATE_READY) osDelay(1);

      /* Flush on serial */
      uint16_t remaining_bytes = bytes-ser_tx_bytes_idx;
      uint16_t tx_chunck_size  = (remaining_bytes > 256) ? 256 : remaining_bytes;
      while(UTIL_ADV_TRACE_Send(&imu_data.raw_buffer_ptr[ser_tx_bytes_idx], tx_chunck_size) != UTIL_ADV_TRACE_OK) osDelay(1);

      ser_tx_bytes_idx+=tx_chunck_size;

    }

    rx_chunks++;
  }

  /* Stop calibration */
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_CAL_STOP);

  return res;
}


/*
 * This function is called to start IMU logging.
 * The user is required to fill the start measuring hour at this stage, so different
 * sensors can be synchornized.
 */
static void start_log_menu(){

  uint8_t buf[8];
  uint8_t len = 0;
  uint8_t hh, mm, ss;

  while(1){

    CLI_Print("\r\nStart time [hh:mm:ss] \r\n");

    len = 0;
    uint8_t ch;
    while (1) {
      osMessageQueueGet(cli_context_t.serQueue, &ch, NULL, osWaitForever);
      if (ch == '\r' || ch == '\n') break;
      if (len < 8) buf[len++] = ch;
      else break;
    }

    /* Lunghezza sbagliata -> scarta subito */
    if (len != 8) {
      CLI_Print("\r\nRetry\r\n");
      continue;
    }

    /* Decode */
    hh = (buf[0] - '0') * 10 + (buf[1] - '0');
    mm = (buf[3] - '0') * 10 + (buf[4] - '0');
    ss = (buf[6] - '0') * 10 + (buf[7] - '0');

    /* Validate */
    if (buf[2] == ':' && buf[5] == ':' &&
        hh < 24 && mm < 60 && ss < 60)
    {
      break;
    }

    CLI_Print("\r\nRetry\r\n");
  }

  /* Common ref = midnight of prev day -> DAY0 s*/
  uint32_t seconds_from_midnight = (hh * 3600) + (mm * 60) + ss;

  /* Update RTC calendar with current timing */
  SysTime_t init_time = {
    .Seconds = seconds_from_midnight,
    .SubSeconds = 0
  };

  SysTimeSet(init_time);

  /* Start actual log process */
  CLI_Print("\r\nStarting logging...\r\n");
  ui_on = false;
  osThreadFlagsSet(cli_context_t.imuTaskHandle, IMU_THREAD_FLAG_START_LOGGING);
}


