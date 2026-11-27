/*
 * sd_app.c
 *
 *  Created on: 18 mag 2026
 *      Author: marcomiglio
 */


#include "sd_app.h"


/*-----------------------------------------------------------------------*/
/* Hardware handlers and variables                                       */
/*-----------------------------------------------------------------------*/

/* Os IDs */
static osMutexId_t sd_spi_mutex_id;


/*-----------------------------------------------------------------------*/
/* Internal handlers                                                     */
/*-----------------------------------------------------------------------*/

/*
 * FatFS variables for SD support
 *
 * !!! DECLARE FTAFS ONLY HERE !!!
 * Other files should point to it using extern!
 */
FATFS *FS_Ptr;

// DEBUG sd-err
//uint32_t err_present = 0;

/*-----------------------------------------------------------------------*/
/* Static Function APIs                                                  */
/*-----------------------------------------------------------------------*/
static uint8_t writeToSD(const char* filename, uint8_t *buff, uint32_t buff_len);
static uint8_t readFromSD(const char* filename, uint8_t *buff, uint16_t max_read, uint32_t* read_bytes);


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * Link SD related variables
 *
 * @param  osMutexId_t sd_spi_mutex - SD mutex
 *
 * @return uint8_t     0 if no error
 */
uint8_t sdInit(osMutexId_t sd_spi_mutex){
  uint8_t ret = 0x00;

  /* Link SD related OS control functions */
  sd_spi_mutex_id = sd_spi_mutex;

  return ret;
}


/*
 * TODO
 */
uint8_t sdTaskHandle(sd_raw_msg_t sd_msg){
  uint32_t ret = 0x00;

  /* Try taking control over SD */
//  uint32_t t0 = osKernelGetTickCount(); // DEBUG sd-err
  ret = TakeSDControl(sd_spi_mutex_id, osWaitForever);

//  // DEBUG sd-err
//  if(ret != FR_OK) {
//    err_present |= (ret >> 24);
//  }

  /* SD Write operation pending */
  if(sd_msg.op_code == SD_CMD_WRITE_RAW){

    ret = writeToSD("data.bin", sd_msg.buffer_ptr, sd_msg.bytes_len_write);

//    // DEBUG sd-err
//    uint32_t t_write = osKernelGetTickCount() - t0;
//
//    if(ret != FR_OK) {
//      err_present |= ret;
//    }
//
//    uint32_t rec[8] = { sd_msg.batch_seq, sd_msg.bytes_len_write, sd_msg.tick_pp_buff, sd_msg.process_time, sd_msg.rtc_s,
//                        osKernelGetTickCount(), err_present, t_write};
//    writeToSD("meta.bin", (uint8_t*)rec, sizeof(rec));

  } else if (sd_msg.op_code == SD_CMD_WRITE_RES){
    ret = writeToSD("res.bin", sd_msg.buffer_ptr, sd_msg.bytes_len_write);

//    // DEBUG sd-err
//    if(ret != FR_OK) {
//      err_present |= ret;
//    }

  } else if (sd_msg.op_code == SD_CMD_READ){
    ret = readFromSD("res.bin", sd_msg.buffer_ptr, sd_msg.max_bytes_len, sd_msg.bytes_len);
  } else {
    // RFU...
  }

  /* Release SD control for other tasks */
  ret |= ReleaseSDControl(sd_spi_mutex_id);

//  // DEBUG sd-err
//  if(ret != FR_OK) {
//    err_present |= (ret >> 24);
//  }

  return ret;
}

/*-----------------------------------------------------------------------*/
/* Static Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static uint8_t writeToSD(const char* filename, uint8_t *buff, uint32_t buff_len){
  uint8_t stat = 0x00;

  //some variables for FatFss
  FRESULT fres; //Result after operations

  /* Open file for writing */
  fres = f_open(&global_sd_fil, filename, FA_WRITE | FA_OPEN_APPEND);
  if(fres != FR_OK) {
    return fres;
  }

  /* Write whole buffer */
  UINT bytesWrote;
  fres = f_write(&global_sd_fil, buff, buff_len, &bytesWrote);
  if(fres != FR_OK) {
    return fres;
  }


  /* Close the file */
  fres = f_close(&global_sd_fil);
  if(fres != FR_OK) {
    return fres;
  }


  return fres;
}

/*
 * TODO
 */
static uint8_t readFromSD(const char* filename, uint8_t *buff, uint16_t max_read, uint32_t* read_bytes){
  uint8_t stat = 0x00;

  //some variables for FatFss
  FRESULT    fres;      //Result after operations
  UINT       bytes_read;

  /* Try to open in read mode */
  fres = f_open(&global_sd_fil, filename, FA_READ);

  /* File not available yet -> No bytes to read */
  if(fres == FR_NO_FILE) {
    *read_bytes = 0;
    return 0;
  }

  /* Align reading point to current value */
  fres = f_lseek(&global_sd_fil, *read_bytes);

  /* Try reading specified amount of bytes */
  fres = f_read(&global_sd_fil, buff, max_read, &bytes_read);
  if (fres != FR_OK) stat = 3;
  else {
    *read_bytes = (uint32_t)bytes_read;
  }

  /* Always close fil before quitting */
  f_close(&global_sd_fil);


  return stat;
}

