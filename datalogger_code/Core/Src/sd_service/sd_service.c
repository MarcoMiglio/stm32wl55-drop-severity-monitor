/*
 * sd_service.c
 *
 *  Created on: 11 mag 2026
 *      Author: marcomiglio
 */

#include "sd_service.h"


/*-----------------------------------------------------------------*/
/* Variables                                                       */
/*-----------------------------------------------------------------*/

FATFS FatFs;          // Fatfs handle (this must be global)
FIL global_sd_fil;    //File handle (global since ONLY ONE FILE IS OPEN AT GIVEN TIME)

/*
 *  Buffer used for reading (LoRa and SER CLI exclude each other during operation)
 *  --> Use single buff to save up RAM memory
 */
uint8_t sd_read_buff[SD_READ_BUFF_SIZE];

/*-----------------------------------------------------------------*/
/* Public Functions                                                */
/*-----------------------------------------------------------------*/

/*
 * TODO
 *
 * @return SD status: - 0 if no errors
 *                    - 1 if SD busy and mutex was not taken
 *                    - 2 mount error on SD card
 */
uint8_t TakeSDControl(osMutexId_t mutex_id, uint32_t timeout_os_ticks){
  uint8_t stat = 0;
  FRESULT fres; //Result after operations

  /* Take control over SD peripheral */
  if (osMutexAcquire(mutex_id, timeout_os_ticks) != osOK) {
    return 1;
  }

  /* SPI in use -> Prevent STOP modes while DMA running */
  vUlpOnPeripheralsActive(ulpPERIPHERAL_SPI2_XFER);

  /* Ensure SPI is running */
  MX_SPI2_Init();

  /* Bring CS back HIGH before turning on SD again */
  HAL_GPIO_WritePin(SD_SPI_CS_GPIO_Port, SD_SPI_CS_Pin, GPIO_PIN_SET);

  /* Power SD Card */
  HAL_GPIO_WritePin(BUCK_CTRL_GPIO_Port, BUCK_CTRL_Pin, GPIO_PIN_SET);
  osDelay(5);

  //Open the file system
  fres = f_mount(&FatFs, "", 1); //1=mount now
  if (fres != FR_OK) return 2;

  return stat;
}

/*
 * TODO
 *
 * @return status: - 0 if no errors
 *                 - RFU...
 */
uint8_t ReleaseSDControl(osMutexId_t mutex_id){
  uint8_t stat = 0;

  //We're done, so de-mount the drive
  stat |= f_mount(NULL, "", 0);
  if (stat != FR_OK) return 2;

  /* Detach existing driver */
  MX_FATFS_close_drv();

  /* re-attach new driver for next initialization */
  MX_FATFS_Init();

  /* SPI JOB done, sleep enabled again */
  vUlpOnPeripheralsInactive(ulpPERIPHERAL_SPI2_XFER);

  /* Turn off VDDSD from DCDC buck */
  HAL_GPIO_WritePin(BUCK_CTRL_GPIO_Port, BUCK_CTRL_Pin, GPIO_PIN_RESET);

  /* Avoid supplying SD card through protection diodes */
  if(HAL_SPI_DeInit(&SD_SPI_HANDLE) != HAL_OK) while(1);
  HAL_GPIO_WritePin(SD_SPI_CS_GPIO_Port, SD_SPI_CS_Pin, GPIO_PIN_RESET);

  /* Release mutex */
  osMutexRelease(mutex_id);

  /* Avoid immediate power up after this cycle */
  osDelay(5);

  return stat;
}












