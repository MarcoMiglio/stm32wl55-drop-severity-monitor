/*
 * imu_calib.c
 *
 *  Created on: 16 giu 2026
 *      Author: marcomiglio
 */


#include "imu_calib.h"


/*-----------------------------------------------------------------------*/
/* Private constants                                                     */
/*-----------------------------------------------------------------------*/

static uint8_t FLASH_RAM_buffer[FLASH_IF_BUFFER_SIZE];

/*-----------------------------------------------------------------------*/
/* GLOBAL NVM RAM Copy                                                   */
/*-----------------------------------------------------------------------*/

nvm_calib_t sys_calib_data = {0};

/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * Allocata RAM buffer required to modify FLASH memory pages.
 * (Every time you access FLASH, an entire page must be read first - 2048 bytes needed)
 */
void Init_NVM_IMU_Calib(){
  FLASH_IF_Init(FLASH_RAM_buffer);
}

/*
 * Load calibration values stored in memory during one of the previous cycles.
 *
 * @return true if memeory region is correctly initialized - i.e. magic word is valid
 */
bool Load_Calib_From_Flash(void) {
  FLASH_IF_Read((void *)&sys_calib_data, (const void *)IMU_CALIB_NVM_ADDRESS, sizeof(sys_calib_data));

  if (sys_calib_data.magic_word == CALIB_MAGIC_WORD) {
    return true;
  } else {
    return false;
  }
}

/*
 * Store calibration data into the dedicated memory region.
 * This function will simply copy sys_calib_data structure in memory, it's up to
 * the user making sure the struct is reflecting current calibration values in use.
 */
void Save_Calib_To_Flash(void) {
  sys_calib_data.magic_word = CALIB_MAGIC_WORD;
  FLASH_IF_Write((void *)IMU_CALIB_NVM_ADDRESS, (const void *)&sys_calib_data, sizeof(sys_calib_data));
}
