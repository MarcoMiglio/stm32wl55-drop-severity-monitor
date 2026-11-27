/*
 * imu_calib.h
 *
 *  Created on: 16 giu 2026
 *      Author: marcomiglio
 */

#ifndef INC_IMU9DOF_APP_CODE_IMU_CALIB_H_
#define INC_IMU9DOF_APP_CODE_IMU_CALIB_H_


#include "flash_if.h"
#include "stdint.h"

/*-------------------------------------------*/
/* NVM data storage for calibration results  */
/*-------------------------------------------*/

#define IMU_CALIB_NVM_ADDRESS (0x0803F800u)
#define CALIB_MAGIC_WORD 0x43414C31


/*-------------------------------------------*/
/* Structures and handlers                   */
/*-------------------------------------------*/

/*
 * Struct for receiving calibration results for XL
 */
typedef struct __attribute__((packed)) {
    int16_t offset_xl;
    float gain_xl;
    int16_t offset_gy_x;
    int16_t offset_gy_y;
    int16_t offset_gy_z;
} calib_packet_t; /* (20 bytes) */

typedef struct __attribute__((packed)) {
    float offset[3];  // Hard-Iron (x, y, z)
    float W[3][3];    // Soft-Iron (Matrix 3x3)
} mag_calib_packet_t; /* 48 bytes */


/* Struct of 32-bytes for NVM */
typedef struct {
    uint32_t magic_word;
    int16_t acc_off_x;
    int16_t acc_off_y;
    int16_t acc_off_z;
    uint16_t _pad1;
    float acc_gain_x;
    float acc_gain_y;
    float acc_gain_z;
    int16_t gy_off_x;
    int16_t gy_off_y;
    int16_t gy_off_z;
    uint16_t _pad2;
    float mag_offset[3];      /* Hard-Iron */
    float mag_matrix[3][3];   /* Soft-Iron */
} __attribute__((aligned(8))) nvm_calib_t;

extern nvm_calib_t sys_calib_data; /* THIS VARIABLE MUST BE GLOBAL -> Shared between all tasks */



// Used to share calibration parameters between IMU and processing task
typedef struct {
   uint8_t freq_fine_raw;

   uint8_t xl_bdr_idx;  // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_odr_xl_t struct)
   uint8_t gy_bdr_idx;  // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_odr_g_t  struct)

   uint8_t xl_fs_idx;   // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_fs_xl_t struct)
   uint8_t gy_fs_idx;   // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_fs_g_t struct)

   uint8_t mg_odr_idx;  // raw idx as per lis2mdl_reg.h file (see lis2mdl_odr_t enum)
   uint8_t mg_bdr_idx;  // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_shub_odr_t enum)

   uint8_t wkup_th;     // Filter Threshold = THIS VAL / (256 / Full scale XL)
   uint8_t wkup_time;   // wake-up time threshold 1 LSB = 1/XL_ODR
   uint8_t sleep_time;  // stationary time threshold (1 LSB = 512/104 s)

   uint16_t tilt_time;  // Tilt timeout to consider system still rolling

   uint16_t gyr_read_period_ms;	// Read interval to check STOP condition
   uint8_t  gyr_off_th_dps;			// Below this threshold we increase the turn off CNT (we're entering a stop sequence)
   uint16_t gyr_off_cnt_th;			// This amount of consecutive samples below 'gyr_off_th_dps' is required to confirm a STOP
} ImuCalibParams_t;


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

void Init_NVM_IMU_Calib();
bool Load_Calib_From_Flash(void);
void Save_Calib_To_Flash(void);


#endif /* INC_IMU9DOF_APP_CODE_IMU_CALIB_H_ */
