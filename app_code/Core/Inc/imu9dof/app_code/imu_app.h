/*
 * imu_app.h
 *
 *  Created on: 8 apr 2026
 *      Author: LabMeas
 */

#ifndef INC_IMU9DOF_APP_CODE_IMU_APP_H_
#define INC_IMU9DOF_APP_CODE_IMU_APP_H_

/*
 * Add includes
 */
//#include "sd_service.h"   // Support for RTOS queue
#include "imu_app_msgs.h"   // Support for RTOS queue IMU -> processing task
#include "bus_if.h"				  // Interface support
#include "lis2mdl_reg.h"	  // Support for LIS2MDL MAGNETOMETER
#include "lsm6dsox_reg.h"   // Support for LSM6DSOX 6 DOF IMU
#include "stdbool.h"
#include "imu_calib.h"      // Support for IMU configuration setup


// TODO remove here (debug)
#include "stm32_systime.h"

/*-----------------------------------------------------------------------*/
/* User variables                                                        */
/*-----------------------------------------------------------------------*/

/* FIFO Buffer management */
#define IMU_FIFO_PINGPONG_BUFF_SIZE 2 * (7*512)  // Size for each PP buff (7*512 = MAX bytes in the FIFO)
#define IMU_FIFO_WTM_TH 7*65                     // Threshold for water mark level in FIFO
#define IMU_FIFO_TIMESTAMP_SIZE 7                // How many bytes needed to log timestamp at the end of motion



/* IMU Power status */
typedef enum {
	IMU_STATUS_OFF,		      // IMU Off -> Both ACCEL and GYRO in shunt down
	IMU_STATUS_ULP,    	    // IMU ULP -> ULP bit set, ACCEL ON, GYRO OFF
	IMU_STATUS_HP,			    // IMU HP  -> Full performance mode
	IMU_STATUS_CALIB_ENTER, // Prepare IMU for calibration
	IMU_STATUS_CALIB_STOP,  // IMU in calib mode -> waiting for commands
	IMU_STATUS_CALIB_MEAS,  // IMU in calib mode -> measuring
} IMU_Status;

/*
 * IMU context handler
 */
typedef struct {
	bool is_tilt_on;						// Tilt detection timer is not running
	bool is_gyro_on;						// GYRO activity ON (1 - sys must be maintained active) / OFF (0 - device can be turned off)
	bool is_wkup_on;						// 1: sleep_change detected (next change will be Stationary) | 0: system at rest (next change is for wake up)
	IMU_Status curr_op_mode;

	uint32_t gyro_off_cnt;			// CNT incremented every time any GYR axis is below the SLEEP threshold
	bool gyr_moving;     				// This flag becomes false any time the GYRO stays below the specified threshold for the required amount of time

	bool suspend_req;           // Track if suspend req. was received

	// Needed to skip dummy ODR update (skip updates trying to impose the same identical value)
	lsm6dsox_odr_xl_t xl_odr;		// current ODR for accel.
	lsm6dsox_odr_g_t  gy_odr;		// current ODR for gyro.
} IMU_PWR_Context_t;

// To be implemented if user wants to use GYROSCOPE to evaluate rest condition
typedef float (*IMU_GyroNormDps)(const int16_t raw[3]);

/*
 * OS interface between IMU and other TASKS
 */

// To be implemented if user want to log RTC time stamp at the end of motion activity
typedef void (*imu_log_rtc_t)(uint8_t* buffer_ptr);

// To be implemented if user needs timing associated to the trigger window
typedef bool (*imu_log_impact_timestamp)(uint32_t imu_raw_timestamp);

typedef struct {
  osThreadId_t        task_handle;      // IMU task handler
  osThreadId_t        ser_task_handle;  // Serial task handler
  osTimerId_t         task_timer;       // timer handler for Tilt INT
  osTimerId_t         gyr_off_timer;    // timer handler for Gyr INT
  osSemaphoreId_t     dma_sem;          // Hardware SEM for DMA
  osMessageQueueId_t  fifo_queue;       // Qeueue linkng This Taks -> processing task

  imu_log_rtc_t rtc_callback;
  imu_log_impact_timestamp get_impact_ts;
} IMU_Os_Context_t;


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

int32_t IMU_Init(IMU_Os_Context_t imu_os_context, ImuCalibParams_t *imu_calib);

int32_t IMU_handle_Evt(uint32_t osFlags);

/* HARDWARE Callbacks (to be linked in main.c peripheral callbacks) */
void IMU_Irq_Handler(void);


#endif /* INC_IMU9DOF_APP_CODE_IMU_APP_H_ */
