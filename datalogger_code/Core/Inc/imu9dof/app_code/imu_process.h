/*
 * imu_process.h
 *
 *  Created on: 19 mag 2026
 *      Author: marcomiglio
 */

#ifndef INC_IMU9DOF_APP_CODE_IMU_PROCESS_H_
#define INC_IMU9DOF_APP_CODE_IMU_PROCESS_H_


#include "main.h"
#include "cmsis_os2.h"
#include "imu_app_msgs.h" // Support for OS queue message types

#include "systime.h"      // Support for timing

#include "stdbool.h"

#include "math.h"         // support for float operations

#include "imu_calib.h"    // access to NVM for calib params

#include "Fusion.h"       // Include support for Fusion algorithm

/*-----------------------------------------------------------------------*/
/* Constants                                                             */
/*-----------------------------------------------------------------------*/

/* Define structure for the results */


/* Sync chars */
#define RES_SYNC_BYTES     0xDEADBEAF
#define RES_SYNC_BYTES_POS 0
#define RES_SYNC_BYTES_LEN 4

/* Timestamps */
// Motion Start time from midnight of day0 (in SECONDS!!!)
#define RES_STOP_TIME_POS (RES_SYNC_BYTES_POS + RES_SYNC_BYTES_LEN)
#define RES_STOP_TIME_BYTES_LEN 3

// Motion duration (in ms)
#define RES_MOT_TIME_DUR_POS (RES_STOP_TIME_POS + RES_STOP_TIME_BYTES_LEN)
#define RES_MOT_TIME_DUR_BYTES_LEN 2

/* Peak accel */
#define RES_PEAK_XL_POS (RES_MOT_TIME_DUR_POS + RES_MOT_TIME_DUR_BYTES_LEN)
#define RES_PEAK_XL_BYTES_LEN 2

/* Peak GYRO */
#define RES_PEAK_GY_POS (RES_PEAK_XL_POS + RES_PEAK_XL_BYTES_LEN)
#define RES_PEAK_GY_BYTES_LEN 2

/* E_proxy XL */
#define RES_XL_EPROXY_POS (RES_PEAK_GY_POS + RES_PEAK_GY_BYTES_LEN)
#define RES_XL_EPROXY_BYTES_LEN 4

/* E_proxy GY */
#define RES_GY_EPROXY_POS (RES_XL_EPROXY_POS + RES_XL_EPROXY_BYTES_LEN)
#define RES_GY_EPROXY_BYTES_LEN 4

/* ROT ANGLE */
#define RES_TOTAL_ROT_ANGLE_POS (RES_GY_EPROXY_POS + RES_GY_EPROXY_BYTES_LEN)
#define RES_TOTAL_ROT_ANGLE_BYTES_LEN 2

/* NET ROT ANGLE */
#define RES_NET_ROT_ANGLE_POS (RES_TOTAL_ROT_ANGLE_POS + RES_TOTAL_ROT_ANGLE_BYTES_LEN)
#define RES_NET_ROT_ANGLE_BYTES_LEN 2

/* EARTH-UP Direction*/
#define RES_EARTH_UP_DIR_POS (RES_NET_ROT_ANGLE_POS + RES_NET_ROT_ANGLE_BYTES_LEN)
#define RES_EARTH_UP_DIR_BYTES_LEN 6

/* EARTH-NORTH Direction*/
#define RES_EARTH_NORTH_DIR_POS (RES_EARTH_UP_DIR_POS + RES_EARTH_UP_DIR_BYTES_LEN)
#define RES_EARTH_NORTH_DIR_BYTES_LEN 6

/* CRC */
#define RES_CRC_POS (RES_EARTH_NORTH_DIR_POS + RES_EARTH_NORTH_DIR_BYTES_LEN)
#define RES_CRC_BYTES_LEN 4

/* Total bytes for motion sequence */
#define RES_BUFF_TOTAL_LEN (RES_SYNC_BYTES_LEN + RES_STOP_TIME_BYTES_LEN + RES_MOT_TIME_DUR_BYTES_LEN + RES_PEAK_XL_BYTES_LEN + \
                            RES_PEAK_GY_BYTES_LEN + RES_XL_EPROXY_BYTES_LEN + RES_GY_EPROXY_BYTES_LEN + RES_TOTAL_ROT_ANGLE_BYTES_LEN + \
														RES_NET_ROT_ANGLE_BYTES_LEN + RES_EARTH_UP_DIR_BYTES_LEN + RES_EARTH_NORTH_DIR_BYTES_LEN + \
														RES_CRC_BYTES_LEN)

/* Ping Poing Buff size */
#define RESULT_PINGPONG_BUFF_SIZE RES_BUFF_TOTAL_LEN*10

/*
 * FIFO Length -> Ensure it can host >= MAX_BDR / MIN_BDR samples
 * (dependent on Batching data rate in FIFO of different sensors)
 */
#define PROCESS_FIFO_LEN 40


/*-----------------------------------------------------------------------*/
/* User variables                                                        */
/*-----------------------------------------------------------------------*/

// ============================ OS CONTEXT ==============================
typedef struct {
  osMessageQueueId_t sd_queue;        // Communicate with SD task for writing processing results
  osThreadId_t       imu_proc_task;   // RFU...
} ImuProcess_Os_Context_t;


// ================== FIFO (Handling of IMU samples) ====================

// Struct to host both accel and gyro samples
typedef struct {
  int16_t x;
  int16_t y;
  int16_t z;
  uint32_t raw_time;
} SensorSample_t;

// FIFO used to store samples during "time-matching" operations
typedef struct {
  SensorSample_t buffer[PROCESS_FIFO_LEN];
  uint8_t head;  // Write IDX
  uint8_t tail;  // Read IDX
  uint8_t count; // Number of elements
} SampleFifo_t;

// Struct to identigy bits in cfg-change pkts
typedef struct __attribute__((packed)) {
  uint8_t tag;        // chunk[0] - TAG
  uint8_t x_l;        // chunk[1] - SKIP

  // --- FIFO_DATA_OUT_X_H (chunk[2]) ---
  uint8_t lpf1_sel_g : 1; // Bit 0
  uint8_t ftype      : 3; // Bit 1-3
  uint8_t g_hm_mode  : 1; // Bit 4
  uint8_t fs_125     : 1; // Bit 5
  uint8_t fs_g       : 2; // Bit 6-7

  // --- FIFO_DATA_OUT_Y_L (chunk[3]) ---
  uint8_t lpf2_xl_en : 1; // Bit 0
  uint8_t hpcf_xl    : 3; // Bit 1-3
  uint8_t xl_hm_mode : 1; // Bit 4
  uint8_t xl_ulp_en  : 1; // Bit 5
  uint8_t fs_xl      : 2; // Bit 6-7

  // --- FIFO_DATA_OUT_Y_H (chunk[4]) ---
  uint8_t bdr_shub         : 4; // Bit 0-3
  uint8_t _reserved        : 1; // Bit 4 (Ignore/reserved for alignment)
  uint8_t ois_enabled      : 1; // Bit 5
  uint8_t gyro_startup     : 1; // Bit 6
  uint8_t fifo_compr_rt_en : 1; // Bit 7

  // --- FIFO_DATA_OUT_Z_L (chunk[5]) ---
  uint8_t odr_xl : 4; // Bit 0-3
  uint8_t odr_gy : 4; // Bit 4-7

  // --- FIFO_DATA_OUT_Z_H (chunk[6]) ---
  uint8_t bdr_xl : 4; // Bit 0-3
  uint8_t bdr_gy : 4; // Bit 4-7

} Lsm6dsoxCfgChangePkt_t;

/* Decoding for XL and GY NC PKTs */
typedef struct __attribute__((packed)) {
  uint8_t tag;   // buff[i+0]
  int16_t x;     // buff[i+1 .. i+2]
  int16_t y;     // buff[i+3 .. i+4]
  int16_t z;     // buff[i+5 .. i+6]
} Lsm6dsox_NC_XlGyPkt_t;

/* Decoding for XL and GY 2X Compressed pkts */
typedef struct __attribute((packed)) {
  uint8_t tag;     // buff[i+0]
  int8_t  dx2;     // buff[i+1]
  int8_t  dy2;     // buff[i+2]
  int8_t  dz2;     // buff[i+3]
  int8_t  dx1;     // buff[i+4]
  int8_t  dy1;     // buff[i+5]
  int8_t  dz1;     // buff[i+6]
} Lsm6dsox_2C_XlGyPkt_t;

/* Decoding for XL and GY 3X Compressed pkts */
typedef struct __attribute((packed)) {
  uint8_t tag;         // buff[i+0]

  int16_t  dx2   : 5;     // Bit 0-4
  int16_t  dy2   : 5;     // Bit 5-9
  int16_t  dz2   : 5;     // Bit 10-14
  uint16_t _res1 : 1;     // 1 Bit padding

  int16_t  dx1   : 5;     // Bit 16-20
  int16_t  dy1   : 5;     // Bit 21-25
  int16_t  dz1   : 5;     // Bit 26-30
  uint16_t _res2 : 1;     // 1 Bit padding

  int16_t  dx    : 5;     // Bit 32-36
  int16_t  dy    : 5;     // Bit 37-41
  int16_t  dz    : 5;     // Bit 42-46
  uint16_t _res3 : 1;     // 1 Bit padding
} Lsm6dsox_3C_XlGyPkt_t;

/* Decoding for XL and GY NC PKTs */
typedef struct __attribute__((packed)) {
  uint8_t tag;   // buff[i+0]
  int16_t x;     // buff[i+1 .. i+2]
  int16_t y;     // buff[i+3 .. i+4]
  int16_t z;     // buff[i+5 .. i+6]
} Lsm6dsox_SHUB0Pkt_t;

/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

uint8_t init_processing_task(ImuProcess_Os_Context_t os_context);
void imu_log_rtc(uint8_t* buffer_ptr);
uint8_t handle_imu_data_batch(imu_raw_msg_t imu_data);

float IMU_Processing_GyroNormDps(const int16_t raw[3]);

#endif /* INC_IMU9DOF_APP_CODE_IMU_PROCESS_H_ */
