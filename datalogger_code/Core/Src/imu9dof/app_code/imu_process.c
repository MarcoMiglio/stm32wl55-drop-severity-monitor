/*
 * imu_process.c
 *
 *  Created on: 19 mag 2026
 *      Author: marcomiglio
 */


#include <FusionAhrs.h>
#include <FusionBias.h>
#include <FusionConvention.h>
#include <FusionMath.h>
#include <FusionModel.h>
#include <imu_process.h>
#include <stm32_systime.h>
#include <stm32wlxx_hal_crc.h>
#include <sys/_stdint.h>

/*-----------------------------------------------------------------------*/
/* Private constants                                                     */
/*-----------------------------------------------------------------------*/

/* Look-up table to map BDR frequencies and XL and GY conversion factors */
static const struct
{
  uint16_t bdr_acc[16];
  uint16_t bdr_gyr[16];
  uint16_t bdr_vsens[16];
  uint16_t bdr_shub[16];
  uint16_t dtime[16];
  uint16_t xl_scale[4];
  uint16_t gy_scale[7];
  float    raw_to_mg[4];
  float    raw_to_dps[7];
} device_map =
{
  .bdr_acc = { 0, 13, 26, 52, 104, 208, 416, 833, 1666, 3333, 6666, 0, 0, 0, 0, 0 },  // in Hz
  .bdr_gyr = { 0, 13, 26, 52, 104, 208, 416, 833, 1666, 3333, 6666, 0, 0, 0, 0, 0 },  // in Hz
  .bdr_vsens = { 0, 13, 26, 52, 104, 208, 416, 0, 0, 0, 0, 0, 0, 0, 0, 0 },
  .bdr_shub  = { 104, 52 , 26, 13, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0},               // SHUB in Hz
  .dtime = { 0, 3072, 1536, 768, 384, 192, 96, 48, 24, 12, 6, 24576, 0, 0, 0, 0 },    // raw CNTs
  .xl_scale = { 2, 16, 4, 8 },                     // in g
  .gy_scale = { 250, 125, 500, 0, 1000, 0, 2000 }, // in dps
  .raw_to_mg  = { 0.061, 0.488, 0.122, 0.244 },    // in mg
  .raw_to_dps = { 0.00875, 0.004375, 0.01750, 0, 0.035, 0, 0.070 },   // in dps
};

/* FIFO PKT TAGs */
#define TAG_GY_NC         (0x01u)
#define TAG_XL_NC         (0x02u)
#define TAG_TS            (0x04u)
#define TAG_CFG_CHANGE    (0x05u)
#define TAG_XL_NC_T_2     (0x06u)
#define TAG_XL_NC_T_1     (0x07u)
#define TAG_XL_2C         (0x08u)
#define TAG_XL_3C         (0x09u)
#define TAG_GY_NC_T_2     (0x0Au)
#define TAG_GY_NC_T_1     (0x0Bu)
#define TAG_GY_2C         (0x0Cu)
#define TAG_GY_3C         (0x0Du)
#define TAG_SHUB0         (0x0Eu)
#define TAG_SHUB_NACK     (0x19u)
#define TAG_EOS           (IMU_MARKER_TAG_RTC)



/*-----------------------------------------------------------------------*/
/* Hardware/RTOS handlers and variables                                       */
/*-----------------------------------------------------------------------*/

extern CRC_HandleTypeDef hcrc; // CRC calculation for Processing results (Buff with results will be TX via LWN)

static osMessageQueueId_t sd_msg_queue;


/*-----------------------------------------------------------------------*/
/* Internal handlers                                                     */
/*-----------------------------------------------------------------------*/

// ==================== IMU FIFO DECODING =======================

static SampleFifo_t XL_FIFO = {0}; // ACCEL Fifo (temporary to align accel samples with other sensors)
static SampleFifo_t GY_FIFO = {0}; // GYRP Fifo (temporary to align gyro samples with other sensors)
static SampleFifo_t MG_FIFO = {0}; // MAG Fifo (temporary to align mag samples with other sensors)

static SensorSample_t last_processed_xl = {0}; // Last Processed XL value -> use in processing results in case of missing samples?
static SensorSample_t last_processed_gy = {0}; // Last Processed GY value -> use in processing results in case of missing samples?
static SensorSample_t last_processed_mg = {0}; // Last Processed MAG value -> use in processing results in case of missing samples?
static uint32_t last_processed_Ts = 0;         // Needed to determine if there's an hole in the processing results
static uint32_t last_processed_Ts_valid = 0;   // At 1st cycle last_processed_Ts is not valid yet (use default dT)

static bool reset_stability_timers = false;  // avoid misinterpreting results in case of time stamp rollover
static uint32_t last_EOS_OS_Tick = 0;

static uint32_t curr_Ts        = 0;          // (RAW VAL.) current valid timestamp derived from sensor FIFO
static bool     Ts_valid       = false;      // Flag if the FIFO scanner has already matched a valid timestamp in the sequence
static uint8_t  oldTagCNT      = 0;          // Needed to detect if last decompressed PKT belongs to the same time frame
static uint16_t time_cnts      = 0;          // IMU timestamp RAW CNTs to complete a dT between two FIFO samples

static bool       xl_skept_mot2ulp = false;  // flag is stability time for XL was requested by HW CMD (Dominates over SW requests)
static bool       xl_skip_next   = false;    // flag if Ts is needed to stabilize XL
static uint32_t   xl_stable_time = 0;        // (RAW VAL.) Next timestamp in which accelerometer will be stable (after PWR state change)
static bool       xl_has_anchor  = false;    // A non-compressed (NC) XL is needed to decompress compressed data
static SensorSample_t last_nc_xl = {0};      // Last decompressed XL value -> can be used as reference fpr decompressing other samples

static bool       gyro_skip_next = false;    // Skip spurious samples until GY becomes stable
static bool       gyro_on        = 0;        // Flag if GY has reached stable state after power up
static bool       gy_has_anchor  = false;    // A non-compressed (NC) GY is needed to decompress compressed data
static SensorSample_t last_nc_gy = {0};      // Last decompressed GY value -> can be used as reference fpr decompressing other samples

static bool       mag_skip_next   = false;    // flag if Ts is needed to stabilize MAG
static uint32_t   mag_stable_time = 0;        // (RAW VAL.) Next timestamp in which magnetometer will be stable (after PWR state change)
static bool       mag_on          = 0;        // Flag if MAG has reached stable state after power up


// ================= PROCESSING RESULTS =====================

static uint8_t  res_buff1[RESULT_PINGPONG_BUFF_SIZE];
static uint8_t  res_buff2[RESULT_PINGPONG_BUFF_SIZE];
static uint8_t* current_write_buff = res_buff1;
static uint16_t pp_buff_space_left = RESULT_PINGPONG_BUFF_SIZE;
static uint32_t buff_full_len;  // Keep in RAM the actual len until the target task reads the queue


/* Results from processing analysis */
static uint32_t log_timestamp;                // motion stop time (date time)




/* Keep track of IMU settings at processing side */
int8_t   freq_fine    = 0;  // RAW reg value
float    ts_fine      = 0;  // Actual conversion factor from timestamp cnts -> timestamp in seconds
uint32_t ts_fine_01us = 0;  // ts_fine expressed as integer -> faster runtime execution (0.1 us precision!)

uint16_t bdr_acc   = 0;  // in Hz
uint16_t bdr_gyr   = 0;  // in Hz
uint16_t bdr_mag   = 0;  // in Hz
uint16_t xl_scale  = 0;  // in g
uint16_t gy_scale  = 0;  // in dps
float    xl_sens   = 0;  // raw to mg  (according to "ideal" datasheet values)
float    gy_sens   = 0;  // raw to dps (according to "ideal" datasheet values)

const float mag_sens = 1.5; // In milli Gauss


// ================= FUSION LIBRARY VARIABLES =====================

// Calibration parameters (actual calibration data in the initializatin code)
FusionMatrix gyroscopeMisalignment = {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
FusionVector gyroscopeSensitivity = {{1.0f, 1.0f, 1.0f}};
FusionVector gyroscopeOffset = {{0.0f, 0.0f, 0.0f}};

FusionMatrix accelerometerMisalignment = {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
FusionVector accelerometerSensitivity = {{1.0f, 1.0f, 1.0f}};
FusionVector accelerometerOffset = {{0.0f, 0.0f, 0.0f}};

FusionMatrix softIronMatrix = {{1.0f, 0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f, 1.0f}};
FusionVector hardIronOffset = {{0.0f, 0.0f, 0.0f}};

// Instantiate AHRS algorithm
FusionAhrs ahrs;

// Instantiate bias algorithm
FusionBias bias;


/*-----------------------------------------------------------------------*/
/* Static Function APIs                                                  */
/*-----------------------------------------------------------------------*/


/*
 * Support for fifo scanner and time matching of pkts
 */
static uint8_t process_data_batch(uint8_t *buff, uint16_t buff_len);
bool process_data(SensorSample_t xl_sample, SensorSample_t gy_sample, SensorSample_t mg_sample, uint32_t target_time);
static osStatus_t save_processingResults();
static osStatus_t flush_resBuffers();

/*
 * Support for processing functions
 */
static inline uint32_t int_sqrt(uint32_t val);


/*
 * FIFO Functions
 */
static void fifo_init(SampleFifo_t *f);
static bool fifo_is_empty(SampleFifo_t *f);
static bool fifo_is_full(SampleFifo_t *f);
static bool fifo_push(SampleFifo_t *f, SensorSample_t data);
static bool fifo_pop(SampleFifo_t *f, SensorSample_t *data);
static bool fifo_peek(SampleFifo_t *f, SensorSample_t *data);



/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/


/*
 * Norm of the calibrated angular rate [dps] from a raw sample.
 * Same calibration used by process_data(), exposed for the
 * out-of-FIFO polling done by the power FSM.
 */
float IMU_Processing_GyroNormDps(const int16_t raw[3])
{
  FusionVector gyroscope;

  gyroscope.axis.x = (float)raw[0];
  gyroscope.axis.y = (float)raw[1];
  gyroscope.axis.z = (float)raw[2];

  gyroscope = FusionModelInertial(gyroscope,
                                  gyroscopeMisalignment,
                                  gyroscopeSensitivity,
                                  gyroscopeOffset);

  return FusionVectorNorm(gyroscope);
}


/*
 * This function logs the current RTC time (seconds wrt the midnight of the starting
 * day) in the EOS tag.
 * Needed to have absolute time reference for the motion sequences.
 *
 * The function is automatically called by the imu_app when end of motion is detected.
 *
 * @param uint8_t* buffer_ptr buff in which the timestamp will be attached to.
 */
void imu_log_rtc(uint8_t* buffer_ptr){
  SysTime_t currentTime = SysTimeGet();
  uint32_t stop_time = currentTime.Seconds;

  /* Tag to identify user RTC TS within IMU FIFO */
  buffer_ptr[0] = ((IMU_MARKER_TAG_RTC & 0x1F) << 3);

  /* Save TS using big endian format */
  buffer_ptr[1] = (uint8_t)((stop_time >> 24) & 0xFF);
  buffer_ptr[2] = (uint8_t)((stop_time >> 16) & 0xFF);
  buffer_ptr[3] = (uint8_t)((stop_time >> 8)  & 0xFF);
  buffer_ptr[4] = (uint8_t) (stop_time & 0xFF);

  /* Fill with zeros */
  buffer_ptr[5] = 0x00;
  buffer_ptr[6] = 0x00;
}


/*
 * init processing variables.
 *
 *
 * @param ImuProcess_Os_Context_t os_context : os variables needed to communicate between different tasks
 *
 * @return 0x00 if no errors occured.
 */
uint8_t init_processing_task(ImuProcess_Os_Context_t os_context){
  uint8_t ret = 0x00;

  /* Init local FIFOs */
  fifo_init(&XL_FIFO);
  fifo_init(&GY_FIFO);

  /* Context for OS handlers */
  // SD write RES
  sd_msg_queue = os_context.sd_queue;

  /* Prepare Flash IF */
  Init_NVM_IMU_Calib();

  /* Read last calib session */
  bool res = Load_Calib_From_Flash();

  // Others??? RFU...

  return ret;
}

/*
 * Main handler for processing results:
 *
 * - IMU_EVT_START used to track motion start (stary internal timers)
 * - IMU_EVT_STOP  used to track motion stop
 * - IMU_FIFO_RAW_DATA_RDY triggered when FIFO data batch is ready to be processed
 * - IMU_OP_CALIB_PARAMS triggered when IMU changes some of its parameters (update processing task accordingly)
 *
 * @param imu_raw_msg_t imu_data used to specify operation type and pass buffers (see imu_app_msgs.h for more details
 * @return 0x00 if everything ok
 */
uint8_t handle_imu_data_batch(imu_raw_msg_t imu_data){
  uint8_t ret = 0x00;

  switch (imu_data.op_code) {

    /* New data batch ready for processing */
    case IMU_FIFO_RAW_DATA_RDY:
    {
      ret |= process_data_batch(imu_data.raw_buffer_ptr, imu_data.raw_bytes);
      break;
    }

    /* Store calibration values for the IMU */
    case IMU_OP_CALIB_PARAMS:
    {

      ImuCalibParams_t *rx_calib = (ImuCalibParams_t*)imu_data.raw_buffer_ptr;

      freq_fine    = (int8_t)rx_calib->freq_fine_raw;
      ts_fine      = 1.0f/(40000.0f * (1.0f + 0.0015f * freq_fine));
      ts_fine_01us = (uint32_t)((ts_fine * 10000000U) + 0.5f); // Runtime use integers not float!!!

      bdr_acc   = device_map.bdr_acc[rx_calib->xl_bdr_idx];
      bdr_gyr   = device_map.bdr_gyr[rx_calib->gy_bdr_idx];
      bdr_mag   = device_map.bdr_shub[rx_calib->mg_bdr_idx];

      xl_scale  = device_map.xl_scale[rx_calib->xl_fs_idx];
      gy_scale  = device_map.gy_scale[rx_calib->gy_fs_idx];

      time_cnts = device_map.dtime[rx_calib->xl_bdr_idx];

      xl_sens   = device_map.raw_to_mg[rx_calib->xl_fs_idx];
      gy_sens   = device_map.raw_to_dps[rx_calib->gy_fs_idx];

      /* FLASH calibration values */

      // Accelerometer
      accelerometerSensitivity.array[0] = sys_calib_data.acc_gain_x * xl_sens / 1000.0f;
      accelerometerSensitivity.array[1] = sys_calib_data.acc_gain_y * xl_sens / 1000.0f;
      accelerometerSensitivity.array[2] = sys_calib_data.acc_gain_z * xl_sens / 1000.0f;

      accelerometerOffset.array[0] = sys_calib_data.acc_off_x;
      accelerometerOffset.array[1] = sys_calib_data.acc_off_y;
      accelerometerOffset.array[2] = sys_calib_data.acc_off_z;

      // RFU... Misalignment Matrix

      // Gyroscope
      gyroscopeSensitivity.array[0] = gy_sens;
      gyroscopeSensitivity.array[1] = gy_sens;
      gyroscopeSensitivity.array[2] = gy_sens;

      gyroscopeOffset.array[0] = sys_calib_data.gy_off_x;
      gyroscopeOffset.array[1] = sys_calib_data.gy_off_y;
      gyroscopeOffset.array[2] = sys_calib_data.gy_off_z;

      // RFU... Misalignment Matrix

      // Magnetometer
      /* Hard and soft iron for magnetometer */
      for (uint8_t i = 0; i < 3; i++){
        hardIronOffset.array[i] = sys_calib_data.mag_offset[i];
      }

      for(uint8_t i=0; i<3; i++) {
        for(uint8_t j=0; j<3; j++) {
          softIronMatrix.array[i*3 + j] = sys_calib_data.mag_matrix[i][j];
        }
      }

      // Initialize FUSION algorithm with actual calibration values
      FusionAhrsInitialise(&ahrs);

      const FusionAhrsSettings settings = {
        .sampleRate = 1.0f/(ts_fine*time_cnts),
        .convention = FusionConventionNwu,
        .gain = 0.5f,
        .gyroscopeRange = (float) gy_scale,
        .accelerationRejection = 10.0f,
        .magneticRejection = 10.0f,
        .rejectionTimeout = 5.0f,
      };

      FusionAhrsSetSettings(&ahrs, &settings);

      // Initialize FUSION Bias algorithm
      FusionBiasInitialise(&bias);

      const FusionBiasSettings biasSettings = {
          .sampleRate = 1.0f/(ts_fine*time_cnts),
          .stationaryPeriod = 2.0f,
          .stationaryThreshold = 3.0f, // in dps
      };

      FusionBiasSetSettings(&bias, &biasSettings);

      // Initialize processing subsystem
      IMU_Metrics_Init(1.0f/(ts_fine*time_cnts));

      break;
    }

    /* IMU task is being suspended -> force saving processing results */
    case IMU_FORCE_SAVE_RESULTS:
    {
      osStatus_t stat = osOK;
      if (pp_buff_space_left < RESULT_PINGPONG_BUFF_SIZE){
        stat = flush_resBuffers();
      }

      break;
    }

    default:
      break;
  }

  return ret;
}



/*-----------------------------------------------------------------------*/
/* Static Functions                                                      */
/*-----------------------------------------------------------------------*/


/*
 * This function scans through a slice of FIFO coming from the IMU sensors.
 * The loop automatically decompresses compressed PKTs, and align them
 * to the correct time frame s.t. the processing loop can elaborate data
 * belonging to the same time slot.
 *
 * The processing func. is called HERE, since low memory footprint design
 * doesn't allow enough space for storing full buffers (i.e. processing done on
 * the flight).
 *
 * @param uint8_t *buff     pointer to imu fifo data batch to be analysed
 * @param uint16_t buff_len bytes present in this data batch
 *
 * @return uint8_t 0x00 if everything was ok.
 */
static uint8_t process_data_batch(uint8_t *buff, uint16_t buff_len){
  uint8_t ret = 0x00;
  uint16_t i = 0;

  /* process IMU FIFO data batch */
  while(i < buff_len){

    if (reset_stability_timers){
      /* This ignores stability intervals if rollover happened in the timers */
      if ((osKernelGetTickCount() - last_EOS_OS_Tick) < 1000U) reset_stability_timers = false;
    }

    /* Extract TAG and CNT */
    uint8_t   curr_tag = (buff[i] >> 3) & 0x1F;
    uint8_t currTagCNT = 0;
    bool    tag_parity = true;

    if (curr_tag == 0x1E){
      // TODO remove here -> Debug for SD metadata PKTs
      uint8_t skip = 1;

    } else if (curr_tag == TAG_EOS){ /* End of Motion sequence detected */

      /* Reset variables for next cycle and save results */

      if (xl_skip_next){
        /*
         * EOS appears between CFG-CHANGE and corresponding time stamp -> skip next 30 ms for stability
         */
        xl_stable_time = (curr_Ts + (3*time_cnts));
      } else if (!xl_skept_mot2ulp) {
        /*
         * CFG CHANGE not in FIFO at EOS -> skip next 30 ms for stability
         */
        xl_stable_time = (curr_Ts + (3*time_cnts));
      }

      /* Extract timing informations from EOS pkt */
      log_timestamp = ((uint32_t)buff[i+1] << 24) | ((uint32_t)buff[i+2] << 16) | ((uint32_t)buff[i+3] << 8) | ((uint32_t)buff[i+4]);

      /* Reset timer variables */
      oldTagCNT = 0;
      Ts_valid  = false;
      curr_Ts   = 0;

      /* Reset XL variables */
      xl_skip_next = false;
      xl_skept_mot2ulp = false;
      xl_has_anchor = false;
      last_nc_xl = (SensorSample_t){0};

      /* Reset GY variables */
      gyro_on        = 0;
      gyro_skip_next = 0;
      gy_has_anchor  = 0;
      last_nc_gy = (SensorSample_t){0};

      /* reset MAG variables */
      mag_on          = 0;
      mag_skip_next   = 0;
      mag_stable_time = 0; // can be safetly reset here: in any case at next cycle we will find a timestamp pkt before considering MAG stable

      /*
       * Next motion cycle checks for rollover (IMU timer resets after 29hh,
       * when it rolls over it risks losing "past" feeling -> So when
       * concluding an EOS check IMU timer against OS tick
       */
      reset_stability_timers = true;
      last_EOS_OS_Tick = osKernelGetTickCount();

    } else {
      /* extract timing for this pkt */
      currTagCNT = ((buff[i] & 0x06) >> 1);
      tag_parity  = ((buff[i] & 0x01));

      /* identify timing if time anchor has been defined before*/
      if ((currTagCNT != oldTagCNT) && (Ts_valid)) {
        uint8_t diff_cnt = 0;

        if (currTagCNT < oldTagCNT){
          diff_cnt = currTagCNT + 4 - oldTagCNT;
        } else {
          diff_cnt = currTagCNT - oldTagCNT;
        }

        curr_Ts += diff_cnt*time_cnts;
      }

      switch (curr_tag) {

        /* CFG CHANGE detected*/
        case TAG_CFG_CHANGE:
        {

          /* consider next 7 bytes */
          Lsm6dsoxCfgChangePkt_t *cfg_change_p = (Lsm6dsoxCfgChangePkt_t*)&buff[i];

          if(cfg_change_p->xl_ulp_en && (!cfg_change_p->xl_hm_mode)){
            /* XL entering ULP mode */
            xl_skip_next = true; // req. time for stability
            xl_skept_mot2ulp = true;
          } else if ((!cfg_change_p->xl_ulp_en) && cfg_change_p->xl_hm_mode){
            /* XL moving from ULP -> HP */
            xl_skip_next = true; // req. time for stability
            xl_skept_mot2ulp = false;
          }

          if(cfg_change_p->bdr_gy == 0x00){
            /* GY switching OFF */
            gyro_on = false;
          } else if ((!gyro_on) && (!cfg_change_p->gyro_startup)){
            /* Gyro was off and startup cpncluded -> ready to run */
            gyro_on = true;
            gyro_skip_next = true;
          }

          if((cfg_change_p->bdr_shub != 0U) && (mag_on == 0U)){
            /* Mag switching ON */
            mag_skip_next = 1U; // Flag we need a TS to wait for MAG stable
          } else if ((cfg_change_p->bdr_shub == 0U) && (mag_on == 1U)){
            /* MAG going OFF */
            mag_on = 0U;
          }

          break;
        }

        /* TIMESTAMP detected*/
        case TAG_TS:
        {
          Ts_valid = true;
          curr_Ts = ((uint32_t)(buff[i+4] << 24) |
                     (uint32_t)(buff[i+3] << 16) |
                     (uint32_t)(buff[i+2] << 8)  |
                     (uint32_t)(buff[i+1] << 0) );

          /* Extract timestamp */

          if (xl_skip_next){
            /* cfg change requested timestamp to stabilize XL */
            xl_stable_time = curr_Ts + 3*time_cnts; // skip 3 samples from XL
            xl_skip_next = false;
          } else if (reset_stability_timers){
            /* Long time elapsed since last motion sequence -> ignore stability timers */
            xl_stable_time = curr_Ts - 20*time_cnts; // Set stab. time to the past (i.e. every sample from now is valid)
          }

          if (mag_skip_next){
            mag_stable_time = (curr_Ts + (uint32_t)(600000U/ts_fine_01us)); //  raw Ts CNTs needed for 60 ms stability (MAG switch ON time)
            mag_skip_next = 0;
            mag_on = 1U;        // This is to ensure XL and GY will start waiting for MAG PKTs in the matcher loop
          }

          reset_stability_timers = false;

          break;
        }

        case TAG_XL_NC:       /* Uncompressed XL belonging to NOW) */
        case TAG_XL_NC_T_1:   /* Uncompressed XL belonging to 1 sample in the past) */
        case TAG_XL_NC_T_2:   /* Uncompressed XL belonging to 2 samples in the past) */
        {
          if (!Ts_valid) break; // Time anchor still missing -> timing undefined, we must skip!

          uint32_t multiplier = 0;
          if (curr_tag == TAG_XL_NC_T_1) {
            multiplier = 1U;
          } else if (curr_tag == TAG_XL_NC_T_2) {
            multiplier = 2U;
          }

          uint32_t time_slot_raw = curr_Ts - (multiplier*time_cnts);

          /* Extract accel values */
          Lsm6dsox_NC_XlGyPkt_t *xl_pkt = (Lsm6dsox_NC_XlGyPkt_t*)&buff[i];

          /* update NC value */
          last_nc_xl.x        = xl_pkt->x;
          last_nc_xl.y        = xl_pkt->y;
          last_nc_xl.z        = xl_pkt->z;
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          int32_t dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)){ // samples happened "-30 ms" before stability time, belong to the past
            /* If valid push in FIFO */
            fifo_push(&XL_FIFO, last_nc_xl);
          }

          xl_has_anchor = true;

          break;
        } // EOF NC XL

        /* 2X COMPRESSED XL */
        case TAG_XL_2C:
        {
          if (!Ts_valid)      break; // Time anchor still missing -> timing undefined, we must skip!
          if (!xl_has_anchor) break; // XL anchor still missing -> cannot uncompress, we must skip!

          uint32_t time_slot_raw = curr_Ts;

          /* Extract COMPRESSED accel values */
          Lsm6dsox_2C_XlGyPkt_t *xl_2c_pkt = (Lsm6dsox_2C_XlGyPkt_t*)&buff[i];

          /* update NC value for T-2 sample */
          last_nc_xl.x        += xl_2c_pkt->dx2;
          last_nc_xl.y        += xl_2c_pkt->dy2;
          last_nc_xl.z        += xl_2c_pkt->dz2;

          time_slot_raw       = curr_Ts - (2U*time_cnts);
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          int32_t dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)) fifo_push(&XL_FIFO, last_nc_xl);

          /* update NC value for T-1 sample */
          last_nc_xl.x        += xl_2c_pkt->dx1;
          last_nc_xl.y        += xl_2c_pkt->dy1;
          last_nc_xl.z        += xl_2c_pkt->dz1;

          time_slot_raw       = curr_Ts - (1U*time_cnts);
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)) fifo_push(&XL_FIFO, last_nc_xl);

          break;
        } // EOF 2C XL

        /* 3X COMPRESSED XL */
        case TAG_XL_3C:
        {
          if (!Ts_valid)      break; // Time anchor still missing -> timing undefined, we must skip!
          if (!xl_has_anchor) break; // XL anchor still missing -> cannot uncompress, we must skip!

          uint32_t time_slot_raw = curr_Ts;

          /* Extract COMPRESSED accel values */
          Lsm6dsox_3C_XlGyPkt_t *xl_3c_pkt = (Lsm6dsox_3C_XlGyPkt_t*)&buff[i];

          /* update NC value for T-2 sample */
          last_nc_xl.x        += xl_3c_pkt->dx2;
          last_nc_xl.y        += xl_3c_pkt->dy2;
          last_nc_xl.z        += xl_3c_pkt->dz2;

          time_slot_raw       = curr_Ts - (2U*time_cnts);
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          int32_t dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)) fifo_push(&XL_FIFO, last_nc_xl);

          /* update NC value for T-1 sample */
          last_nc_xl.x        += xl_3c_pkt->dx1;
          last_nc_xl.y        += xl_3c_pkt->dy1;
          last_nc_xl.z        += xl_3c_pkt->dz1;

          time_slot_raw       = curr_Ts - (1U*time_cnts);
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)) fifo_push(&XL_FIFO, last_nc_xl);

          /* update NC value for T-0 sample */
          last_nc_xl.x        += xl_3c_pkt->dx;
          last_nc_xl.y        += xl_3c_pkt->dy;
          last_nc_xl.z        += xl_3c_pkt->dz;

          time_slot_raw       = curr_Ts - (0U*time_cnts);
          last_nc_xl.raw_time = time_slot_raw;

          /* Evaluate stability condition */
          dt = time_slot_raw - xl_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((dt >= 0) || (dt < -3*time_cnts)) fifo_push(&XL_FIFO, last_nc_xl);

          break;
        } // EOF 3C XL

        case TAG_GY_NC:        /* Uncompressed GY belonging to NOW) */
        case TAG_GY_NC_T_1:    /* Uncompressed GY belonging to 1 sample in the past) */
        case TAG_GY_NC_T_2:    /* Uncompressed GY belonging to 2 samples in the past) */
        {
          if (!Ts_valid) break; // Time anchor still missing -> timing undefined, we must skip!
          if (!gyro_on)  break;

          uint32_t multiplier = 0;
          if (curr_tag == TAG_GY_NC_T_1) {
            multiplier = 1U;
          } else if (curr_tag == TAG_GY_NC_T_2) {
            multiplier = 2U;
          }

          /* Evaluate stability condition */
          if (gyro_skip_next){
            if (multiplier != 0) break;
            else gyro_skip_next = false;
          }

          uint32_t time_slot_raw = curr_Ts - (multiplier*time_cnts);

          /* Extract gyro values */
          Lsm6dsox_NC_XlGyPkt_t *gy_pkt = (Lsm6dsox_NC_XlGyPkt_t*)&buff[i];

          /* update NC value */
          last_nc_gy.x        = gy_pkt->x;
          last_nc_gy.y        = gy_pkt->y;
          last_nc_gy.z        = gy_pkt->z;
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);
          gy_has_anchor = true;

          break;
        } // EOF NC GY

        /* 2X COMPRESSED GY */
        case TAG_GY_2C:
        {
          if (!Ts_valid)      break; // Time anchor still missing -> timing undefined, we must skip!
          if (!gy_has_anchor) break; // GY anchor still missing -> cannot uncompress, we must skip!

          uint32_t time_slot_raw;

          /* Extract COMPRESSED gyro values */
          Lsm6dsox_2C_XlGyPkt_t *gy_2c_pkt = (Lsm6dsox_2C_XlGyPkt_t*)&buff[i];

          /* update NC value for T-2 sample */
          last_nc_gy.x        += gy_2c_pkt->dx2;
          last_nc_gy.y        += gy_2c_pkt->dy2;
          last_nc_gy.z        += gy_2c_pkt->dz2;

          time_slot_raw       = curr_Ts - (2U*time_cnts);
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);

          /* update NC value for T-1 sample */
          last_nc_gy.x        += gy_2c_pkt->dx1;
          last_nc_gy.y        += gy_2c_pkt->dy1;
          last_nc_gy.z        += gy_2c_pkt->dz1;

          time_slot_raw       = curr_Ts - (1U*time_cnts);
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);

          break;
        } // EOF 2C COMPRESSED GY

        /* 3X COMPRESSED GY */
        case TAG_GY_3C:
        {
          if (!Ts_valid)      break; // Time anchor still missing -> timing undefined, we must skip!
          if (!gy_has_anchor) break; // GY anchor still missing -> cannot uncompress, we must skip!

          uint32_t time_slot_raw;

          /* Extract COMPRESSED gyro values */
          Lsm6dsox_3C_XlGyPkt_t *gy_3c_pkt = (Lsm6dsox_3C_XlGyPkt_t*)&buff[i];

          /* update NC value for T-2 sample */
          last_nc_gy.x        += gy_3c_pkt->dx2;
          last_nc_gy.y        += gy_3c_pkt->dy2;
          last_nc_gy.z        += gy_3c_pkt->dz2;

          time_slot_raw       = curr_Ts - (2U*time_cnts);
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);

          /* update NC value for T-1 sample */
          last_nc_gy.x        += gy_3c_pkt->dx1;
          last_nc_gy.y        += gy_3c_pkt->dy1;
          last_nc_gy.z        += gy_3c_pkt->dz1;

          time_slot_raw       = curr_Ts - (1U*time_cnts);
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);

          /* update NC value for T-0 sample */
          last_nc_gy.x        += gy_3c_pkt->dx;
          last_nc_gy.y        += gy_3c_pkt->dy;
          last_nc_gy.z        += gy_3c_pkt->dz;

          time_slot_raw       = curr_Ts - (0U*time_cnts);
          last_nc_gy.raw_time = time_slot_raw;

          fifo_push(&GY_FIFO, last_nc_gy);

          break;
        } // EOF 3C GY

        /* SHUB0 PKTs (MAGNETOMETER) */
        case TAG_SHUB0:
        {
          if (!Ts_valid) break; // Time anchor still missing -> timing undefined, we must skip!

          int32_t dt = curr_Ts - mag_stable_time; // int cast is used to account for rollover (e.g. t1 = 5 > t2 = 2^32)
          if ((!mag_on) || (dt <= 0)) break;


          Lsm6dsox_SHUB0Pkt_t *mg_pkt = (Lsm6dsox_SHUB0Pkt_t*)&buff[i];

          SensorSample_t raw_mag_pkt = {
              .raw_time = curr_Ts,
              .x        = mg_pkt->x,
              .y        = mg_pkt->y,
              .z        = mg_pkt->z,
          };

          /* Push PKT in FIFO */
          fifo_push(&MG_FIFO, raw_mag_pkt);

          break;
        } // EOF SHUB0 - Magnetometer

        /* SHUB NACK */
        case TAG_SHUB_NACK:
        {
          /* RFU... */

          break;
        }

        default:
          break;

      } // EOF TAG SCAN

      oldTagCNT = currTagCNT; // update CNTs

    } // Move to next PKT


    i += 7; // Scan next PKT in this slice of FIFO

    /* MATCHER -> Scan FIFOs to align samples */
    while(1){

      /* RFU... add magnetometer -> magn_on only when it's logging in FIFO!!! */

      /* If EOS detected */
      if (curr_tag == TAG_EOS){
        if (
            fifo_is_empty(&XL_FIFO) && ((!gyro_on) || (fifo_is_empty(&GY_FIFO))) &&
              ((!mag_on) || (fifo_is_empty(&MG_FIFO)))
           ) {
          /* All FIFOs are empty -> Everything flushed before closing this sequence */
          break;
        }
      } else {
        /* Match samples belonging to the same time frame */
        if (fifo_is_empty(&XL_FIFO) ||
           ((gyro_on) && fifo_is_empty(&GY_FIFO)) ||
           ((mag_on)  && fifo_is_empty(&MG_FIFO))
        ) {
          /* One of the FIFOs is empty -> you cannot decide if data are in the past or in the present */
          break;
        }
      }

      uint32_t target_time = 0;
      bool target_valid = false;    // target_time = 0 cannot be used to flag init state (since timestamp can be zero due to rollover)

      /* Time for the oldest XL PKT */
      SensorSample_t xl_pkt = {0};
      bool fifo_ok = fifo_peek(&XL_FIFO, &xl_pkt);
      if (fifo_ok) {
        target_time  = xl_pkt.raw_time;
        target_valid = true;
      }

      /* Time for the oldest GY PKT */
      SensorSample_t gy_pkt = {0};
      if (gyro_on) {
        fifo_ok = fifo_peek(&GY_FIFO, &gy_pkt);
        if (fifo_ok) {
          if (target_valid){
            int32_t t_diff = gy_pkt.raw_time - target_time;
            if(t_diff < 0) {
              target_time = gy_pkt.raw_time;
            }
          } else {
            target_time  = gy_pkt.raw_time;
            target_valid = true;
          }
        }
      } else {
        /* Do not consider GYRO when OFF */
        last_processed_gy = (SensorSample_t){0};
      }

      /* Time for the oldest MAG PKT */
      SensorSample_t mg_pkt = {0};
      if (mag_on) {
        fifo_ok = fifo_peek(&MG_FIFO, &mg_pkt);
        if (fifo_ok) {
          if (target_valid){
            int32_t t_diff = mg_pkt.raw_time - target_time;
            if(t_diff < 0) target_time = mg_pkt.raw_time;
          } else {
            target_time  = mg_pkt.raw_time;
            target_valid = true;
          }
        }
      } else {
        /* Do not consider MAG when OFF */
        last_processed_mg = (SensorSample_t){0};
      }


      /* Here we have the oldest timing present in all the senso FIFOs */

      /* Extract sample from XL if it matches "oldest" target time */
      if (!fifo_is_empty(&XL_FIFO)){
        if(xl_pkt.raw_time == target_time) fifo_pop(&XL_FIFO, &last_processed_xl);
      }

      /* Extract sample from GY if it matches "oldest" target time */
      if (!fifo_is_empty(&GY_FIFO) && gyro_on){
        if(gy_pkt.raw_time == target_time) fifo_pop(&GY_FIFO, &last_processed_gy);
      }

      /* Extract sample from MAG if it matches "oldest" target time */
      if (!fifo_is_empty(&MG_FIFO) && mag_on){
        if(mg_pkt.raw_time == target_time) fifo_pop(&MG_FIFO, &last_processed_mg);
      }


      /*
       * At this point last_processedXL | GY | ... contains last measured
       * RAW samples from the FIFOs
       */

      /* Call your processing function here */
      process_data(last_processed_xl,last_processed_gy, last_processed_mg, target_time);

    } // EOF WHILE "MATCHER LOOP"

    if (curr_tag == TAG_EOS){
      /* We waited to conclude the matcher-processing loop to clean residual variables at EOS */

      /* FLush FIFOs */
      SensorSample_t dummy = {0};
      while(fifo_pop(&XL_FIFO, &dummy)){
        // flush XL FIFO
      }

      while(fifo_pop(&GY_FIFO, &dummy)){
        // flush GY FIFO
      }

      while(fifo_pop(&MG_FIFO, &dummy)){
        // flush MG FIFO
      }

      /* Reset */
      last_processed_xl = (SensorSample_t){0};
      last_processed_gy = (SensorSample_t){0};
      last_processed_mg = (SensorSample_t){0};

      last_processed_Ts_valid = false;

      /* Next motion cycle check validity for stability timers */
      reset_stability_timers = true;

    } // Everything cleaned at EOS -> RDY for new cycle

  } // ======== This FIFO was elaborated ========

  return ret;
}



/*
 * NEW PROCESSING BLOCK TODO
 */

bool process_data(SensorSample_t xl_sample, SensorSample_t gy_sample, SensorSample_t mg_sample, uint32_t target_time){

	// Dummy function...

  return true;
}

/*
 * Manage ping pong buffers for processing results:
 * Call this function when one buff is full. It will ask writing
 * to the dedicated SD task and reinitialize result writing in the other
 * half for continuous smooth operation.
 *
 * @return osStatus_t osOK if sd-task-queue accepted writing request.
 */
static osStatus_t flush_resBuffers(){

  uint8_t* buff_full = current_write_buff;
  buff_full_len = (RESULT_PINGPONG_BUFF_SIZE - pp_buff_space_left);

  current_write_buff = (buff_full == res_buff1) ? res_buff2 : res_buff1;

  /* If one buff was filled -> Trigger dedicated task */
  sd_raw_msg_t sd_data_p = {
    .op_code    = SD_CMD_WRITE_RES,
    .buffer_ptr = buff_full,
    //.bytes_len  = &buff_full_len
    .bytes_len_write = buff_full_len
  };

  osStatus_t queueStat = osOK;
  if((queueStat = osMessageQueuePut(sd_msg_queue, &sd_data_p, 0U, 0U)) != osOK) return queueStat;

  pp_buff_space_left = RESULT_PINGPONG_BUFF_SIZE;

  return osOK;
}

/*
 * This function is called when an EOS is detected.
 *
 * It takes result variables (global variables accumulated over processing cycles)
 * and save them in the result buffer.
 *
 * The function automatically handles the PP switching when one of the buffers is full.
 *
 * @see imu_process.h for details on result buffer format.
 *
 * @return osStatus_t osOk if the msg queue accepted writing request in the sd memory.
 *
 */
static osStatus_t save_processingResults(){
  osStatus_t buff_flush_status = osOK;

  // dummy function...

  return buff_flush_status;
}

/*
 * Optimize square root for integer 32-bit variables
 */
static inline uint32_t int_sqrt(uint32_t val) {
    uint32_t res = 0;
    uint32_t bit = 1UL << 30;

    /* Skip null bits to save time */
    while (bit > val) {
        bit >>= 2;
    }

    while (bit != 0) {
        if (val >= res + bit) {
            val -= res + bit;
            res = (res >> 1) + bit;
        } else {
            res >>= 1;
        }
        bit >>= 2;
    }
    return res;
}

/*
 *==========================================
 * FIFO FUNCTIONS
 *==========================================
 */

/*
 * Init FIFO QUEUE
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 */
static void fifo_init(SampleFifo_t *f) {
    f->head = 0;
    f->tail = 0;
    f->count = 0;
}

/*
 * Verify if FIFO is empty
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 *
 * @return true if empty
 */
static bool fifo_is_empty(SampleFifo_t *f) {
    return (f->count == 0);
}

/*
 * Verify if FIFO is full
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 *
 * @return true if full
 */
static bool fifo_is_full(SampleFifo_t *f) {
    return (f->count == PROCESS_FIFO_LEN);
}

/*
 * Push sample in the FIFO
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 * @param SensorSample_t data new sample to push in FIFO
 *
 * @return true if success (false if fifo full)
 */
static bool fifo_push(SampleFifo_t *f, SensorSample_t data) {
    if (fifo_is_full(f)) {
        return false;
    }

    f->buffer[f->head] = data;

    f->head = (f->head + 1) % (PROCESS_FIFO_LEN);// - 1);

    f->count++;
    return true;
}

/*
 * Pop sample from FIFO
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 * @param SensorSample_t data extracted sample
 *
 * @return true if success (false if fifo empty)
 */
static bool fifo_pop(SampleFifo_t *f, SensorSample_t *data) {
    if (fifo_is_empty(f)) {
        return false;
    }

    *data = f->buffer[f->tail];
    f->tail = (f->tail + 1) % (PROCESS_FIFO_LEN);// - 1);;
    f->count--;

    return true;
}

/*
 * Open head sample in FIFO
 *
 * @param SampleFifo_t *f pointer to FIFO handler
 * @param SensorSample_t data next extracted sample
 *
 * @return true if success (false if fifo empty)
 */
static bool fifo_peek(SampleFifo_t *f, SensorSample_t *data) {
    if (fifo_is_empty(f)) {
        return false;
    }

    *data = f->buffer[f->tail];
    return true;
}

