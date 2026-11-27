/*
 * imu_app.c
 *
 *  Created on: 8 apr 2026
 *      Author: LabMeas
 */


/*
 * Add includes
 */
#include "imu_app.h"


/*-----------------------------------------------------------------------*/
/* Hardware handlers and variables                                       */
/*-----------------------------------------------------------------------*/
static osThreadId_t imuTaskHandle;
static osTimerId_t  imuTiltTimer;
static osTimerId_t  imuGyrTimer;
static osMessageQueueId_t imuFifoQueue;

volatile bool test_flag = false;

volatile uint32_t isr_tick = 0;

/* IMU INT1 GPIO Callback */
void IMU_Irq_Handler(void){
	osThreadFlagsSet(imuTaskHandle, IMU_THREAD_FLAG_INT);
	//test_flag = true;
}

static osThreadId_t serTaskId;  // Needed for CMDs sharing


/*-----------------------------------------------------------------------*/
/* Internal handlers						                                         */
/*-----------------------------------------------------------------------*/

// Context handler for accelerometer and gyroscope
static stmdev_ctx_t ag_ctx;

// Context handler for magnetometer
static stmdev_ctx_t mag_ctx;

// Track PWR state machine
static IMU_PWR_Context_t imu_pwr_fsm;

// Fine tuning for IMU clock drift
static uint8_t dt_fine = 0x00;

// Ping Pong buffers
static uint8_t imu_buff1[IMU_FIFO_PINGPONG_BUFF_SIZE];
static uint8_t imu_buff2[IMU_FIFO_PINGPONG_BUFF_SIZE];
static uint8_t* current_write_buff = imu_buff1;
static uint16_t pp_buff_space_left = IMU_FIFO_PINGPONG_BUFF_SIZE;

// Local copy for IMU calibration data -> DECIDE HERE IMU SETUP!!!
ImuCalibParams_t imu_setup = {
    .freq_fine_raw = 0U,

    .gy_bdr_idx = LSM6DSOX_GY_ODR_104Hz,        // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_odr_xl_t struct)
    .gy_fs_idx  = LSM6DSOX_2000dps,             // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_odr_g_t  struct)

    .xl_bdr_idx = LSM6DSOX_XL_ODR_104Hz,        // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_fs_xl_t struct)
    .xl_fs_idx  = LSM6DSOX_16g,                 // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_fs_g_t struct)

    .mg_odr_idx = LIS2MDL_ODR_20Hz,             // raw idx as per lis2mdl_reg.h file (see lis2mdl_odr_t enum)
    .mg_bdr_idx = LSM6DSOX_SH_ODR_13Hz,         // raw idx as per lsm6dsox_reg.h file (see lsm6dsox_shub_odr_t enum)

    .wkup_th    = 3U,                           // Filter Threshold = THIS VAL / (256 / Full scale XL)
    .wkup_time  = 3U,                           // wake-up time threshold 1 LSB = 1/XL_ODR
    .sleep_time = 1U,                           // stationary time threshold (1 LSB = 512/ODR_XL s)

    .tilt_time  = 5000U,                        // Tilt timeout to consider system still rolling

		.gyr_off_cnt_th = 20U,											// how many consecutive 'gyr_read_period_ms' events with GY < Threshold are necessary to confirm a STOP
		.gyr_off_th_dps = 7U,                       // in DPS, when all of the GYR axis drop below this value, we start increasing the STOP counter
		.gyr_read_period_ms = 100U,									// in MS, how often we read GYR out REGS (outside FIFO) to check motion status
};

//// DEBUG sd-err
//uint32_t batch_seq = 0;

/*-----------------------------------------------------------------------*/
/* Static Function APIs                                                  */
/*-----------------------------------------------------------------------*/

static imu_log_rtc_t imu_log_time = NULL;
static IMU_GyroNormDps gyr_norm_dps = NULL;
static int32_t IMU_handle_calib_fsm(uint8_t calib_thread_flags);
static int32_t IMU_handle_pwr_fsm(bool sleep_change, bool mot_staus, bool tilt, bool tilt_timeout);
static osStatus_t IMU_flush_buffers();
static int32_t IMU_read_fifo(bool end_seq);
static int32_t IMU_set_pwr_mode(IMU_Status new_imu_status);

static void IMU_suspend();
static bool IMU_can_suspend();


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/* (APIs in header file)							                                   */
/*-----------------------------------------------------------------------*/


/*
 * TODO
 *
 * @return 0 if no errors happened
 */
int32_t IMU_Init(IMU_Os_Context_t imu_os_context, ImuCalibParams_t *imu_calib){
	int32_t ret = 0;

	/* Init pointers for ACCEL and GYRO context handler */
	ag_ctx.handle 	 = &IMU_SPI_HANDLE;
	ag_ctx.write_reg = IMU_SPI_Write;
	ag_ctx.read_reg  = IMU_SPI_Read;
	ag_ctx.mdelay		 = IMU_delay;
	ag_ctx.priv_data = (void*) 0U;  // Flag shub i2c bus status

	/* init pointer for MAGNETOMETER context handler */
	mag_ctx.write_reg = lsm6dsox_write_lis2mdl_cx;
	mag_ctx.read_reg  = lsm6dsox_read_lis2mdl_cx;
	mag_ctx.mdelay    = IMU_delay;

	/* Point Thread variables to correct handlers */
	serTaskId     = imu_os_context.ser_task_handle;
	imuTaskHandle = imu_os_context.task_handle;
	imuTiltTimer  = imu_os_context.task_timer;
	imuGyrTimer   = imu_os_context.gyr_off_timer;
	imuFifoQueue  = imu_os_context.fifo_queue;
	IMU_BusIf_config(imu_os_context.dma_sem, &ag_ctx);

	imu_log_time  = imu_os_context.rtc_callback;
	gyr_norm_dps  = imu_os_context.gyr_stop_callback;

	/* Check LSM connection */
	uint8_t reg;
	lsm6dsox_device_id_get(&ag_ctx, &reg);
	if(reg != LSM6DSOX_ID) ret = 1;

	/* Restore default configuration */
	lsm6dsox_reset_set(&ag_ctx, PROPERTY_ENABLE);
	static uint8_t rst;

	do {
		lsm6dsox_reset_get(&ag_ctx, &rst);
	} while (rst);

	/* Disable all i2c/i3c interfaces */
	ret |= lsm6dsox_i2c_interface_set(&ag_ctx, LSM6DSOX_I2C_DISABLE);
	ret |= lsm6dsox_i3c_disable_set(&ag_ctx, LSM6DSOX_I3C_DISABLE);

	/* Setup for interrupt pin */
	ret |= lsm6dsox_pin_polarity_set(&ag_ctx, LSM6DSOX_ACTIVE_HIGH); 				 // Polarity HIGH
	ret |= lsm6dsox_pin_mode_set(&ag_ctx, LSM6DSOX_PUSH_PULL);     				   // Push pull config.
	ret |= lsm6dsox_all_on_int1_set(&ag_ctx, 1);														 // All INTs available on pin INT1
	ret |= lsm6dsox_int_notification_set(&ag_ctx, LSM6DSOX_ALL_INT_LATCHED); // Set pulsed mode for IRQs

	/* Config. accelerometer and gyroscope full scale */
	ret |= lsm6dsox_xl_full_scale_set(&ag_ctx, imu_setup.xl_fs_idx);
	ret |= lsm6dsox_gy_full_scale_set(&ag_ctx, imu_setup.gy_fs_idx);

	/* Setup filter chain */
	ret |= lsm6dsox_xl_fast_settling_set(&ag_ctx, 1);																		// enable fast settling for accelerometer (filter set the 2nd sample)
	ret |= lsm6dsox_xl_filter_lp2_set(&ag_ctx, 0);    																	// apply 2nd filtering stage to Accel.
	ret |= lsm6dsox_xl_hp_path_on_out_set(&ag_ctx, LSM6DSOX_HP_PATH_DISABLE_ON_OUT);  	// automatically set Bandwidth for Accel to ODR/4;

	ret |= lsm6dsox_gy_filter_lp1_set(&ag_ctx, 1);	 											// enable LPF1 for GYRO
	ret |= lsm6dsox_gy_lp1_bandwidth_set(&ag_ctx, LSM6DSOX_VERY_STRONG);  // bandwidth for GYRO LPF1

	/* Setup for magnetometer */

	/* Temporarily switch ON XL to provide CLOCK for the magnetometer */
	ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, LSM6DSOX_XL_ODR_104Hz);

	/* Check device ID */
	reg = 0x00;
  lis2mdl_device_id_get(&mag_ctx, &reg);
  if(reg != LIS2MDL_ID) ret = 1;

  /* sfotware reset */
  ret |= lis2mdl_sw_reset(&mag_ctx);

  /* Enable temperature compensation */
  ret |= lis2mdl_offset_temp_comp_set(&mag_ctx, PROPERTY_ENABLE);

  /* Set correct ODR */
  ret |= lis2mdl_data_rate_set(&mag_ctx, imu_setup.mg_odr_idx);

  /* let the device in High res mode */
  ret |= lis2mdl_power_mode_set(&mag_ctx, LIS2MDL_HIGH_RESOLUTION);

  /* enable offset cancellation */
  ret |= lis2mdl_set_rst_mode_set(&mag_ctx, LIS2MDL_SENS_OFF_CANC_EVERY_ODR);

  /* Enable LPF */
  ret |= lis2mdl_low_pass_bandwidth_set(&mag_ctx, LIS2MDL_ODR_DIV_4);

  /* TODO add hard iron here? */

  /* Set BDU in cfg_reg_c */
  ret |= lis2mdl_block_data_update_set(&mag_ctx, PROPERTY_ENABLE);

	/* XL OFF again */
  ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, LSM6DSOX_XL_ODR_OFF);

  if (ret != 0) {
    while(1);
  }

	/* Magnetometer done */

	/* Setup motion/stationary recognition */
	ret |= lsm6dsox_wkup_ths_weight_set(&ag_ctx, LSM6DSOX_LSb_FS_DIV_256);  // Set wake-up/sleep threshold divider (XL_FS/64 or XL_FS/256)
	ret |= lsm6dsox_wkup_threshold_set(&ag_ctx, imu_setup.wkup_th);         // Filter Threshold = THIS VAL / (DIV / XL_FS)

	ret |= lsm6dsox_wkup_dur_set(&ag_ctx, imu_setup.wkup_time);	    	   		// wake-up time threshold 1 LSB = 1/XL_ODR
	ret |= lsm6dsox_act_sleep_dur_set(&ag_ctx, imu_setup.sleep_time);       // stationary time threshold (1 LSB = 512/ODR)

	ret |= lsm6dsox_act_mode_set(&ag_ctx, LSM6DSOX_XL_AND_GY_NOT_AFFECTED);	// motion/stationary mode -> XL and GY status not modified
	ret |= lsm6dsox_xl_hp_path_internal_set(&ag_ctx, LSM6DSOX_USE_SLOPE);		// Slope filter used for wake-up circuitry

	/* FIFO Setup */
	ret |= lsm6dsox_fifo_watermark_set(&ag_ctx, IMU_FIFO_WTM_TH);           // Set FIFO TH for watermark level

	ret |= lsm6dsox_compression_algo_set(&ag_ctx, LSM6DSOX_CMP_32_TO_1);    // Set and enable compression rates
	lsm6dsox_emb_sens_t emb_sens = {0};
	ret |= lsm6dsox_embedded_sens_get(&ag_ctx, &emb_sens);
	emb_sens.fifo_compr = PROPERTY_ENABLE;
	ret |= lsm6dsox_embedded_sens_set(&ag_ctx, &emb_sens);                  // Compression enable in EMB FUNC

	ret |= lsm6dsox_fifo_virtual_sens_odr_chg_set(&ag_ctx, PROPERTY_ENABLE);// Enable ODR Change batching in FIFO

	ret |= lsm6dsox_odr_cal_reg_get(&ag_ctx, &dt_fine);                     // Timestamp correction factor
	imu_setup.freq_fine_raw  = dt_fine;
	ret |= lsm6dsox_fifo_timestamp_decimation_set(&ag_ctx, LSM6DSOX_DEC_32);// Timestamp decimation factor
	ret |= lsm6dsox_timestamp_set(&ag_ctx, PROPERTY_ENABLE);                // Timestamp enable

	ret |= lsm6dsox_fifo_temp_batch_set(&ag_ctx, LSM6DSOX_TEMP_NOT_BATCHED);// Temperature sensor BDR in FIFO

	ret |= lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_STREAM_MODE);           // Set FIFO in conitnuous mode

	/* Setup tilt interrupt */
//	lsm6dsox_emb_sens_t emb_funcs = {0};
//	ret |= lsm6dsox_embedded_sens_get(&ag_ctx, &emb_funcs);	// read current enabled embedded functions
//	emb_funcs.tilt = PROPERTY_ENABLE;												// add tilt detection
//	ret |= lsm6dsox_embedded_sens_set(&ag_ctx, &emb_funcs);	// make changes effective

	/* Interrupts routed to INT1 Pin */
	lsm6dsox_pin_int1_route_t int1_irqs = {0};
	ret |= lsm6dsox_pin_int1_route_get(&ag_ctx, &int1_irqs);	// 1st read INT1 REG content

//	int1_irqs.sleep_change = PROPERTY_ENABLE;	// Sleep change for stationary/motion detection
//	imu_pwr_fsm.is_wkup_on = 1;								// as soon as Sleep Change INT is activated -> IMU starts by flagging active state
//
//	int1_irqs.tilt = PROPERTY_ENABLE;					// Tilt detection routed to INT1

	// TODO attach other IRQ here...

	ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int1_irqs);	// NOTE: this automatically activates interrupts

	/* Start correct operating mode */
	ret |= IMU_set_pwr_mode(IMU_STATUS_HP);



//	// DEBUG sd-err
//  current_write_buff[0] = ((0x1E & 0x1F) << 3);
//
//  /* Save BATCH SEQ using big endian format */
//  current_write_buff[1] = (uint8_t)((batch_seq >> 24) & 0xFF);
//  current_write_buff[2] = (uint8_t)((batch_seq >> 16) & 0xFF);
//  current_write_buff[3] = (uint8_t)((batch_seq >> 8)  & 0xFF);
//  current_write_buff[4] = (uint8_t) (batch_seq & 0xFF);
//
//  /* Fill with zeros */
//  current_write_buff[5] = 0U;
//  current_write_buff[6] = 0U;
//
//  pp_buff_space_left-=7;



	/* Add all setup values into the structure here (let other tasks know what's happening) */
  imu_calib->xl_fs_idx  = imu_setup.xl_fs_idx;
  imu_calib->xl_bdr_idx = imu_setup.xl_bdr_idx;
  imu_calib->gy_fs_idx  = imu_setup.gy_fs_idx;
  imu_calib->gy_bdr_idx = imu_setup.gy_bdr_idx;
  imu_calib->mg_bdr_idx = imu_setup.mg_bdr_idx;
  imu_calib->freq_fine_raw = dt_fine;


	return ret;
}


/*
 * TODO
 */
int32_t IMU_handle_Evt(uint32_t osFlags){
	int32_t ret = 0;
	bool mot_sleep_change = 0;

	/* Read INT source */
	lsm6dsox_all_sources_t int1_src = {0};
	ret |= lsm6dsox_all_sources_get(&ag_ctx, &int1_src);

	/* Accept INT flags only outside calibration mode */
	bool wkup_imu_int = false;
	bool wkup_imu_tilt_tim = false;

	if (imu_pwr_fsm.curr_op_mode < IMU_STATUS_CALIB_ENTER){
    wkup_imu_int = osFlags & IMU_THREAD_FLAG_INT;						// thread awaken by IMU INT
    wkup_imu_tilt_tim = osFlags & IMU_THREAD_FLAG_TILT_TIM;	// thread awaken by TILT Timeout

    if (
        (int1_src.sleep_state && (imu_pwr_fsm.curr_op_mode == IMU_STATUS_HP)) ||
        (!int1_src.sleep_state && (imu_pwr_fsm.curr_op_mode == IMU_STATUS_ULP))
    ) {
      mot_sleep_change = true;
    }
	}

	/* PROCESS FLAGS */

	uint8_t calib_msk = osFlags & IMU_THREAD_FLAGS_CALIB_MSK; // is any calib active? Ignore other flags
	uint8_t suspend_req  = osFlags & IMU_THREAD_FLAG_STOP_LOGGING;

	/* if STOP REQ received */
	if (suspend_req){
	  imu_pwr_fsm.suspend_req = true;
	}


	if(IMU_can_suspend() && imu_pwr_fsm.suspend_req == true){ /* IMU Suspend has priority */

	  IMU_suspend();
	  imu_pwr_fsm.suspend_req = false;

	  // Skip all the other steps
	  return 0;

	} else if (calib_msk) { /* Calibration FSM */

	  // Handle calibration status
	  ret |= IMU_handle_calib_fsm(calib_msk);

	  // ignore residual flags...
	  int1_src = (lsm6dsox_all_sources_t){0};

	} else if(
				(mot_sleep_change) || (int1_src.tilt) || (wkup_imu_tilt_tim)
			)
	{

	  /* Motion/Rest Interrupt or Tilt interrupt fired or calibration running */
	  ret |= IMU_handle_pwr_fsm(mot_sleep_change, int1_src.sleep_state&0x01, int1_src.tilt&0x01, wkup_imu_tilt_tim);
	}

	/* WTM threshold reached */
	if(int1_src.fifo_th){
	  ret |= IMU_read_fifo(false);
	}

	/* If suspend pending AND sys is ready */
	if(IMU_can_suspend() && imu_pwr_fsm.suspend_req == true){
	  IMU_suspend();
    imu_pwr_fsm.suspend_req = false;
	}

	// RFU...

	return ret;
}


/*-----------------------------------------------------------------------*/
/* Static Functions                                                      */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
static int32_t IMU_handle_calib_fsm(uint8_t calib_thread_flags){
  int32_t ret = 0;

  switch (calib_thread_flags) {
    /* IMU calibration not started yet */
    case IMU_THREAD_FLAG_CAL:

      /* Enter calibration status -> Program LL hardware for that */
      IMU_set_pwr_mode(IMU_STATUS_CALIB_ENTER);

      /* Reset ping pong buffers */
      current_write_buff = imu_buff1;
      pp_buff_space_left = IMU_FIFO_PINGPONG_BUFF_SIZE;

      break;

    /* Start a new calibration sequence (interrupted by STOP flag) */
    case IMU_THREAD_FLAG_CAL_START:

      /* Reset ping pong buffers */
      current_write_buff = imu_buff1;
      pp_buff_space_left = IMU_FIFO_PINGPONG_BUFF_SIZE;

      /* Start flushing data until stop command received */
      IMU_set_pwr_mode(IMU_STATUS_CALIB_MEAS);

      break;

    /* Stop calibration sequence */
    case IMU_THREAD_FLAG_CAL_STOP:

      /* Stop flushing data */
      IMU_set_pwr_mode(IMU_STATUS_CALIB_STOP);

      break;

    default:
      // RFU...
      break;
  }

  return ret;
}


/*
 * TODO
 */
static int32_t IMU_handle_pwr_fsm(bool sleep_change, bool mot_staus, bool tilt, bool tilt_timeout){
	int32_t ret = 0;

  /* If tilt or motion active -> system was active (1) else sys wat stationary (0) */
  bool prev_imu_state = imu_pwr_fsm.is_wkup_on || imu_pwr_fsm.is_tilt_on;

	/* Update tilt timer if event detected */
	if(tilt){
		/* if timer was off -> start tilt timeout (this operation resets the timer if running) */
		osTimerStart(imuTiltTimer, imu_setup.tilt_time);

		/* register tilt mode */
		imu_pwr_fsm.is_tilt_on = tilt;
	} else if (tilt_timeout) {
		/* system is no longer rolling */
		imu_pwr_fsm.is_tilt_on = false;
	} else {
		// RFU...
	}

	/* Update motion/stationary events */
	if(sleep_change) imu_pwr_fsm.is_wkup_on = !mot_staus;

	/* Tilt or motion event received -> Update FSM */
	switch (imu_pwr_fsm.curr_op_mode) {
		case IMU_STATUS_ULP:

			if(!prev_imu_state) {

			  /* EVT while in ULP -> start HP acquisition */
				ret |= IMU_set_pwr_mode(IMU_STATUS_HP);
			}

			break;

		case IMU_STATUS_HP:

			if(
					(imu_pwr_fsm.is_tilt_on == 0) && (imu_pwr_fsm.is_wkup_on == 0)
				)
			{
				/* All wkup sources are off -> back to ULP */
				ret |= IMU_set_pwr_mode(IMU_STATUS_ULP);
				ret |= IMU_read_fifo(true);   // Flush FIFO before going back to ULP

			}

			break;

		default:
			// RFU...
			break;
	}

	return ret;
}


/*
 * TODO
 */
static osStatus_t IMU_flush_buffers(){
  uint8_t* buff_full = NULL;

//  // DEBUG sd-err
//  SysTime_t currentTime = SysTimeGet();

  buff_full = current_write_buff;
  current_write_buff = (buff_full == imu_buff1) ? imu_buff2 : imu_buff1;

  /* If one buff was filled -> Trigger dedicated task */
  imu_raw_msg_t imu_queue_msg = {
      .op_code = IMU_FIFO_RAW_DATA_RDY,
      .raw_buffer_ptr = buff_full,
      .raw_bytes = IMU_FIFO_PINGPONG_BUFF_SIZE - pp_buff_space_left,
//      .batch_seq = batch_seq,                 // DEBUG sd-err
//      .tick_pp_buff = osKernelGetTickCount(), // DEBUG sd-err
//      .rtc_s = 1000U*currentTime.Seconds + (uint32_t)currentTime.SubSeconds, // DEBUG sd-err
  };
//  batch_seq++; // DEBUG sd-err

  osStatus_t queueStat = osOK;
  if((queueStat = osMessageQueuePut(imuFifoQueue, &imu_queue_msg, 0U, 50U)) != osOK){

    pp_buff_space_left = IMU_FIFO_PINGPONG_BUFF_SIZE;
    return queueStat;
  }
  pp_buff_space_left = IMU_FIFO_PINGPONG_BUFF_SIZE;


//  // DEBUG sd-err
//  current_write_buff[0] = ((0x1E & 0x1F) << 3);
//
//  /* Save BATCH SEQ using big endian format */
//  current_write_buff[1] = (uint8_t)((batch_seq >> 24) & 0xFF);
//  current_write_buff[2] = (uint8_t)((batch_seq >> 16) & 0xFF);
//  current_write_buff[3] = (uint8_t)((batch_seq >> 8)  & 0xFF);
//  current_write_buff[4] = (uint8_t) (batch_seq & 0xFF);
//
//  /* Fill with zeros */
//  current_write_buff[5] = 0U;
//  current_write_buff[6] = 0U;
//
//  pp_buff_space_left-=7;

  return osOK;
}

/*
 * TODO
 */
static int32_t IMU_read_fifo(bool end_seq){
  int32_t ret = 0x00;

  uint16_t bytes_to_read = 0x0000;
  uint16_t bytes_read = 0x0000;
  uint16_t start_idx = 0x0000; // 7; // DEBUG sd-err

  /* Get bytes in the FIFO */
  uint16_t fifo_patterns = 0x0000;
  ret |= lsm6dsox_fifo_data_level_get(&ag_ctx, &fifo_patterns);

  /* Compute total bytes to read from fifo */
  bytes_to_read = fifo_patterns*7;

  if(pp_buff_space_left < (bytes_to_read + IMU_FIFO_TIMESTAMP_SIZE)){
    IMU_flush_buffers();
  } else {
    /* Compute correct start writing idx */
    start_idx = IMU_FIFO_PINGPONG_BUFF_SIZE - pp_buff_space_left;
  }

  /* Avoid reading if fifo is empty */
  if ((fifo_patterns > 0) && (ret == 0)) {
    ret |= lsm6dsox_read_reg(&ag_ctx, LSM6DSOX_FIFO_DATA_OUT_TAG, &current_write_buff[start_idx], bytes_to_read);

    if(ret == 0) bytes_read += bytes_to_read;
  }

  /* If logging of end of IMU reading is requested -> */
  if ((end_seq) && (imu_log_time != NULL) && (ret == 0)){
    imu_log_time(&current_write_buff[start_idx + bytes_to_read]);
    bytes_read += IMU_FIFO_TIMESTAMP_SIZE;
  }

  /* Update buff space */
  if((ret == 0) && (bytes_read > 0)) {
    pp_buff_space_left -= bytes_read;
  }

//  /* If End of sequence -> Force flush from PP buffers to SD */
//  if (end_seq && (pp_buff_space_left < IMU_FIFO_PINGPONG_BUFF_SIZE)) {
//    IMU_flush_buffers();
//  }

  return ret;
}


/*
 * TODO
 */
static int32_t IMU_set_pwr_mode(IMU_Status new_imu_status){
	int32_t ret = 0x00;
	lsm6dsox_pin_int1_route_t int_irqs = {0};

  /* Notify processing task that we are switching power mode */
//  imu_raw_msg_t imu_queue_msg = {
//      .op_code = IMU_EVT_START,
//      .raw_buffer_ptr = NULL,
//      .raw_bytes = 0U
//  };

	switch (new_imu_status) {
		case IMU_STATUS_OFF:
		{
			/* SHUB off -> Must be done before switching off main clock lines (XL and GY) */

			/* Set magnetometer to IDLE state -> BUS IF deactivates everything */
			lis2mdl_operating_mode_set(&mag_ctx, LIS2MDL_POWER_DOWN);

			/* Set both ACCEL and GYRO ODRs to zero */
			if (imu_pwr_fsm.xl_odr != LSM6DSOX_XL_ODR_OFF) {
				ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, LSM6DSOX_XL_ODR_OFF);
				if (ret == 0) imu_pwr_fsm.xl_odr = LSM6DSOX_XL_ODR_OFF;
			}

			if (imu_pwr_fsm.gy_odr != LSM6DSOX_GY_ODR_OFF) {
				ret |= lsm6dsox_gy_data_rate_set(&ag_ctx, LSM6DSOX_XL_ODR_OFF);
				if (ret == 0) imu_pwr_fsm.gy_odr = LSM6DSOX_XL_ODR_OFF;
			}

			/* Ensure HP and ULP modes are off */
			ret |= lsm6dsox_xl_power_mode_set(&ag_ctx, LSM6DSOX_LOW_NORMAL_POWER_MD);
			ret |= lsm6dsox_gy_power_mode_set(&ag_ctx, LSM6DSOX_GY_NORMAL);

			/* FIFO BDRs set to zero (main sensors and SHUB) */
			ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, LSM6DSOX_XL_NOT_BATCHED);
			ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, LSM6DSOX_GY_NOT_BATCHED);

			ret |= lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_BYPASS_MODE); // Set FIFO in OFF Mode --> read before closing?

			/* Turn off interrupts */
			ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int_irqs);	// All INTs removed + enable bits cleared

			/* Clear pending INT flags */
			lsm6dsox_all_sources_t dummy = {0x00};
			lsm6dsox_all_sources_get(&ag_ctx, &dummy);

			break;
		}

		case IMU_STATUS_ULP:
		{
		  /* Send notification to processing task */
//      imu_queue_msg.op_code = IMU_EVT_STOP;
//      ret |= osMessageQueuePut(imuFifoQueue, &imu_queue_msg, 0U, 0U);

//			/* GYRO in normal mode, ACCEL in ULP */
//			ret |= lsm6dsox_xl_power_mode_set(&ag_ctx, LSM6DSOX_ULTRA_LOW_POWER_MD);
//			ret |= lsm6dsox_gy_power_mode_set(&ag_ctx, LSM6DSOX_GY_NORMAL);
//
//			/* GYRO-BDR and SHUB BDR to zero, ACCEL-BDR to proper value */
//			ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, imu_setup.xl_bdr_idx);
//      ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, LSM6DSOX_GY_NOT_BATCHED);
//			// RFU... For FIFO -> BDR for SHUB to zero
//
//			/* GYRO ODR set to zero, ACCEL ODR to proper value */
//			// Switching from HP -> ULP: 1st 2 samples of XL must be discarded
//			if (imu_pwr_fsm.xl_odr != imu_setup.xl_bdr_idx) {
//				ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, imu_setup.xl_bdr_idx);
//				if (ret == 0) imu_pwr_fsm.xl_odr = imu_setup.xl_bdr_idx;
//			}
//
//			if (imu_pwr_fsm.gy_odr != LSM6DSOX_GY_ODR_OFF) {
//				ret |= lsm6dsox_gy_data_rate_set(&ag_ctx, LSM6DSOX_GY_ODR_OFF);
//				if (ret == 0) imu_pwr_fsm.gy_odr = LSM6DSOX_GY_ODR_OFF;
//			}
//
//			/* SHUB in low-power mode */
//      /* Set magnetometer to IDLE state -> BUS IF deactivates everything */
//      lis2mdl_operating_mode_set(&mag_ctx, LIS2MDL_POWER_DOWN);
//
//			/* Enable required interrupts */
//			// RFU...
//			/*
//			 * wkup continuously running -> do not touch
//			 * tilt running -> do not touch
//			 * modify FIFO irq?
//			 */
//			/* Ignore FIFO WTM while in ULP mode */
//      ret |= lsm6dsox_pin_int1_route_get(&ag_ctx, &int_irqs);  // 1st read INT1 REG content
//      int_irqs.fifo_th = PROPERTY_DISABLE;                     // Do not route WTM TH while il sleep mode
//      ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int_irqs);   // Make changes effective

			break;
		}

		case IMU_STATUS_HP:
		{
			/* Send notification to processing task */
			//ret |= osMessageQueuePut(imuFifoQueue, &imu_queue_msg, 0U, 0U);

			/* GYRO and ACCEL in High performance mode */
			ret |= lsm6dsox_xl_power_mode_set(&ag_ctx, LSM6DSOX_HIGH_PERFORMANCE_MD);
			ret |= lsm6dsox_gy_power_mode_set(&ag_ctx, LSM6DSOX_GY_HIGH_PERFORMANCE);

			/* GYRO ODR and ACCEL ODR to proper value */
			// Switching from ULP -> HP: 1st 2 samples of XL must be discarded
			if (imu_pwr_fsm.xl_odr != imu_setup.xl_bdr_idx) {
				ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, imu_setup.xl_bdr_idx);
				if (ret == 0) imu_pwr_fsm.xl_odr = imu_setup.xl_bdr_idx;
			}

			// Switching from Power Down -> HP: wait 70ms + 22ms
			if (imu_pwr_fsm.gy_odr != imu_setup.gy_bdr_idx) {
				ret |= lsm6dsox_gy_data_rate_set(&ag_ctx, imu_setup.gy_bdr_idx);
				if (ret == 0) imu_pwr_fsm.gy_odr = imu_setup.gy_bdr_idx;
			}

			/* Setup FIFO for proper BDR in HPM */
			ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, imu_setup.xl_bdr_idx);
			ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, imu_setup.gy_bdr_idx);
			// RFU... For FIFO --> BDR for SHUB

			/* SHUB in proper performance mode */
			/* SHUB modified after main sensors (since they act as main clock lines for SHUB) */

			/* Restart MAG only if the sensor is not already running */
			if ( (uintptr_t)ag_ctx.priv_data != 1U){
				/* Set Magnetometer in continuous mode (note that after this i2c bus is off) */
				ret |= lis2mdl_operating_mode_set(&mag_ctx, LIS2MDL_CONTINUOUS_MODE);

				/* Set BDR (how often FIFO will read SHUB regs on lsm6dsox side) */
				ret |= lsm6dsox_sh_data_rate_set(&ag_ctx, imu_setup.mg_bdr_idx);

				/*
				 * Prepare sensor hub to read data from external Slave0 continuously
				 * in order to store data in FIFO.
				 */
				lsm6dsox_sh_cfg_read_t sh_cfg_read = {0};
				sh_cfg_read.slv_add = 0x1E;//LIS2MDL_I2C_ADD; /* 8 bit I2C address */
				sh_cfg_read.slv_subadd = LIS2MDL_OUTX_L_REG;
				sh_cfg_read.slv_len = 6;
				ret |= lsm6dsox_sh_slv0_cfg_read(&ag_ctx, &sh_cfg_read);

				/* Configure Sensor Hub to read one slave. */
				ret |= lsm6dsox_sh_slave_connected_set(&ag_ctx, LSM6DSOX_SLV_0);

				/* Tell the FIFO that SHUB0 is active */
				//lsm6dsox_sh_pin_mode_set(&ag_ctx, LSM6DSOX_INTERNAL_PULL_UP);
				ret |= lsm6dsox_sh_batch_slave_0_set(&ag_ctx, PROPERTY_ENABLE);

				/* Enable i2c master -> This starts the reading continuous mode */
				ret |= lsm6dsox_sh_master_set(&ag_ctx, PROPERTY_ENABLE);
				ag_ctx.priv_data = (void *)(uintptr_t)1U;  // Flag shub i2c bus status
			}

			/* Enable required interrupts */
			ret |= lsm6dsox_pin_int1_route_get(&ag_ctx, &int_irqs);  // 1st read INT1 REG content
			int_irqs.fifo_th = PROPERTY_ENABLE;                      // FIFO WTM IRQ activated
			ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int_irqs);   // Make changes effective
			// RFU...

			break;
		}

		/* IMU entering calibration status */
		case IMU_STATUS_CALIB_ENTER:

		  /* Make sure motion interrupts are not running */
		  lsm6dsox_emb_sens_t emb_funcs = {0};
		  ret |= lsm6dsox_embedded_sens_get(&ag_ctx, &emb_funcs);
		  emb_funcs.tilt = PROPERTY_DISABLE;
		  ret |= lsm6dsox_embedded_sens_set(&ag_ctx, &emb_funcs);  // make changes effective

		  /* Interrupts routed to INT1 Pin */
		  lsm6dsox_pin_int1_route_t int1_irqs = {0};
		  ret |= lsm6dsox_pin_int1_route_get(&ag_ctx, &int1_irqs);

		  int1_irqs.sleep_change = PROPERTY_DISABLE;
		  int1_irqs.tilt = PROPERTY_DISABLE;
		  ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int1_irqs);

		  /* Make sure compression & timestamp batching are not used */
		  ret |= lsm6dsox_compression_algo_set(&ag_ctx, LSM6DSOX_CMP_DISABLE);
      lsm6dsox_emb_sens_t emb_sens = {0};
      ret |= lsm6dsox_embedded_sens_get(&ag_ctx, &emb_sens);
      emb_sens.fifo_compr = PROPERTY_DISABLE;
      ret |= lsm6dsox_embedded_sens_set(&ag_ctx, &emb_sens);

      ret |= lsm6dsox_fifo_virtual_sens_odr_chg_set(&ag_ctx, PROPERTY_DISABLE);
      ret |= lsm6dsox_fifo_timestamp_decimation_set(&ag_ctx, LSM6DSOX_NO_DECIMATION);
      ret |= lsm6dsox_timestamp_set(&ag_ctx, PROPERTY_DISABLE);

      ret |= lsm6dsox_fifo_temp_batch_set(&ag_ctx, LSM6DSOX_TEMP_NOT_BATCHED);

		  /* GYRO and ACCEL in High performance mode */
      ret |= lsm6dsox_xl_power_mode_set(&ag_ctx, LSM6DSOX_HIGH_PERFORMANCE_MD);
      ret |= lsm6dsox_gy_power_mode_set(&ag_ctx, LSM6DSOX_GY_HIGH_PERFORMANCE);

      /* GYRO ODR and ACCEL ODR to proper value */
      // Switching from ULP -> HP: 1st 2 samples of XL must be discarded
      if (imu_pwr_fsm.xl_odr != LSM6DSOX_XL_ODR_52Hz) {
        ret |= lsm6dsox_xl_data_rate_set(&ag_ctx, LSM6DSOX_XL_ODR_52Hz);
        if (ret == 0) imu_pwr_fsm.xl_odr = LSM6DSOX_XL_ODR_52Hz;
      }

      // Switching from Power Down -> HP: wait 70ms + 22ms
      if (imu_pwr_fsm.gy_odr != LSM6DSOX_GY_ODR_52Hz) {
        ret |= lsm6dsox_gy_data_rate_set(&ag_ctx, LSM6DSOX_GY_ODR_52Hz);
        if (ret == 0) imu_pwr_fsm.gy_odr = LSM6DSOX_GY_ODR_52Hz;
      }

      /* Set BDR at master side */
      lsm6dsox_sh_data_rate_set(&ag_ctx, LSM6DSOX_SH_ODR_52Hz);

      /*
       * Prepare sensor hub to read data from external Slave0 continuously
       * in order to store data in FIFO.
       */
      lsm6dsox_sh_cfg_read_t sh_cfg_read = {0};
      sh_cfg_read.slv_add = 0x1E;//LIS2MDL_I2C_ADD; /* 8 bit I2C address */
      sh_cfg_read.slv_subadd = LIS2MDL_OUTX_L_REG;
      sh_cfg_read.slv_len = 6;
      lsm6dsox_sh_slv0_cfg_read(&ag_ctx, &sh_cfg_read);

      /* Configure Sensor Hub to read one slave. */
      lsm6dsox_sh_slave_connected_set(&ag_ctx, LSM6DSOX_SLV_0);

      /* Enable i2c master -> Batching for SHUB0 still OFF (data not logged in FIFO) */
      lsm6dsox_sh_master_set(&ag_ctx, PROPERTY_ENABLE);
      ag_ctx.priv_data = (void *)(uintptr_t)0U;  // Flag shub i2c bus status

      /* SHUB now waits only for trigger */

      /* GYRO-BDR, SHUB BDR, ACCEL-BDR OFF*/
      ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, LSM6DSOX_XL_NOT_BATCHED);
      ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, LSM6DSOX_GY_NOT_BATCHED);

      /* Reset FIFO content */
      lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_BYPASS_MODE);
      lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_STREAM_MODE);

      /* Enable required interrupts */
      ret |= lsm6dsox_pin_int1_route_get(&ag_ctx, &int1_irqs);  // 1st read INT1 REG content
      int1_irqs.fifo_th = PROPERTY_ENABLE;                      // FIFO WTM IRQ activated
      ret |= lsm6dsox_pin_int1_route_set(&ag_ctx, int1_irqs);   // Make changes effective
      // RFU...

		  break;

    /* Start IMU calib cycle */
    case IMU_STATUS_CALIB_MEAS:

      /* Turn on BDR */
      ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, LSM6DSOX_XL_BATCHED_AT_52Hz);
      ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, LSM6DSOX_GY_BATCHED_AT_52Hz);

      /* Turn ON fifo batching for SHUB0 */
      lsm6dsox_sh_batch_slave_0_set(&ag_ctx, PROPERTY_ENABLE);
      ag_ctx.priv_data = (void *)(uintptr_t) 1U;  // Flag shub i2c bus status

      break;

    /* Stop IMU calib cycle */
    case IMU_STATUS_CALIB_STOP:

      /* Turn OFF BDR */
      ret |= lsm6dsox_fifo_xl_batch_set(&ag_ctx, LSM6DSOX_XL_NOT_BATCHED);
      ret |= lsm6dsox_fifo_gy_batch_set(&ag_ctx, LSM6DSOX_GY_NOT_BATCHED);

      /* Turn OFF fifo batching for SHUB0 */
      lsm6dsox_sh_batch_slave_0_set(&ag_ctx, PROPERTY_DISABLE);
      ag_ctx.priv_data = (void *)(uintptr_t) 0U;  // Flag shub i2c bus status

      /* Reset FIFO in the END */
      ret |= lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_BYPASS_MODE);
      ret |= lsm6dsox_fifo_mode_set(&ag_ctx, LSM6DSOX_STREAM_MODE);

      break;

		default:
			break;
	}

	// update IMU FSM status
	if (ret == 0) imu_pwr_fsm.curr_op_mode = new_imu_status;

	return ret;
}



/*
 * This function permits to safely stop IMU task execution with the following steps:
 * 1. Set Power FSM OFF (which sets all sensors in power down)
 * 2. Notify Serial Task that power down routine is done
 * 3. Actually suspend task execution
 *
 * This function should be called only if IMU FSM is not in measuring state
 */
static void IMU_suspend(){
//  osStatus_t queueStat = osOK;
//  imu_raw_msg_t imu_queue_msg = {
//       .op_code = IMU_FORCE_SAVE_RESULTS,
//   };

  /* Ensure all sensors OFF */
  IMU_set_pwr_mode(IMU_STATUS_OFF);

  /* Turn off running timers */
  osTimerStop(imuTiltTimer);
  osTimerStop(imuGyrTimer);

//  /* Send message to processing task -> Force results saving in External memory */
//  if((queueStat = osMessageQueuePut(imuFifoQueue, &imu_queue_msg, 1U, 50U)) != osOK){
//    // RFU implement error mechanism
//  }

  /* Send messagge to Serial task waiing for confirmation */
  osThreadFlagsSet(serTaskId, SER_THREAD_FLAG_IMU_STOP_DONE);

  /* Suspend this task */
  osThreadSuspend(imuTaskHandle);
}


/*
 * Check if IMU task can be suspended (i.e. IMU Power FSM not in a measuring state)
 */
static bool IMU_can_suspend(){
  return true;//(imu_pwr_fsm.curr_op_mode != IMU_STATUS_HP);
}


