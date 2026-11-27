/*
 * bus_if.c
 *
 * _______________________________________________________________________________
 * ****************************    IMPORTANT   ***********************************
 * _______________________________________________________________________________
 *
 * Make sure to define SPI Handler and CS Port as specified in the "bus_if.h" file.
 * Provide an implementation for the callback function: void IMU_RxCplt_Handler(void);
 * _______________________________________________________________________________
 *
 * Created on: 8 apr 2026
 *      Author: LabMeas-Marc oMiglio
 */


/*
 * Add includes here:
 */
#include "bus_if.h"


/*-----------------------------------------------------------------------*/
/* SPI Callbacks for use with DMA                                        */
/*-----------------------------------------------------------------------*/

static osSemaphoreId_t imu_data_xferHandle;

/*
 * DMA XFER Handlers for mutli-byte data xfer
 */
void IMU_RxCplt_Handler(void){
	osSemaphoreRelease(imu_data_xferHandle);
}

static stmdev_ctx_t* lsm6dsox_master;
static int16_t dummy_xl[3]; /* Dummy buff to clear drdy status */

/*
 * Attach DMA semaphore to handler defined in app_freertos
 * Define master for the I2C sensor hub between LSM6DSOX and LIS2MDL
 *
 *  TODO params
 */
void IMU_BusIf_config(osSemaphoreId_t imu_dma_sem, stmdev_ctx_t* imu_master){
	imu_data_xferHandle = imu_dma_sem;
	lsm6dsox_master = imu_master;
}


/*-----------------------------------------------------------------------*/
/* SPI HW Control                                                        */
/*-----------------------------------------------------------------------*/

/*
 * TODO
 */
void BUS_IF_SPI_Acquire(void){

  /* Set SPI in run mode*/
  MX_SPI1_Init();

  /* Prevent stop mode while running IMU tasks */
  vUlpOnPeripheralsActive(ulpPERIPHERAL_SPI1_XFER);
}

/*
 * TODO
 */
uint8_t BUS_IF_SPI_Release(void *handle){
  uint8_t exit_stat = 0x00;

  /* Ensure CS released */
  IMU_CS_HIGH();

  /* Deinit SPI to avoid parasitic currents */
  if(HAL_SPI_DeInit(handle) != HAL_OK) exit_stat = 0x01;

  /* SPI JOB done, sleep enabled again */
  vUlpOnPeripheralsInactive(ulpPERIPHERAL_SPI1_XFER);

  return exit_stat;
}


/*-----------------------------------------------------------------------*/
/* SPI controls (Platform dependent)                                     */
/*-----------------------------------------------------------------------*/

/*
 * Write operation over SPI:
 *
 * @param uint8_t reg   target register (initial register in case of multi-byte operations)
 * @param uint8_t *data pointer to buffer containing writing data
 * @param uint16_t len  actual data length we are transmitting
 *
 * @return HAL_StatusTypeDef SPI bus current status
 */
int32_t IMU_SPI_Write(void *handle, uint8_t reg, const uint8_t* data, uint16_t len){
	HAL_StatusTypeDef bus_status = HAL_ERROR;

	IMU_CS_LOW();

	uint8_t reg_addr = reg & 0x7F; // MSB low -> Write operation

	bus_status = HAL_SPI_Transmit(handle, &reg_addr, 1, HAL_MAX_DELAY);

	if ((bus_status == HAL_OK) && (len > 0)){
	  bus_status = HAL_SPI_Transmit(handle, data, len, HAL_MAX_DELAY);
	}

	IMU_CS_HIGH();
	return bus_status;
}

/*
 * Write operation over SPI:
 *
 * @param uint8_t reg   target register (initial register in case of multi-byte operations)
 * @param uint8_t *rx_buff pointer to buffer which will contain RX data
 * @param uint16_t len  actual data length we want to read from the sensors
 *
 * @return HAL_StatusTypeDef SPI bus current status
 *
 */
int32_t IMU_SPI_Read(void *handle, uint8_t reg, uint8_t* rx_buff, uint16_t len){
	HAL_StatusTypeDef bus_status = HAL_ERROR;

	uint8_t reg_addr = reg | 0x80;	// MSB High -> Read operation

	IMU_CS_LOW();

	//osKernelLock();
	if ((bus_status = HAL_SPI_Transmit(handle, &reg_addr, 1, HAL_MAX_DELAY)) == HAL_OK){
		//osKernelUnlock();

		if (len <= SPI_DMA_THRESHOLD) {
			// For single byte operation avoid DMA -> Use polling mode
			bus_status = HAL_SPI_Receive(handle, rx_buff, len, HAL_MAX_DELAY);

		} else {
			// Long read operation pending -> setup a DMA

			/* Flush semaphore */
			while (osSemaphoreAcquire(imu_data_xferHandle, 0) == osOK){
				// wait...
			}

			if((bus_status = HAL_SPI_Receive_DMA(handle, rx_buff, len)) == HAL_OK){
				if (osSemaphoreAcquire(imu_data_xferHandle, 5000) != osOK) bus_status = HAL_ERROR;
			}

		}

	} else {
		//osKernelUnlock();
	}

	IMU_CS_HIGH();
	return bus_status;
}


/*
 * Wrapper for delay function
 */
void IMU_delay(uint32_t ticks){
	osDelay(ticks);
}


/*
 * -----------------------------------------------------
 *  Sensor Hub interface functions for LIS2MDL
 * -----------------------------------------------------
 */

/*
 * TODO
 */
int32_t lsm6dsox_write_lis2mdl_cx(void *ctx, uint8_t reg, const uint8_t *data, uint16_t len) {
  int32_t stat = 0;
  uint8_t tx_data = 0x00;
  uint8_t rx_data = 0x00;

  /* Enable access to shub interface */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* Read  current register being read & current SHB_ODR settings */
  uint8_t curr_read_reg = 0x00;
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_SLV0_SUBADD, &curr_read_reg, 1U);

  uint8_t curr_odr = 0x00;
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &curr_odr, 1U);

  /* Set Slave0_numop[2:0] to zero to prevent further reading operations, stop FIFO batching */
  /* Temporarily increase ODR to 104 Hz */
  tx_data = 0x00;//curr_odr & ~(0x0F);
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &tx_data, 1U);

  /* Wait for last I2C operation complete */
  uint8_t xfer_done = 0x00;
  while (!xfer_done && (*((uint8_t*)lsm6dsox_master->priv_data))){
    lsm6dsox_master->mdelay(2);
    stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_MASTER, &rx_data, 1U);
    xfer_done = rx_data & 0x01;
  }

  /* Close i2c master bus */
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);

  /* At this point we are sure i2c interface is free -> we canrun modifications */

  /* Make sure you are reading from 0x3D (lis2mdl) */
  tx_data = 0x3C;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_ADD, &tx_data, 1U);

  /* Target read register */
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_SUBADD, &reg, 1U);

  /* Write value */
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_DATAWRITE_SLV0, (uint8_t*)data, len);

  /* Write once + enable i2c master */
  tx_data = 0x44;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);



  /* SHUB OFF*/
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* dummy read accel to clear drdy */
  uint8_t dummy[6] = {0x00};
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_OUTX_L_A, dummy, 6U);

  /* wait for data rdy -> Trigger the writing over master i2c bus */
  uint8_t xlda = 0x00;
  while(!xlda){
    lsm6dsox_master->mdelay(2);
    stat |=lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_REG, &dummy[0], 1U);
    xlda = dummy[0] & 0x01;
  }

  /* Wait for last I2C operation complete */
  xfer_done = 0x00;
  while (!xfer_done){
    lsm6dsox_master->mdelay(2);
    stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_MASTER_MAINPAGE, &rx_data, 1U);
    xfer_done = (rx_data >> 7) & 0x01;
  }

  /* SHUB ON */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* Bring Master-shub ODR back to correct value */
  tx_data = curr_odr & ~(0x0F);
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &tx_data, 1U);

  /* disable i2c master (maintain write once) */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);

  /* SHUB OFF*/
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  lsm6dsox_master->priv_data = (void *)(uintptr_t) 0U;  // Flag shub i2c bus status

  return stat;
}


/*
 * TODO
 */
int32_t lsm6dsox_read_lis2mdl_cx(void *ctx, uint8_t reg, uint8_t *data, uint16_t len) {
  int32_t stat = 0;
  uint8_t tx_data = 0x00;
  uint8_t rx_data = 0x00;

  /* Enable access to shub interface */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* Read  current register being read & current SHB_ODR settings */
  uint8_t curr_read_reg = 0x00;
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_SLV0_SUBADD, &curr_read_reg, 1U);

  uint8_t curr_odr = 0x00;
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &curr_odr, 1U);

  /* Set Slave0_numop[2:0] to zero to prevent further reading operations, stop FIFO batching */
  tx_data = 0x00;//curr_odr & ~(0x0F);
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &tx_data, 1U);

  /* Wait for last I2C operation complete */
  uint8_t xfer_done = 0x00;
  while (!xfer_done && (*((uint8_t*)lsm6dsox_master->priv_data))){
    lsm6dsox_master->mdelay(2);
    stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_MASTER, &rx_data, 1U);
    xfer_done = rx_data & 0x01;
  }

  //uint32_t tick1 = HAL_GetTick() - tick;

  /* Close i2c master bus */
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);

  /* At this point we are sure i2c interface is free -> we canrun modifications */

  /* Make sure you are reading from 0x3D (lis2mdl) */
  tx_data = 0x3D;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_ADD, &tx_data, 1U);

  /* Target read register */
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_SUBADD, &reg, 1U);

  /* Bytes to read */
  tx_data = (len & 0b111);
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &tx_data, 1U);

  /* Write once + enable i2c master */
  tx_data = 0x44;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);

  /* SHUB OFF*/
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* dummy read accel to clear drdy */
  uint8_t dummy[6] = {0x00};
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_OUTX_L_A, dummy, 6U);

  /* wait for data rdy -> Trigger the writing over master i2c bus */
  uint8_t xlda = 0x00;
  while(!xlda){
    lsm6dsox_master->mdelay(2);
    stat |=lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_REG, &dummy[0], 1U);
    xlda = dummy[0] & 0x01;
  }

  /* wait xfer done on i2c */
  uint8_t xfer_ok = 0x00;
  while(!xfer_ok){
    lsm6dsox_master->mdelay(2);
    stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_STATUS_MASTER_MAINPAGE, &dummy[0], 1U);
    xfer_ok = dummy[0] & 0x01;
  }

  /* SHUB ON */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  /* Bring Master-shub ODR back to correct value */
  tx_data = curr_odr & ~(0x0F);
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_SLV0_CONFIG, &tx_data, 1U);

  /* disable i2c master (maintain write once) */
  tx_data = 0x40;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_MASTER_CONFIG, &tx_data, 1U);

  /* read SHUB1 */
  stat |= lsm6dsox_read_reg(lsm6dsox_master, LSM6DSOX_SENSOR_HUB_1, data, len);

  /* SHUB OFF*/
  tx_data = 0x00;
  stat |= lsm6dsox_write_reg(lsm6dsox_master, LSM6DSOX_FUNC_CFG_ACCESS, &tx_data, 1U);

  lsm6dsox_master->priv_data = (void *)(uintptr_t) 0U;  // Flag shub i2c bus status
  return stat;
}


