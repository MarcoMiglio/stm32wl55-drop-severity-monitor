/*
 * bus_if.h
 *
 *  Created on: 8 apr 2026
 *      Author: LabMeas
 */

#ifndef INC_IMU9DOF_APP_CODE_BUS_IF_H_
#define INC_IMU9DOF_APP_CODE_BUS_IF_H_

/*
 * Add includes
 */
#include "stm32wlxx_hal.h"    /* Provide the low-level HAL functions */
#include "cmsis_os2.h"				/* Support for FreeRTOS */
#include "main.h"             /* Support for user defined GPIOs */
#include "ulp.h"              /* Support for ULP controller */
#include "spi.h"              /* LL Handlers available for controlling SPI IF*/
#include "lsm6dsox_reg.h"     /* Context handler for LSM6DOSX acting as a master for the LIS2MDL */
#include "lis2mdl_reg.h"      /* BUS IF needs to know I2C slave address */


//Make sure you set #define SD_SPI_HANDLE as some hspix in main.h
//Make sure you set #define SD_CS_GPIO_Port as some GPIO port in main.h
//Make sure you set #define SD_CS_Pin as some GPIO pin in main.h
extern SPI_HandleTypeDef IMU_SPI_HANDLE;

#define IMU_CS_HIGH()	{HAL_GPIO_WritePin(IMU_SPI_CS_GPIO_Port, IMU_SPI_CS_Pin, GPIO_PIN_SET);}
#define IMU_CS_LOW()	{HAL_GPIO_WritePin(IMU_SPI_CS_GPIO_Port, IMU_SPI_CS_Pin, GPIO_PIN_RESET);}



/*-----------------------------------------------------------------------*/
/* User constants                                                        */
/*-----------------------------------------------------------------------*/

/*
 * below this threshold packets will be transferred in DMA mode
 */
#define SPI_DMA_THRESHOLD 10


/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/

/* SPI HW control funcs */
void BUS_IF_SPI_Acquire(void);
uint8_t BUS_IF_SPI_Release(void *handle);

void IMU_BusIf_config(osSemaphoreId_t imu_dma_sem, stmdev_ctx_t* imu_master);
int32_t IMU_SPI_Write(void *handle, uint8_t reg, const uint8_t* data, uint16_t len);
int32_t IMU_SPI_Read(void *handle, uint8_t reg, uint8_t* rx_buff, uint16_t len);
void IMU_delay(uint32_t ticks);

/* Handler functions for Magnetometer SHUB */
int32_t lsm6dsox_write_lis2mdl_cx(void *ctx, uint8_t reg, const uint8_t *data, uint16_t len);
int32_t lsm6dsox_read_lis2mdl_cx(void *ctx, uint8_t reg, uint8_t *data, uint16_t len);

/* HARDWARE Callbacks (to be linked in main.c peripheral callbacks) */
void IMU_RxCplt_Handler(void);


#endif /* INC_IMU9DOF_APP_CODE_BUS_IF_H_ */
