/*
 * sd_service.h
 *
 *  Created on: 11 mag 2026
 *      Author: marcomiglio
 */

#ifndef SRC_SD_SERVICE_SD_SERVICE_H_
#define SRC_SD_SERVICE_SD_SERVICE_H_


#include "main.h"
#include "imu_app_msgs.h"
#include "app_fatfs.h"
#include "cmsis_os2.h"
#include "ulp.h"
#include "spi.h"


/* Constants */
#define SD_READ_BUFF_SIZE 512 // Size of shared SD reading buffer




extern SPI_HandleTypeDef hspi2;


/*-----------------------------------------------------------------*/
/* variables and Handlers                                          */
/*-----------------------------------------------------------------*/

/* Reference for other files requiring SD hanlder (DECLARED ONLY IN SD SERVICE FILE!!!) */
extern FATFS FatFs;           //Fatfs handle (GLobal reference for everyone - DECLARED ONLY HERE!!!)
extern FIL global_sd_fil;     //File handle  (GLobal reference for everyone - DECLARED ONLY HERE!!!)

extern uint8_t sd_read_buff[SD_READ_BUFF_SIZE]; // SHARED reading buffer -> Make sure only one task at given time is accessing this buffer!!!

/*-----------------------------------------------------------------*/
/* Public Functions                                                */
/*-----------------------------------------------------------------*/

uint8_t TakeSDControl(osMutexId_t mutex_id, uint32_t timeout_os_ticks);
uint8_t ReleaseSDControl(osMutexId_t mutex_id);



#endif /* SRC_SD_SERVICE_SD_SERVICE_H_ */
