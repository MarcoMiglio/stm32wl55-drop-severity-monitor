/*
 * sd_app.h
 *
 *  Created on: 18 mag 2026
 *      Author: marcomiglio
 */

#ifndef INC_SD_SERVICE_SD_APP_H_
#define INC_SD_SERVICE_SD_APP_H_



#include "sd_service.h"     // Support for SD HW
#include "app_fatfs.h"      // Support for FatFS



/*-----------------------------------------------------------------------*/
/* User variables                                                        */
/*-----------------------------------------------------------------------*/



/*-----------------------------------------------------------------------*/
/* Public Functions                                                      */
/*-----------------------------------------------------------------------*/
uint8_t sdInit(osMutexId_t sd_spi_mutex);
uint8_t sdTaskHandle(sd_raw_msg_t sd_msg);



#endif /* INC_SD_SERVICE_SD_APP_H_ */
