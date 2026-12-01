/*
 * ml_config.h
 *
 *  Created on: 28 nov 2026
 *      Author: LabMeas
 */

#ifndef INC_IMU9DOF_APP_CODE_ML_CONFIG_H_
#define INC_IMU9DOF_APP_CODE_ML_CONFIG_H_

/* Available ML models */
#define ML_MODEL_MLP  1
#define ML_MODEL_LR   2

/* ===================================
 * SELECT ACTIVE MODEL HERE
 * =================================== */
#define ML_MODEL_TYPE ML_MODEL_LR// ML_MODEL_MLP


/* Number of features for selected model */
#if ML_MODEL_TYPE == ML_MODEL_MLP

	#define ML_N_FEATURES 16U

#elif ML_MODEL_TYPE == ML_MODEL_LR

	#define ML_N_FEATURES 6U

#else

	#error "Invalid ML model selected"

#endif

#endif /* INC_IMU9DOF_APP_CODE_ML_CONFIG_H_ */
