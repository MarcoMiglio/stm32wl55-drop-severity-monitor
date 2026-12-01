/*
 * compute_metrics.h - TARLO window + integer streaming features
 * Based on the user's compute_metrics(2).h (Nov 26, 2026).
 */
#ifndef INC_IMU9DOF_APP_CODE_COMPUTE_METRICS_H_
#define INC_IMU9DOF_APP_CODE_COMPUTE_METRICS_H_

#include <stdint.h>
#include <stdbool.h>
#include "ml_config.h"

#define ML_N_PRE_SAMPLES       52U
#define ML_N_POST_SAMPLES      416U
#define ML_N_WINDOW_SAMPLES  (ML_N_PRE_SAMPLES + ML_N_POST_SAMPLES)
#define ML_N_EARLY_SAMPLES    52U
#define ML_COS_SAMPLES        25U
#define ML_ODR_HZ             104U

/* Use a normalized, 104 Hz, fixed-length 468-sample window in Python too. */

typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
    uint32_t raw_time;
} cm_xyz_raw_t;

typedef enum {
    ML_WIN_IDLE = 0,
    ML_WIN_PRE,
    ML_WIN_POST,
    ML_WIN_DONE,
    ML_WIN_ERROR
} ML_WindowState_t;

typedef enum {
    ML_CLASS_TRANSPORT = 0,
    ML_CLASS_IMPACT1 = 1,
    ML_CLASS_IMPACT2 = 2,
    ML_CLASS_ERR = 3
} ML_predicted_class;

typedef struct {
	ML_WindowState_t state;
	uint32_t impact_ts_raw;
	cm_xyz_raw_t pre_buffer[ML_N_PRE_SAMPLES];
	uint16_t pre_head;     /* Next writing position; oldest item if full */
	uint16_t pre_count;
	uint16_t post_count;
	ML_predicted_class ml_class;

	uint16_t class_prob_int;
	uint16_t p_pc_HI_int;
	uint16_t p_pc_LO_int;
} ML_Window_t;

typedef struct {
    ML_predicted_class window_class;
    uint16_t class_prob_int;
    uint16_t p_pc_HI_int;
		uint16_t p_pc_LO_int;
    uint32_t timestamp_s;
} ML_window_results_t;

/* Clear all state once at boot, including PRE history. */
void ml_window_init(void);

/* Configure raw LSB-to-physical scale, once after IMU calibration/configuration.
 * XL: micro-g / LSB. +/-2g -> 61; +/-4g -> 122; +/-8g -> 244; +/-16g -> 488.
 * GY: micro-dps / LSB. +/-125dps -> 4375; +/-250dps -> 8750; etc.
 * Reconfigure only outside an active classification window.
 */
void ml_metrics_configure(uint32_t xl_sens_ug, uint32_t gy_sens_udps);

/* Reset current ML window at EOS; DO NOT delete PRE ring or previously
 * extracted features. Call after consuming ml_get_results(). */
void ml_window_reset(void);

/* Arm once per new decoded sequence, using its OWN impact timestamp. */
void ml_window_arm(uint32_t impact_ts_raw);

/* Call for each new XL sample. Gyro is treated as zero when raw_time does
 * not match the XL sample's raw_time (GYRO off/not yet synchronized). */
void ml_window_process(cm_xyz_raw_t xl, cm_xyz_raw_t gy);

/* Preserved original semantics: true ONLY when ml_win.state == ML_WIN_IDLE,
 * i.e. the consumer may assign the next timestamp. */
bool ml_is_new_event(void);

/* Valid prediction only while the window is DONE; otherwise ML_CLASS_ERR. */
ML_window_results_t ml_get_results(void);

/* Optional inspection/testing: copy the 16 raw (unstandardized) features
 * after classification; last snapshot survives ml_window_reset(). */
bool ml_copy_features(float out_features[ML_N_FEATURES]);

#endif /* INC_IMU9DOF_APP_CODE_COMPUTE_METRICS_H_ */
