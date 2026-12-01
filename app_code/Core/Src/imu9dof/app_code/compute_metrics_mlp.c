/*
 * compute_metrics.c - TARLO streaming features, LSM6DSOX RAW -> MLP.
 *
 * No floating-point or sensor-unit conversion in metrics_update().
 * The only per-sample roots are INTEGER sqrt for |ACC| and |GYRO|,
 * because acc_l1, imp_2g, gyr_sum, gyr_std and gyr_imp_100 require
 * a sum of Euclidean norms, NOT the root of a sum of squares.
 *
 * Conversion to g/dps and float sqrt occurs in metrics_finalize().
 * Features follow the Python extract_features/temporal_features definitions.
 */
#include "ml_config.h"

#if ML_MODEL_TYPE == ML_MODEL_MLP

#include "compute_metrics.h"
#include "tarlo_model_mlp.h"

#include <math.h>
#include <string.h>

#define ML_Q8_SHIFT     8U
#define ML_Q8_ONE       (1UL << ML_Q8_SHIFT)
#define ML_UG_PER_G     1000000ULL
#define ML_UDPS_PER_DPS 1000000ULL
#define ML_ACC_ONE_Q8   (ML_UG_PER_G * ML_Q8_ONE)
#define ML_GYR_100_Q8   (100ULL * ML_UDPS_PER_DPS * ML_Q8_ONE)

/* Valid on 32-bit or 64-bit hosts. Never uses floating-point. */
static uint32_t isqrt_u64(uint64_t value)
{
    uint64_t root = 0U;
    uint64_t bit = 1ULL << 62;
    while (bit > value) bit >>= 2;
    while (bit != 0U) {
        if (value >= root + bit) {
            value -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return (uint32_t)root;
}

static uint64_t square_xyz(cm_xyz_raw_t s)
{
    const int64_t x = s.x, y = s.y, z = s.z;
    return (uint64_t)(x * x + y * y + z * z);
}

static uint64_t square_diff_xyz(cm_xyz_raw_t a, cm_xyz_raw_t b)
{
    const int64_t dx = (int32_t)a.x - (int32_t)b.x;
    const int64_t dy = (int32_t)a.y - (int32_t)b.y;
    const int64_t dz = (int32_t)a.z - (int32_t)b.z;
    return (uint64_t)(dx * dx + dy * dy + dz * dz);
}

static uint64_t absdiff_u64(uint64_t a, uint64_t b)
{
    return (a >= b) ? (a - b) : (b - a);
}

/* Q8 norm in RAW LSB units. The <<16 shift is safe for int16 XYZ.
 * sqrt(square_xyz * 2^16) = norm_RAW * 2^8.
 */
static uint32_t norm_q8(uint64_t squared)
{
    return isqrt_u64(squared << (2U * ML_Q8_SHIFT));
}

/* Integer thresholds for squared norms. For strict comparisons:
 * (norm * sens < thr) <=> norm_squared <= (thr^2 - 1)/sens^2.
 * (norm * sens > thr) <=> norm_squared >  (thr^2)/sens^2.
 * Physical quantities are integers in micro-units.
 */
static uint64_t thr_sq_lt(uint64_t threshold_micro, uint32_t sens_micro)
{
    const uint64_t t2 = threshold_micro * threshold_micro;
    const uint64_t s2 = (uint64_t)sens_micro * sens_micro;
    return (t2 - 1ULL) / s2;
}
static uint64_t thr_sq_gt(uint64_t threshold_micro, uint32_t sens_micro)
{
    const uint64_t t2 = threshold_micro * threshold_micro;
    const uint64_t s2 = (uint64_t)sens_micro * sens_micro;
    return t2 / s2;
}

typedef struct {
    uint64_t acc_l1_q8ug;
    uint64_t acc_l1_early_q8ug;
    uint64_t imp_2g_q8ug;
    uint64_t sum_vjerk_sq;
    uint16_t n_lt_03, n_lt_05, max_run_lt_05, run_lt_05, n_gt_4;
    int64_t start_xyz[3], end_xyz[3];

    uint64_t gyr_sum_mag_q8;   /* sum of gyro norms in RAW LSB * 256 */
    uint64_t gyr_sum_sq;       /* sum of squared RAW gyro vector norms */
    uint64_t gyr_imp_100_q8udps;
    uint64_t gyr_max_sq;
    uint16_t gyr_gt_100, gyr_gt_200;

    cm_xyz_raw_t previous_xl;
    bool previous_valid;
    uint16_t samples;
} ml_accumulators_t;

static ML_Window_t ml_win;
static ml_accumulators_t metrics;

static struct {
    uint32_t xl_sens_ug;
    uint32_t gy_sens_udps;
    uint64_t acc_lt03_sq, acc_lt05_sq, acc_gt4_sq;
    uint64_t gyr_gt100_sq, gyr_gt200_sq;
    bool valid;
} ml_cfg;

static float last_features[TARLO_N_FEATURES];
static bool has_features;
/* Prevent multiple matcher iterations from counting the same XL timestamp. */
static bool last_xl_ts_valid;
static uint32_t last_xl_ts;

static void metrics_reset(void)
{
    memset(&metrics, 0, sizeof(metrics));
}

static void ml_pre_push(cm_xyz_raw_t xl)
{
    ml_win.pre_buffer[ml_win.pre_head] = xl;
    ml_win.pre_head = (uint16_t)((ml_win.pre_head + 1U) % ML_N_PRE_SAMPLES);
    if (ml_win.pre_count < ML_N_PRE_SAMPLES) ml_win.pre_count++;
}

static void metrics_update(cm_xyz_raw_t xl, cm_xyz_raw_t gy)
{
    const uint16_t i = metrics.samples; /* index across complete PRE+POST window */
    const uint64_t a_sq = square_xyz(xl);

    /* Thresholds: no root and no floating-point */
    if (a_sq <= ml_cfg.acc_lt03_sq) metrics.n_lt_03++;
    if (a_sq <= ml_cfg.acc_lt05_sq) {
        metrics.n_lt_05++;
        metrics.run_lt_05++;
        if (metrics.run_lt_05 > metrics.max_run_lt_05)
            metrics.max_run_lt_05 = metrics.run_lt_05;
    } else {
        metrics.run_lt_05 = 0U;
    }
    if (a_sq > ml_cfg.acc_gt4_sq) metrics.n_gt_4++;

    /* Q8 integer norm, used by all absolute-deviation/impulse features. */
    const uint64_t a_q8ug = (uint64_t)norm_q8(a_sq) * ml_cfg.xl_sens_ug;
    const uint64_t acc_dev = absdiff_u64(a_q8ug, ML_ACC_ONE_Q8);
    metrics.acc_l1_q8ug += acc_dev;
    if (i >= ML_N_PRE_SAMPLES && i < ML_N_PRE_SAMPLES + ML_N_EARLY_SAMPLES)
        metrics.acc_l1_early_q8ug += acc_dev;
    if (a_q8ug > 2ULL * ML_ACC_ONE_Q8)
        metrics.imp_2g_q8ug += a_q8ug - 2ULL * ML_ACC_ONE_Q8;

    /* Python: np.diff(acc_xyz), not a time derivative. Exactly N-1 differences. */
    if (metrics.previous_valid) metrics.sum_vjerk_sq += square_diff_xyz(xl, metrics.previous_xl);
    metrics.previous_xl = xl;
    metrics.previous_valid = true;

    /* Python cosine uses k=25: first 25 and last 25 vectors. */
    if (i < ML_COS_SAMPLES) {
        metrics.start_xyz[0] += xl.x;
        metrics.start_xyz[1] += xl.y;
        metrics.start_xyz[2] += xl.z;
    }
    if (i >= ML_N_WINDOW_SAMPLES - ML_COS_SAMPLES) {
        metrics.end_xyz[0] += xl.x;
        metrics.end_xyz[1] += xl.y;
        metrics.end_xyz[2] += xl.z;
    }

    /* PRE receives {0,0,0}. In POST, GY must be matched to the XL timestamp. */
    const uint64_t g_sq = square_xyz(gy);
    metrics.gyr_sum_sq += g_sq;
    if (g_sq > metrics.gyr_max_sq) metrics.gyr_max_sq = g_sq;
    if (g_sq > ml_cfg.gyr_gt100_sq) metrics.gyr_gt_100++;
    if (g_sq > ml_cfg.gyr_gt200_sq) metrics.gyr_gt_200++;

    const uint32_t g_mag_q8 = norm_q8(g_sq);
    metrics.gyr_sum_mag_q8 += g_mag_q8;
    const uint64_t g_q8udps = (uint64_t)g_mag_q8 * ml_cfg.gy_sens_udps;
    if (g_q8udps > ML_GYR_100_Q8)
        metrics.gyr_imp_100_q8udps += g_q8udps - ML_GYR_100_Q8;

    metrics.samples++;
}

static void metrics_finalize(float out[TARLO_N_FEATURES])
{
    const float n = (float)ML_N_WINDOW_SAMPLES;
    const float a_scale = (float)ml_cfg.xl_sens_ug / 1000000.0f;  /* g/LSB */
    const float g_scale = (float)ml_cfg.gy_sens_udps / 1000000.0f; /* dps/LSB */
    const float q8_to_micro = 1.0f / (256.0f * 1000000.0f);

    out[TARLO_F_ACC_L1] = (float)metrics.acc_l1_q8ug * (q8_to_micro / n);
    out[TARLO_F_VJERK_RMS] = sqrtf((float)metrics.sum_vjerk_sq / (n - 1.0f)) * a_scale;
    out[TARLO_F_N_LT_03] = (float)metrics.n_lt_03;
    out[TARLO_F_N_LT_05] = (float)metrics.n_lt_05;
    out[TARLO_F_MAX_RUN_LT_05] = (float)metrics.max_run_lt_05;
    out[TARLO_F_N_GT_4] = (float)metrics.n_gt_4;
    out[TARLO_F_IMP_2G] = (float)metrics.imp_2g_q8ug * q8_to_micro;

    /* Identical formula to Python, including 1e-6 on normalized mean vectors. */
    float s[3], e[3];
    const float mean_scale = a_scale / (float)ML_COS_SAMPLES;
    for (unsigned j = 0; j < 3U; ++j) {
        s[j] = (float)metrics.start_xyz[j] * mean_scale;
        e[j] = (float)metrics.end_xyz[j] * mean_scale;
    }
    const float dot = s[0]*e[0] + s[1]*e[1] + s[2]*e[2];
    const float ns = sqrtf(s[0]*s[0] + s[1]*s[1] + s[2]*s[2]);
    const float ne = sqrtf(e[0]*e[0] + e[1]*e[1] + e[2]*e[2]);
    out[TARLO_F_COS_SIM] = dot / (ns * ne + 1e-6f);
    out[TARLO_F_ACC_L1_EARLY] = (float)metrics.acc_l1_early_q8ug *
                                  (q8_to_micro / (float)ML_N_EARLY_SAMPLES);

    out[TARLO_F_GYR_MAX] = sqrtf((float)metrics.gyr_max_sq) * g_scale;
    out[TARLO_F_GYR_RMS] = sqrtf((float)metrics.gyr_sum_sq / n) * g_scale;
    /* Python np.std(norm(gyro)), population std (ddof=0): sqrt(E[g²]-E[g]²). */
    const float g_mean_raw = ((float)metrics.gyr_sum_mag_q8 / (float)ML_Q8_ONE) / n;
    const float g_mean_sq_raw = (float)metrics.gyr_sum_sq / n;
    const float g_var_raw = g_mean_sq_raw - g_mean_raw*g_mean_raw;
    out[TARLO_F_GYR_STD] = sqrtf(g_var_raw > 0.0f ? g_var_raw : 0.0f) * g_scale;
    out[TARLO_F_GYR_SUM] = ((float)metrics.gyr_sum_mag_q8 / (float)ML_Q8_ONE) *
                           (g_scale / (float)ML_ODR_HZ);
    out[TARLO_F_GYR_GT_100] = (float)metrics.gyr_gt_100;
    out[TARLO_F_GYR_GT_200] = (float)metrics.gyr_gt_200;
    out[TARLO_F_GYR_IMP_100] = (float)metrics.gyr_imp_100_q8udps *
                                (q8_to_micro / (float)ML_ODR_HZ);
}

void ml_window_init(void)
{
    memset(&ml_win, 0, sizeof(ml_win));
    memset(&ml_cfg, 0, sizeof(ml_cfg));
    memset(last_features, 0, sizeof(last_features));
    metrics_reset();
    ml_win.state = ML_WIN_IDLE;
    ml_win.ml_class = ML_CLASS_ERR;
    has_features = false;
    last_xl_ts_valid = false;
    last_xl_ts = 0U;
}

void ml_metrics_configure(uint32_t xl_sens_ug, uint32_t gy_sens_udps)
{
    /* Called outside an active window, after FS/BDR configuration. */
    ml_cfg.valid = false;
    if (xl_sens_ug == 0U || gy_sens_udps == 0U) return;
    ml_cfg.xl_sens_ug = xl_sens_ug;
    ml_cfg.gy_sens_udps = gy_sens_udps;
    ml_cfg.acc_lt03_sq = thr_sq_lt(300000ULL, xl_sens_ug);
    ml_cfg.acc_lt05_sq = thr_sq_lt(500000ULL, xl_sens_ug);
    ml_cfg.acc_gt4_sq = thr_sq_gt(4000000ULL, xl_sens_ug);
    ml_cfg.gyr_gt100_sq = thr_sq_gt(100000000ULL, gy_sens_udps);
    ml_cfg.gyr_gt200_sq = thr_sq_gt(200000000ULL, gy_sens_udps);
    ml_cfg.valid = true;
}

void ml_window_reset(void)
{
    ml_win.state = ML_WIN_IDLE;
    ml_win.post_count = 0U;
    metrics_reset();
    /* Preserve the PRE ring and feature snapshot. Result must be read
     * BEFORE this function, because ml_get_results() checks DONE state. */
}

void ml_window_arm(uint32_t impact_ts_raw)
{
    ml_win.impact_ts_raw = impact_ts_raw;
    ml_win.post_count = 0U;
    ml_win.ml_class = ML_CLASS_ERR;
    has_features = false;
    metrics_reset();
    ml_win.state = ml_cfg.valid ? ML_WIN_PRE : ML_WIN_ERROR;
    /* Never reset ml_win.pre_head or ml_win.pre_count here. */
}

void ml_window_process(cm_xyz_raw_t xl, cm_xyz_raw_t gy)
{
    /* The matcher can produce a GY-only timeslot while repeating last XL.
     * Do not count a duplicate XL sample twice (including in PRE history). */
    if (last_xl_ts_valid && xl.raw_time == last_xl_ts) {
    	return;
    }
    last_xl_ts = xl.raw_time;
    last_xl_ts_valid = true;

    if (ml_win.state == ML_WIN_PRE) {
        /* Signed subtraction handles raw 32-bit timestamp rollover provided
         * each compared interval is shorter than 2^31 raw ticks. */
        const int32_t dt = (int32_t)(xl.raw_time - ml_win.impact_ts_raw);
        if (dt >= 0) {
            /* Current sample is the first observed sample at/after impact.
             * The rolling buffer has not been overwritten with it yet. */
            if (ml_win.pre_count != ML_N_PRE_SAMPLES) {
                ml_win.state = ML_WIN_ERROR;
            } else {
                metrics_reset();
                const cm_xyz_raw_t zero_gyro = {0};
                for (uint16_t i = 0U; i < ML_N_PRE_SAMPLES; ++i) {
                    const uint16_t idx = (uint16_t)
                        ((ml_win.pre_head + i) % ML_N_PRE_SAMPLES);
                    metrics_update(ml_win.pre_buffer[idx], zero_gyro);
                }
                ml_win.state = ML_WIN_POST;
            }
        }
    }

    if (ml_win.state == ML_WIN_POST) {
        /* Python zeroes gyro until its start-up. Ignore a stale GY vector
         * whose timestamp does not belong to the current XL sample. */
        if (gy.raw_time != xl.raw_time) {
        	gy = (cm_xyz_raw_t){0};
        }
        metrics_update(xl, gy);
        ++ml_win.post_count;

        if (ml_win.post_count == ML_N_POST_SAMPLES) {
            metrics_finalize(last_features);
            ml_win.ml_class = (ML_predicted_class)tarlo_predict(last_features, NULL);
            ml_win.state = ML_WIN_DONE;
            has_features = true;
        }
    }

    /* Always preserve the latest XL samples, even in IDLE/DONE/ERROR.
     * No clearing at EOS or at ml_window_arm(). */
    ml_pre_push(xl);
}

ML_predicted_class ml_get_results(void)
{
    return (ml_win.state == ML_WIN_DONE) ? ml_win.ml_class : ML_CLASS_ERR;
}

bool ml_is_new_event(void)
{
    /* Original API contract: idle window means next event may be armed. */
    return ml_win.state == ML_WIN_IDLE;
}

bool ml_copy_features(float out_features[TARLO_N_FEATURES])
{
    if (out_features == NULL || !has_features) return false;
    memcpy(out_features, last_features, sizeof(last_features));
    return true;
}





#endif /* ML_MODEL_TYPE == ML_MODEL_MLP */
