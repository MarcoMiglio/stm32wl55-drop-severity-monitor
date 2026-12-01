/*
 * compute_metrics_lr.c - TARLO Logistic Regression (6 features).
 *
 * Uses the same public interface and window handling as compute_metrics_mlp.c.
 * Features and numerical semantics match the Python extract_features()
 * and temporal_features() used for training:
 *   cos_sim, acc_l1_early, acc_ff_pre, gyr_std, gyr_sum, gyr_imp_100.
 *
 * All per-sample operations use integers. Floating point is confined to
 * metrics_finalize() and tarlo_predict().
 */
#include "ml_config.h"
#include "compute_metrics.h"

#if ML_MODEL_TYPE == ML_MODEL_LR

#include "tarlo_model_lr_full.h"

#if ML_N_FEATURES != TARLO_N_FEATURES
#error ML_N_FEATURES does not match the selected trained model
#endif

#include <math.h>
#include <string.h>

#define ML_Q8_SHIFT       8U
#define ML_Q8_ONE         (1UL << ML_Q8_SHIFT)
#define ML_MICRO_PER_UNIT 1000000ULL
#define ML_ONE_G_Q8UG     (ML_MICRO_PER_UNIT * ML_Q8_ONE)
#define ML_GYR_100_Q8UDPS (100ULL * ML_MICRO_PER_UNIT * ML_Q8_ONE)

/* Floor(sqrt(value)) in integer arithmetic; no FPU required. */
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

static uint64_t square_xyz(cm_xyz_raw_t sample)
{
    const int64_t x = sample.x;
    const int64_t y = sample.y;
    const int64_t z = sample.z;
    return (uint64_t)(x*x + y*y + z*z);
}

/* norm of RAW XYZ, multiplied by 256 (Q8 fractional LSBs).
 * sqrt(norm_squared * 2^16) = norm_raw * 2^8.
 * Max norm for int16 axes fits in uint32_t after Q8 scaling. */
static uint32_t norm_q8(uint64_t norm_squared)
{
    return isqrt_u64(norm_squared << (2U * ML_Q8_SHIFT));
}

/* Exact strict threshold for squared integer norms:
 *     norm_raw * sens_micro < threshold_micro
 *     <=> norm_sq <= floor((threshold_micro^2 - 1)/sens_micro^2)
 */
static uint64_t threshold_lt_sq(uint64_t threshold_micro, uint32_t sens_micro)
{
    const uint64_t t2 = threshold_micro * threshold_micro;
    const uint64_t s2 = (uint64_t)sens_micro * sens_micro;
    return (t2 - 1ULL) / s2;
}

static uint64_t absdiff_u64(uint64_t a, uint64_t b)
{
    return a >= b ? a - b : b - a;
}

typedef struct {
    /* cos_sim: sums of XYZ of first and last 25 samples. */
    int64_t start_xyz[3];
    int64_t end_xyz[3];

    /* acc_l1_early: Q8 * micro-g, on POST indices 0..51 only. */
    uint64_t acc_l1_early_q8ug;

    /* acc_ff_pre: number of PRE samples with norm(acc) < 0.5 g. */
    uint16_t acc_ff_pre;

    /* GYRO magnitudes across ALL 468 samples (pre is zero). */
    uint64_t gyr_sum_mag_q8;       /* sum |gyro_RAW| in Q8 LSB */
    uint64_t gyr_sum_sq;           /* sum |gyro_RAW|^2 */
    uint64_t gyr_imp_100_q8udps;  /* sum max(0, |gyro|-100dps) */

    uint16_t samples;             /* index 0..467 */
} ml_accumulators_t;

static ML_Window_t ml_win;
static ml_accumulators_t metrics;

static struct {
    uint32_t xl_sens_ug;         /* micro-g / raw LSB */
    uint32_t gy_sens_udps;       /* micro-dps / raw LSB */
    uint64_t acc_lt05_sq;       /* strict < 0.5g threshold in RAW^2 */
    bool valid;
} ml_cfg;

static float last_features[TARLO_N_FEATURES];
static bool has_features;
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
    if (ml_win.pre_count < ML_N_PRE_SAMPLES) {
        ml_win.pre_count++;
    }
}

static void metrics_update(cm_xyz_raw_t xl, cm_xyz_raw_t gy)
{
    const uint16_t i = metrics.samples;  /* Full window index: 0...467 */

    /* ACC: only PRE free-fall count, early POST L1 and cosine endpoints. */
    if (i < ML_N_PRE_SAMPLES) {
        if (square_xyz(xl) <= ml_cfg.acc_lt05_sq) {
            metrics.acc_ff_pre++;
        }
    }

    if (i >= ML_N_PRE_SAMPLES &&
        i < (ML_N_PRE_SAMPLES + ML_N_EARLY_SAMPLES)) {
        const uint64_t a_q8ug =
            (uint64_t)norm_q8(square_xyz(xl)) * ml_cfg.xl_sens_ug;
        metrics.acc_l1_early_q8ug += absdiff_u64(a_q8ug, ML_ONE_G_Q8UG);
    }

    if (i < ML_COS_SAMPLES) {
        metrics.start_xyz[0] += xl.x;
        metrics.start_xyz[1] += xl.y;
        metrics.start_xyz[2] += xl.z;
    }
    if (i >= (ML_N_WINDOW_SAMPLES - ML_COS_SAMPLES)) {
        metrics.end_xyz[0] += xl.x;
        metrics.end_xyz[1] += xl.y;
        metrics.end_xyz[2] += xl.z;
    }

    /* GYRO: mean of magnitudes, population standard deviation of
     * magnitudes, and integral of the part above 100 dps.
     * PRE is explicitly passed as zero. POST gyro with an unmatched
     * timestamp is zeroed in ml_window_process(). */
    const uint64_t g_sq = square_xyz(gy);
    metrics.gyr_sum_sq += g_sq;

    if (g_sq != 0U) {
        const uint32_t g_q8 = norm_q8(g_sq);
        const uint64_t g_q8udps = (uint64_t)g_q8 * ml_cfg.gy_sens_udps;
        metrics.gyr_sum_mag_q8 += g_q8;
        if (g_q8udps > ML_GYR_100_Q8UDPS) {
            metrics.gyr_imp_100_q8udps += g_q8udps - ML_GYR_100_Q8UDPS;
        }
    }

    metrics.samples++;
}

static void metrics_finalize(float out[TARLO_N_FEATURES])
{
    const float n = (float)ML_N_WINDOW_SAMPLES;
    const float a_scale = (float)ml_cfg.xl_sens_ug / 1000000.0f;
    const float g_scale = (float)ml_cfg.gy_sens_udps / 1000000.0f;
    const float q8_to_micro = 1.0f / (256.0f * 1000000.0f);

    /* Python: cosine of mean XYZ first 25 vs last 25, with +1e-6. */
    float a[3], b[3];
    const float mean_scale = a_scale / (float)ML_COS_SAMPLES;
    for (unsigned j = 0U; j < 3U; ++j) {
        a[j] = (float)metrics.start_xyz[j] * mean_scale;
        b[j] = (float)metrics.end_xyz[j] * mean_scale;
    }
    const float dot = a[0]*b[0] + a[1]*b[1] + a[2]*b[2];
    const float na = sqrtf(a[0]*a[0] + a[1]*a[1] + a[2]*a[2]);
    const float nb = sqrtf(b[0]*b[0] + b[1]*b[1] + b[2]*b[2]);
    out[TARLO_F_COS_SIM] = dot / (na*nb + 1e-6f);

    /* Python: mean(abs(acc[52:104] - 1.0)), in g. */
    out[TARLO_F_ACC_L1_EARLY] = (float)metrics.acc_l1_early_q8ug *
        (q8_to_micro / (float)ML_N_EARLY_SAMPLES);

    /* Python: sum(acc[:52] < 0.5), an integer count. */
    out[TARLO_F_ACC_FF_PRE] = (float)metrics.acc_ff_pre;

    /* Python: std(norm(gyro)) with ddof=0 over all 468 elements. */
    const float g_mean_raw = ((float)metrics.gyr_sum_mag_q8 / (float)ML_Q8_ONE) / n;
    const float g_mean_sq_raw = (float)metrics.gyr_sum_sq / n;
    const float g_var_raw = g_mean_sq_raw - g_mean_raw*g_mean_raw;
    out[TARLO_F_GYR_STD] = sqrtf(g_var_raw > 0.0f ? g_var_raw : 0.0f) * g_scale;

    /* Python: sum(norm(gyro)) / 104, in degrees. */
    out[TARLO_F_GYR_SUM] = ((float)metrics.gyr_sum_mag_q8 / (float)ML_Q8_ONE) *
        (g_scale / (float)ML_ODR_HZ);

    /* Python: sum(max(0, norm(gyro) - 100)) / 104, degrees. */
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
    ml_cfg.valid = false;
    if (xl_sens_ug == 0U || gy_sens_udps == 0U) return;
    ml_cfg.xl_sens_ug = xl_sens_ug;
    ml_cfg.gy_sens_udps = gy_sens_udps;
    ml_cfg.acc_lt05_sq = threshold_lt_sq(500000ULL, xl_sens_ug);
    ml_cfg.valid = true;
}

void ml_window_reset(void)
{
    ml_win.state = ML_WIN_IDLE;
    ml_win.post_count = 0U;
    metrics_reset();
    /* Preserve last_features and pre_buffer through EOS. */
}

void ml_window_arm(uint32_t impact_ts_raw)
{
    ml_win.impact_ts_raw = impact_ts_raw;
    ml_win.post_count = 0U;
    ml_win.ml_class = ML_CLASS_ERR;
    has_features = false;
    metrics_reset();
    ml_win.state = ml_cfg.valid ? ML_WIN_PRE : ML_WIN_ERROR;
    /* Preserve PRE history through close/arm. */
}

void ml_window_process(cm_xyz_raw_t xl, cm_xyz_raw_t gy)
{
    /* The matcher may repeat XL on a GY-only time slot. */
    if (last_xl_ts_valid && xl.raw_time == last_xl_ts) return;
    last_xl_ts = xl.raw_time;
    last_xl_ts_valid = true;

    if (ml_win.state == ML_WIN_PRE) {
        /* Wrap-safe signed difference for intervals < 2^31 RAW ticks. */
        const int32_t dt = (int32_t)(xl.raw_time - ml_win.impact_ts_raw);
        if (dt >= 0) {
            if (ml_win.pre_count != ML_N_PRE_SAMPLES) {
                ml_win.state = ML_WIN_ERROR;
            } else {
                metrics_reset();
                const cm_xyz_raw_t zero_gy = {0};
                for (uint16_t i = 0U; i < ML_N_PRE_SAMPLES; ++i) {
                    const uint16_t idx = (uint16_t)
                        ((ml_win.pre_head + i) % ML_N_PRE_SAMPLES);
                    metrics_update(ml_win.pre_buffer[idx], zero_gy);
                }
                ml_win.state = ML_WIN_POST;
            }
        }
    }

    if (ml_win.state == ML_WIN_POST) {
			if (gy.raw_time != xl.raw_time) gy = (cm_xyz_raw_t){0};
			metrics_update(xl, gy);
			ml_win.post_count++;

			if (ml_win.post_count == ML_N_POST_SAMPLES)
			{
				tarlo_uq_t out = {0};

				/* Finalize 6 features */
				metrics_finalize(last_features);

				/* Classification + uncertainty estimation */
				ml_win.ml_class =
						(ML_predicted_class)tarlo_predict_uq(last_features, &out);

				/* Probability of predicted class */
				ml_win.class_prob_int =
						(uint16_t)(out.p_pc * 10000.0f + 0.5f);

				/* Extended uncertainty */
				ml_win.p_pc_HI_int =
						(uint16_t)(out.p_hi * 10000.0f + 0.5f);

				ml_win.p_pc_LO_int =
						(uint16_t)(out.p_lo * 10000.0f + 0.5f);

				ml_win.state = ML_WIN_DONE;
				has_features = true;
			}
    }

    /* Update history also in IDLE/DONE/ERROR and while processing POST. */
    ml_pre_push(xl);
}

ML_window_results_t ml_get_results(void)
{
	ML_window_results_t res = {
		.window_class = ML_CLASS_ERR,
	};

	/* Quick exit in case of error */
	if (ml_win.state != ML_WIN_DONE) return res;

	res.window_class   = ml_win.ml_class;
	res.class_prob_int = ml_win.class_prob_int;
	res.p_pc_HI_int    = ml_win.p_pc_HI_int;
	res.p_pc_LO_int    = ml_win.p_pc_LO_int;

	return res;
}

bool ml_is_new_event(void)
{
    return ml_win.state == ML_WIN_IDLE;
}

bool ml_copy_features(float out_features[ML_N_FEATURES])
{
    if (out_features == NULL || !has_features) return false;
    memcpy(out_features, last_features, sizeof(last_features));
    return true;
}

#endif /* ML_MODEL_TYPE == ML_MODEL_LR */
