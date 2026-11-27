/*
 * tarlo_model.h - modello TARLO generato automaticamente da export_model_to_c.py
 * NON MODIFICARE A MANO: rigenerare dal .joblib.
 *
 * Sorgente     : results/saved_models/mlp_acc_gyro.joblib
 * Generato il  : 2026-11-25 15:01
 * Modello      : MLP 16 -> 4 -> 3, attivazione relu, 83 parametri
 * Scaler       : StandardScaler
 * F1 (CV est.) : 90.9% macro-F1 sulle finestre con trigger
 * Memoria      : ~460 byte di costanti in Flash, stack < 320 byte
 *
 * Contesto di acquisizione (deve coincidere con il firmware):
 *   ODR 104 Hz, finestra 0.5 s prima + 4 s dopo il trigger (|a| >= 2 g),
 *   trigger all'indice 52, giroscopio a zero fino all'accensione (T_GY_ON 100-200 ms (casuale in training)).
 *   Accelerazione in g, velocità angolare in dps.
 *
 * Uso:
 *   float feat[TARLO_N_FEATURES];          // riempito nell'ordine TARLO_F_* qui sotto
 *   float scores[TARLO_N_CLASSES];         // opzionale, può essere NULL
 *   tarlo_class_t c = tarlo_predict(feat, scores);
 */
#ifndef TARLO_MODEL_H
#define TARLO_MODEL_H

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TARLO_N_FEATURES 16
#define TARLO_N_CLASSES  3

typedef enum {
    TARLO_TRANSPORT  = 0,
    TARLO_SEVERITY_1 = 1,
    TARLO_SEVERITY_2 = 2
} tarlo_class_t;

/* Ordine delle feature in ingresso (indice nel vettore feat[]) */
#define TARLO_F_ACC_L1            0   /* acc_l1 */
#define TARLO_F_VJERK_RMS         1   /* vjerk_rms */
#define TARLO_F_N_LT_03           2   /* n_lt_03 */
#define TARLO_F_N_LT_05           3   /* n_lt_05 */
#define TARLO_F_MAX_RUN_LT_05     4   /* max_run_lt_05 */
#define TARLO_F_N_GT_4            5   /* n_gt_4 */
#define TARLO_F_IMP_2G            6   /* imp_2g */
#define TARLO_F_COS_SIM           7   /* cos_sim */
#define TARLO_F_ACC_L1_EARLY      8   /* acc_l1_early */
#define TARLO_F_GYR_MAX           9   /* gyr_max */
#define TARLO_F_GYR_RMS          10   /* gyr_rms */
#define TARLO_F_GYR_STD          11   /* gyr_std */
#define TARLO_F_GYR_SUM          12   /* gyr_sum */
#define TARLO_F_GYR_GT_100       13   /* gyr_gt_100 */
#define TARLO_F_GYR_GT_200       14   /* gyr_gt_200 */
#define TARLO_F_GYR_IMP_100      15   /* gyr_imp_100 */

static const char *const tarlo_feature_names[TARLO_N_FEATURES] = {
    "acc_l1",
    "vjerk_rms",
    "n_lt_03",
    "n_lt_05",
    "max_run_lt_05",
    "n_gt_4",
    "imp_2g",
    "cos_sim",
    "acc_l1_early",
    "gyr_max",
    "gyr_rms",
    "gyr_std",
    "gyr_sum",
    "gyr_gt_100",
    "gyr_gt_200",
    "gyr_imp_100"
};

/* StandardScaler: x_norm = (feat - MEAN) * INV_STD */
static const float tarlo_MEAN[16] = {
    0.237143248f, 1.07039917f, 16.4426975f, 28.4269657f, 16.7438202f, 6.32584286f,
    39.6908684f, 0.280908167f, 0.824308157f, 519.261902f, 108.190193f, 93.6459045f,
    227.32193f, 67.1842728f, 35.7235947f, 124.387009f,
};
static const float tarlo_INV_STD[16] = {
    9.0494957f, 1.94590223f, 0.0580758266f, 0.0448204912f, 0.0814723819f, 0.211333588f,
    0.0326950103f, 1.58921492f, 1.92172241f, 0.00226650084f, 0.0112308888f, 0.0124002313f,
    0.00522558251f, 0.0177637842f, 0.0256206691f, 0.00659869006f,
};

/* Strato 1: 16 -> 4 (pesi [uscita][ingresso]) */
static const float tarlo_W1[64] = {
    -0.162039742f, -0.650728345f, 0.213735014f, 0.266425073f, 1.41805542f, 0.524415135f, 0.105196334f, -0.307108581f,
    0.544117928f, -0.773499608f, 0.577070415f, 0.581433237f, 0.452769518f, 0.57513833f, -1.03983915f, 0.687983632f,
    0.126824975f, 0.041027952f, -1.18816566f, -0.189025372f, 0.629376352f, 0.0834386796f, 0.173915491f, 0.533234298f,
    0.732688487f, 0.383032441f, -0.457730234f, -0.650562108f, 0.451141119f, -0.112500139f, 0.527804494f, 0.625117958f,
    0.952921212f, -1.09837067f, -0.611666799f, -0.304268867f, -0.518841445f, -0.156099558f, -0.480166256f, 0.968888342f,
    -0.621139884f, -0.405724138f, -0.476772606f, -0.584239364f, -0.10610456f, 0.654418647f, -0.339795649f, -0.996326149f,
    -1.3211329f, -0.00127802941f, 0.0118918484f, -0.0583576299f, 0.838567615f, 0.43660447f, 0.325367898f, -0.206069827f,
    0.870417476f, 0.0792162269f, 0.504071414f, 0.750617146f, -0.531313598f, -0.420399487f, 0.139614552f, -0.0757552236f,
};
static const float tarlo_B1[4] = {
    -0.833132565f, 1.11642528f, 1.18689036f, 2.27701855f,
};
/* Strato 2: 4 -> 3 (pesi [uscita][ingresso]) */
static const float tarlo_W2[12] = {
    -0.0222041905f, -0.511976779f, 1.70548022f, -1.31581771f,
    -1.81778753f, -1.16478229f, 0.170415089f, 1.63844669f,
    1.83073008f, 1.6900903f, -1.89552248f, -0.296215743f,
};
static const float tarlo_B2[3] = {
    -0.0102711795f, -0.240476817f, 0.838272631f,
};

/*
 * Inferenza. feat: vettore di TARLO_N_FEATURES feature grezze (NON normalizzate).
 * scores (opzionale): punteggi per classe (logit / probabilità della foglia), utili per una soglia
 * di confidenza. Ritorna la classe con punteggio massimo.
 */
static inline tarlo_class_t tarlo_predict(const float feat[TARLO_N_FEATURES], float scores_out[TARLO_N_CLASSES])
{
    float x[TARLO_N_FEATURES];
    for (int i = 0; i < TARLO_N_FEATURES; ++i) x[i] = (feat[i] - tarlo_MEAN[i]) * tarlo_INV_STD[i];
    float scores[TARLO_N_CLASSES];
    float buf_a[16], buf_b[16];
    const float *in = x;
    float *out = buf_a;
    /* strato 1 */
    for (int o = 0; o < 4; ++o) {
        float v = tarlo_B1[o];
        const float *w = &tarlo_W1[o * 16];
        for (int i = 0; i < 16; ++i) v += w[i] * in[i];
        out[o] = (v > 0.0f ? v : 0.0f);
    }
    in = out;
    out = (out == buf_a) ? buf_b : buf_a;
    /* strato 2 */
    for (int o = 0; o < 3; ++o) {
        float v = tarlo_B2[o];
        const float *w = &tarlo_W2[o * 4];
        for (int i = 0; i < 4; ++i) v += w[i] * in[i];
        scores[o] = v;   /* logit (softmax non necessaria per l'argmax) */
    }
    int best = 0;
    for (int o = 1; o < TARLO_N_CLASSES; ++o) if (scores[o] > scores[best]) best = o;
    if (scores_out != NULL) for (int o = 0; o < TARLO_N_CLASSES; ++o) scores_out[o] = scores[o];
    return (tarlo_class_t)best;
}

#ifdef __cplusplus
}
#endif
#endif /* TARLO_MODEL_H */
