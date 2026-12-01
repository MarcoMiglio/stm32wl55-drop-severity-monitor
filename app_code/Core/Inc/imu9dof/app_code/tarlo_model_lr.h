/*
 * tarlo_model.h - modello TARLO generato automaticamente da export_model_to_c.py
 * NON MODIFICARE A MANO: rigenerare dal .joblib.
 *
 * Sorgente     : results/saved_models/logistic_regression_acc_gyro.joblib
 * Generato il  : 2026-11-27 18:10
 * Modello      : Logistic Regression, 21 parametri
 * Scaler       : StandardScaler
 * F1 (CV est.) : 90.7% macro-F1 sulle finestre con trigger
 * Memoria      : ~132 byte di costanti in Flash, stack < 160 byte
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

#define TARLO_N_FEATURES 6
#define TARLO_N_CLASSES  3

typedef enum {
    TARLO_TRANSPORT  = 0,
    TARLO_SEVERITY_1 = 1,
    TARLO_SEVERITY_2 = 2
} tarlo_class_t;

/* Ordine delle feature in ingresso (indice nel vettore feat[]) */
#define TARLO_F_COS_SIM           0   /* cos_sim */
#define TARLO_F_ACC_L1_EARLY      1   /* acc_l1_early */
#define TARLO_F_ACC_FF_PRE        2   /* acc_ff_pre */
#define TARLO_F_GYR_STD           3   /* gyr_std */
#define TARLO_F_GYR_SUM           4   /* gyr_sum */
#define TARLO_F_GYR_IMP_100       5   /* gyr_imp_100 */

static const char *const tarlo_feature_names[TARLO_N_FEATURES] = {
    "cos_sim",
    "acc_l1_early",
    "acc_ff_pre",
    "gyr_std",
    "gyr_sum",
    "gyr_imp_100"
};

/* StandardScaler: x_norm = (feat - MEAN) * INV_STD */
static const float tarlo_MEAN[6] = {
    0.192662224f, 1.0232178f, 13.8959999f, 90.2812729f, 200.278824f, 110.88942f,
};
static const float tarlo_INV_STD[6] = {
    1.64563918f, 1.92142308f, 0.0777244121f, 0.0130311595f, 0.00557137514f, 0.00709156319f,
};

/* Logistic Regression: 6 ingressi -> 3 classi (pesi [classe][ingresso]) */
static const float tarlo_W[18] = {
    1.11966991f, -2.54027343f, -2.1194005f, -3.34462547f, 4.18616009f, -4.53729963f, -0.820087254f, 0.906526029f,
    0.393798202f, 1.81402934f, -4.71528053f, 2.51416516f, -0.29958266f, 1.63374734f, 1.72560227f, 1.53059626f,
    0.529120505f, 2.02313471f,
};
static const float tarlo_B[3] = {
    -3.01403785f, 1.3952055f, 1.61883235f,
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
    for (int o = 0; o < 3; ++o) {
        float v = tarlo_B[o];
        const float *w = &tarlo_W[o * 6];
        for (int i = 0; i < 6; ++i) v += w[i] * x[i];
        scores[o] = v;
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
