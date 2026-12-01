/*
 * tarlo_model.h - modello TARLO generato automaticamente da export_model_to_c.py
 * NON MODIFICARE A MANO: rigenerare dal .joblib.
 *
 * Sorgente     : results/saved_models/logistic_regression_acc_gyro.joblib
 * Generato il  : 2026-11-30 17:25
 * Modello      : Logistic Regression, 21 parametri
 * Scaler       : StandardScaler
 * F1 (CV est.) : 89.2% macro-F1 sulle finestre con trigger
 * Memoria      : ~4232 byte di costanti in Flash, stack < 160 byte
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
 * Incertezza  : tarlo_predict_uq() con ensemble di 30 modelli + budget GUM
 *               (copertura 95%, k di Student). Ensemble: results_uq/uq_ensemble_deploy.joblib
 *   tarlo_uq_t r;
 *   tarlo_predict_uq(feat, &r);    // r.cls, r.p_pc, r.L, r.U (logit), r.p_lo, r.p_hi, r.ambiguous, u_* (logit)
 */
#ifndef TARLO_MODEL_H
#define TARLO_MODEL_H

#include <stdint.h>
#include <stddef.h>
#include <math.h>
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

/* ============ INCERTEZZA (ensemble + budget GUM in scala logit) ============
 * Misurando: L = logit(p_pc) = z_c - log(sum_(k != c) exp z_k)   (z = score del modello, prima della softmax)
 * Intervallo in probabilità: [sigmoid(L - U), sigmoid(L + U)] -> asimmetrico, sempre in (0, 1).
 * Evento ambiguo: m = log(p_pc / p_seconda) = z_c - z_seconda, ambiguo se m - U_m <= 0. */
#define TARLO_N_ENSEMBLE   30
#define TARLO_N_CAL_BINS   4
#define TARLO_N_KTAB       13
#define TARLO_COVERAGE     0.949999988f
#define TARLO_EPI_A_SCALE  1.01653004f   /* sqrt(1 + 1/N): incertezza predittiva del modello singolo */
#define TARLO_NU_EPI_A     29.0f   /* gradi di libertà epistemica A = N - 1 */
#define TARLO_U_ALE_A      0.0182121508f   /* aleatoria A su L (rumore), costante: u_rms */
#define TARLO_U_ALE_B      0.135885745f   /* aleatoria B su L (specifiche), costante: u_rms */
#define TARLO_U_ALE_A_M    0.0190064739f   /* aleatoria A su m */
#define TARLO_U_ALE_B_M    0.140614763f   /* aleatoria B su m */

/* Ensemble di 30 x Logistic Regression (bootstrap del dataset completo): scaler e pesi per modello */
static const float tarlo_ENS_MEAN[30][6] = {
    {0.155344054f, 1.07679915f, 14.2213335f, 93.6754684f, 212.089706f, 118.697762f},
    {0.161408141f, 1.04755461f, 13.1599998f, 96.3394928f, 212.568665f, 120.938103f},
    {0.19603458f, 1.00790405f, 13.8186665f, 88.4987488f, 198.236694f, 109.241882f},
    {0.168003544f, 1.02463639f, 13.333333f, 96.3715057f, 213.194962f, 122.054558f},
    {0.219395027f, 0.991126001f, 14.109333f, 86.4738617f, 199.13028f, 107.070435f},
    {0.17568621f, 1.06904054f, 14.1359997f, 89.8705139f, 195.514664f, 108.527893f},
    {0.217856213f, 1.02679968f, 13.2373333f, 88.9637146f, 195.82576f, 107.866814f},
    {0.20260182f, 0.985099792f, 13.1706667f, 90.6795807f, 201.864395f, 113.728622f},
    {0.171247035f, 0.985490859f, 12.8559999f, 92.6121902f, 213.972061f, 119.175728f},
    {0.175631121f, 1.02685833f, 13.408f, 92.9478683f, 204.815506f, 118.318336f},
    {0.185554624f, 0.974380016f, 13.5493336f, 87.7064362f, 198.292953f, 105.558449f},
    {0.209660113f, 1.04410267f, 14.5066671f, 92.0891647f, 200.402695f, 111.541954f},
    {0.225389719f, 1.06529307f, 13.6293335f, 87.4174194f, 194.347076f, 101.119987f},
    {0.189825803f, 1.03564858f, 13.2266665f, 93.1914215f, 202.181305f, 116.347168f},
    {0.161879897f, 1.01193666f, 13.482667f, 82.1408844f, 178.930481f, 94.3931046f},
    {0.197764799f, 1.02678418f, 14.3120003f, 87.4743958f, 192.517166f, 107.628517f},
    {0.203540847f, 0.983272552f, 13.1040001f, 89.0818634f, 206.701965f, 107.826721f},
    {0.249838859f, 0.973181605f, 14.2399998f, 78.5147858f, 180.960907f, 91.4661407f},
    {0.184587568f, 1.07357061f, 13.7866669f, 90.3059845f, 191.733185f, 108.228203f},
    {0.198595688f, 1.03077459f, 14.2666664f, 88.7709885f, 190.61235f, 106.870575f},
    {0.194116488f, 1.0481106f, 14.1706667f, 86.9981995f, 192.594818f, 101.434036f},
    {0.234943017f, 1.02264345f, 13.4239998f, 83.8768616f, 188.131363f, 99.1728363f},
    {0.169271067f, 1.0027622f, 12.7573338f, 89.7248077f, 211.292068f, 113.205696f},
    {0.173781916f, 1.05123544f, 13.597333f, 94.9480362f, 208.320526f, 117.209015f},
    {0.229523271f, 1.04548168f, 14.965333f, 90.1259995f, 200.990051f, 109.710136f},
    {0.226464704f, 0.9848997f, 14.4639997f, 85.1094971f, 187.765915f, 101.865807f},
    {0.145926774f, 1.02761352f, 14.1013336f, 91.6479263f, 197.937378f, 109.744598f},
    {0.231895849f, 1.00664997f, 13.9173336f, 91.4496841f, 202.998718f, 112.938225f},
    {0.191923141f, 1.01712525f, 14.4879999f, 95.8098984f, 209.678452f, 121.795044f},
    {0.166672915f, 0.994057417f, 14.6773329f, 82.934761f, 181.664536f, 96.5113068f}
};
static const float tarlo_ENS_INV_STD[30][6] = {
    {1.63933003f, 1.95782018f, 0.0781462267f, 0.0126275094f, 0.00539784599f, 0.00669681653f},
    {1.64128411f, 1.90066218f, 0.0788506195f, 0.0124108829f, 0.00544031058f, 0.00687804865f},
    {1.69734347f, 1.93926215f, 0.0793566331f, 0.0132381478f, 0.00562531967f, 0.00717695337f},
    {1.6105684f, 2.0419569f, 0.0781610534f, 0.012694465f, 0.00535652321f, 0.00667464128f},
    {1.61410558f, 1.990821f, 0.0792669356f, 0.0132989269f, 0.00548310392f, 0.00694247475f},
    {1.72449446f, 1.86117196f, 0.0780792236f, 0.0132723264f, 0.00559251755f, 0.0071755969f},
    {1.66361225f, 1.91476226f, 0.0803849697f, 0.0124877691f, 0.00552415382f, 0.00704423338f},
    {1.52710605f, 2.02969933f, 0.0778561383f, 0.0125548095f, 0.00544064119f, 0.00676746806f},
    {1.62791073f, 1.97700214f, 0.0782676637f, 0.0123130707f, 0.00514063844f, 0.00648427662f},
    {1.64899909f, 1.92397952f, 0.0795687735f, 0.0125202779f, 0.00533627812f, 0.00664872164f},
    {1.65833592f, 2.02547002f, 0.0768238381f, 0.0128123378f, 0.00567402272f, 0.00718092779f},
    {1.63296378f, 1.97032309f, 0.0794821605f, 0.0127512757f, 0.00552586326f, 0.00690085208f},
    {1.54348195f, 1.84692049f, 0.0778118744f, 0.014215759f, 0.00615235884f, 0.00800936483f},
    {1.65418077f, 1.96888328f, 0.0817647651f, 0.0128699355f, 0.00552969147f, 0.00703090569f},
    {1.63715422f, 1.88710177f, 0.0805226117f, 0.0141061777f, 0.00605004653f, 0.0080579035f},
    {1.71451557f, 1.90820003f, 0.0774444938f, 0.0130786402f, 0.00565067818f, 0.00726604555f},
    {1.63319278f, 1.94903862f, 0.0776706338f, 0.0134948371f, 0.0057477341f, 0.00712293712f},
    {1.6829921f, 1.95185912f, 0.0777648538f, 0.0144355446f, 0.00592601858f, 0.00813909806f},
    {1.6598711f, 1.84197879f, 0.0798331425f, 0.0137623157f, 0.00583106605f, 0.00758711575f},
    {1.67441785f, 2.04999852f, 0.0772097036f, 0.0132939741f, 0.00575180771f, 0.00736941211f},
    {1.72904813f, 1.91313136f, 0.0775247663f, 0.0134054599f, 0.00591402454f, 0.00763072027f},
    {1.62286782f, 1.90029657f, 0.0801603347f, 0.0146419564f, 0.00604937784f, 0.00818829704f},
    {1.63719058f, 1.930884f, 0.0780583844f, 0.0126866885f, 0.00522006955f, 0.00662599644f},
    {1.62682998f, 1.76310503f, 0.0773852915f, 0.0127948364f, 0.00558983255f, 0.00699697388f},
    {1.7158612f, 1.90692592f, 0.0754575953f, 0.012965899f, 0.00564058265f, 0.00708352448f},
    {1.6495415f, 2.05411506f, 0.0775582194f, 0.0135769947f, 0.00584722217f, 0.00758979749f},
    {1.64935935f, 1.89113533f, 0.0794658214f, 0.0133440662f, 0.00583713176f, 0.00745367259f},
    {1.67816269f, 1.9779731f, 0.0787331983f, 0.012457706f, 0.00539009087f, 0.00669410359f},
    {1.62016356f, 1.91774988f, 0.0763822123f, 0.0127207348f, 0.00527029904f, 0.00652060006f},
    {1.59039509f, 1.9235971f, 0.0759718418f, 0.0140614789f, 0.00592341553f, 0.00768117514f}
};
static const float tarlo_ENS_W1[30][3][6] = {
    {{1.57280791f, -2.43462038f, -2.58510852f, -3.6851716f, 4.23653984f, -4.86453629f}, {-1.26482356f, 0.877041042f, 0.43086949f, 2.24832201f, -4.27298355f, 1.50079191f}, {-0.307984382f, 1.5575794f, 2.15423894f, 1.43684971f, 0.0364437662f, 3.36374426f}},
    {{1.62226439f, -2.40143251f, -2.76179814f, -2.6495657f, 2.91096568f, -4.40149879f}, {-1.0620631f, 0.902413666f, 0.932848275f, 1.06766307f, -4.64186192f, 3.86612511f}, {-0.560201287f, 1.49901879f, 1.82894981f, 1.58190262f, 1.73089612f, 0.535373449f}},
    {{1.18155789f, -2.55851054f, -2.43799424f, -3.3702774f, 4.49587917f, -5.01764488f}, {-0.903645992f, 0.883044362f, 0.516592681f, 2.24365854f, -5.1370225f, 2.46946621f}, {-0.277911931f, 1.67546618f, 1.9214015f, 1.12661874f, 0.641143322f, 2.54817867f}},
    {{0.220043734f, -3.19008732f, -2.65225029f, -2.98437095f, 4.35258198f, -5.09189224f}, {-0.330293417f, 1.21351767f, 0.702347398f, 2.12375188f, -4.35624456f, 1.23158085f}, {0.110249683f, 1.97656953f, 1.94990301f, 0.860619009f, 0.00366244488f, 3.86031127f}},
    {{1.19579411f, -1.59025967f, -1.93039393f, -4.51361179f, 4.21899033f, -3.35542798f}, {-0.801947713f, 0.461180896f, 0.248172566f, 2.03956342f, -4.79495955f, 2.04757476f}, {-0.393846363f, 1.12907875f, 1.68222141f, 2.47404838f, 0.57596916f, 1.3078531f}},
    {{0.805028439f, -2.76913071f, -2.25762367f, -3.75900769f, 4.57995415f, -4.13002491f}, {-0.702872813f, 0.968474209f, 0.868456841f, 1.19655716f, -6.06859875f, 4.44237661f}, {-0.102155633f, 1.80065656f, 1.38916683f, 2.56245065f, 1.48864508f, -0.312351555f}},
    {{0.994184911f, -2.65220404f, -1.9516573f, -3.67530799f, 3.56075311f, -3.16899228f}, {-1.00358403f, 0.868103743f, 0.596463203f, 1.96186948f, -5.1394558f, 2.74304175f}, {0.00939913001f, 1.78410017f, 1.35519409f, 1.71343851f, 1.57870233f, 0.425950557f}},
    {{1.36232889f, -2.84900546f, -1.84269536f, -4.42775583f, 4.45809746f, -3.37726998f}, {-0.899389267f, 1.10006106f, 0.0802552477f, 2.39039946f, -5.08795404f, 1.92513072f}, {-0.46293968f, 1.7489444f, 1.76244009f, 2.03735638f, 0.629856884f, 1.45213914f}},
    {{1.14127719f, -2.28479409f, -1.72593248f, -4.27216721f, 4.6202693f, -4.1636939f}, {-0.838168919f, 0.908547103f, 0.0185376797f, 1.31773162f, -5.47936535f, 3.53531456f}, {-0.303108335f, 1.37624693f, 1.70739472f, 2.95443535f, 0.85909611f, 0.628379166f}},
    {{1.9622252f, -1.56749725f, -1.62619901f, -5.41552734f, 4.99852276f, -3.5758636f}, {-1.23030317f, 0.464663714f, 0.17074123f, 2.50444007f, -4.49631548f, 1.22768939f}, {-0.731921971f, 1.10283351f, 1.45545781f, 2.91108751f, -0.502207637f, 2.3481741f}},
    {{1.45842648f, -2.36450648f, -2.0351572f, -4.02734041f, 4.73619699f, -4.16344166f}, {-0.882416785f, 0.642810404f, 0.602318406f, 3.19361877f, -5.29641199f, 2.0076611f}, {-0.576009691f, 1.72169614f, 1.4328388f, 0.833721697f, 0.560214877f, 2.15578079f}},
    {{1.95953858f, -2.15501189f, -2.51130486f, -4.46350241f, 2.97694564f, -3.00579429f}, {-1.28985786f, 0.936430871f, 0.609790683f, 1.65744615f, -3.86133456f, 2.01571393f}, {-0.669680774f, 1.21858108f, 1.90151417f, 2.80605602f, 0.884388804f, 0.990080416f}},
    {{1.71693552f, -2.93839335f, -2.05977869f, -3.58759189f, 4.26912212f, -4.29920578f}, {-1.23531282f, 1.11192071f, 0.248364955f, 1.99759901f, -4.79073191f, 2.43135095f}, {-0.481622696f, 1.82647252f, 1.81141376f, 1.58999276f, 0.521609604f, 1.86785483f}},
    {{1.00066447f, -2.33085203f, -1.9335252f, -3.71516728f, 4.68670893f, -5.09067345f}, {-0.76661855f, 0.766798854f, 0.363642424f, 3.00307703f, -5.3457756f, 1.83484709f}, {-0.234045982f, 1.56405318f, 1.56988275f, 0.712090135f, 0.659066498f, 3.25582647f}},
    {{1.42929053f, -2.80472636f, -2.3304379f, -3.40358138f, 4.79278183f, -4.71280193f}, {-0.985378563f, 1.11560988f, 0.461870313f, 0.972046077f, -4.94271088f, 3.30843449f}, {-0.443912029f, 1.68911636f, 1.86856759f, 2.43153548f, 0.14992936f, 1.40436757f}},
    {{1.47671354f, -2.72226763f, -2.21875453f, -4.0048337f, 4.65080929f, -4.44438601f}, {-1.11110973f, 1.16720116f, 0.591680348f, 0.777307808f, -5.04739714f, 4.00062799f}, {-0.365603834f, 1.55506659f, 1.62707412f, 3.22752571f, 0.396587759f, 0.443758011f}},
    {{0.864730656f, -2.63709593f, -1.87049103f, -2.78758669f, 4.62000227f, -5.62047815f}, {-0.670474768f, 0.981238484f, 0.189592391f, 1.34754372f, -5.393291f, 3.87444329f}, {-0.194255903f, 1.65585756f, 1.68089867f, 1.44004309f, 0.773288608f, 1.74603486f}},
    {{1.0790379f, -2.99466038f, -2.45465803f, -3.19276667f, 2.29558873f, -2.47712851f}, {-0.815291286f, 1.16096282f, 0.561761856f, 2.00716329f, -3.6556325f, 1.05056262f}, {-0.263746649f, 1.83369756f, 1.89289629f, 1.18560338f, 1.360044f, 1.42656577f}},
    {{0.654655159f, -2.87964416f, -2.40186524f, -3.84291434f, 4.50296307f, -4.1092639f}, {-0.482789099f, 0.738739252f, 0.395410687f, 2.41144753f, -5.21421337f, 2.01104784f}, {-0.17186603f, 2.1409049f, 2.00645447f, 1.43146658f, 0.711250246f, 2.0982163f}},
    {{1.51294136f, -2.89907002f, -2.0883882f, -3.54353809f, 4.58260298f, -4.35502052f}, {-1.11694503f, 1.33871734f, 0.460967422f, 0.795057476f, -5.3743329f, 4.03184223f}, {-0.395996332f, 1.5603528f, 1.62742078f, 2.74848056f, 0.791729987f, 0.323178262f}},
    {{1.14496303f, -3.2378881f, -1.7106154f, -3.81528473f, 3.92001271f, -3.25297737f}, {-0.732271671f, 1.16004086f, 0.296967655f, 2.44003963f, -3.83609104f, 1.17806196f}, {-0.412691325f, 2.07784724f, 1.41364777f, 1.37524521f, -0.0839216635f, 2.07491541f}},
    {{1.31493676f, -2.92940545f, -2.01666379f, -2.99359751f, 4.39888906f, -4.45425081f}, {-0.997453332f, 1.17229438f, 0.81390357f, 1.12337482f, -5.11743116f, 3.44126081f}, {-0.317483425f, 1.75711095f, 1.20276034f, 1.87022257f, 0.718542039f, 1.01298988f}},
    {{1.000898f, -3.42901158f, -2.52627826f, -3.08220315f, 3.37217307f, -3.9435041f}, {-0.60278219f, 1.42003226f, 0.473834038f, 1.75062084f, -4.52393818f, 1.9647907f}, {-0.398115754f, 2.00897932f, 2.05244422f, 1.33158219f, 1.15176511f, 1.97871339f}},
    {{1.3469857f, -2.75018907f, -2.27951741f, -3.79668832f, 2.84746742f, -2.25414133f}, {-1.00325489f, 0.857944369f, 0.749855936f, 2.25043011f, -3.69032788f, 1.39519215f}, {-0.343730837f, 1.89224458f, 1.52966142f, 1.54625809f, 0.842860281f, 0.858949184f}},
    {{1.3435508f, -2.30704808f, -3.26422286f, -3.30164576f, 2.53107023f, -3.41849923f}, {-0.938578486f, 0.593643546f, 1.06053758f, 2.78998399f, -4.36433887f, 1.19629276f}, {-0.404972374f, 1.71340442f, 2.20368528f, 0.511661828f, 1.8332684f, 2.22220635f}},
    {{1.1842376f, -2.72948146f, -2.46821213f, -3.78675699f, 4.17884636f, -3.84589696f}, {-0.96797049f, 1.04916394f, 0.635730922f, 1.38203454f, -3.72808075f, 1.92001092f}, {-0.216267139f, 1.68031764f, 1.83248127f, 2.40472245f, -0.45076561f, 1.92588592f}},
    {{1.18928361f, -2.73082042f, -1.98674631f, -3.81351948f, 4.88586378f, -4.49668407f}, {-1.02394605f, 1.01854908f, 0.453846574f, 2.21370745f, -5.68460703f, 2.89471793f}, {-0.165337518f, 1.71227133f, 1.53289974f, 1.59981191f, 0.798743606f, 1.60196614f}},
    {{0.74178046f, -2.54944468f, -2.75049257f, -3.4612236f, 2.826262f, -3.68028378f}, {-0.570208669f, 0.980408728f, 0.737332761f, 1.57999873f, -4.84904575f, 3.27668095f}, {-0.171571821f, 1.56903589f, 2.01315975f, 1.88122475f, 2.02278399f, 0.403602839f}},
    {{1.84130764f, -2.6602149f, -3.16868377f, -5.0049901f, 2.4974494f, -2.6512332f}, {-1.15739381f, 0.924292743f, 0.551156223f, 2.53510165f, -4.3657093f, 1.34649229f}, {-0.683913827f, 1.73592222f, 2.61752748f, 2.46988845f, 1.86825979f, 1.30474102f}},
    {{0.86938107f, -2.08285856f, -2.27269244f, -3.77797389f, 4.65447235f, -5.26399994f}, {-0.839342654f, 0.902500033f, 0.24488239f, 0.924150348f, -5.33289957f, 4.43274307f}, {-0.0300383884f, 1.18035853f, 2.02780986f, 2.85382342f, 0.678427577f, 0.831257164f}}
};
static const float tarlo_ENS_B1[30][3] = {
    {-3.57326174f, 1.56001627f, 2.01324558f},
    {-3.34691381f, 1.51923943f, 1.82767427f},
    {-2.77791023f, 1.2337687f, 1.54414153f},
    {-3.92179632f, 1.62634623f, 2.29545021f},
    {-2.26363182f, 1.03483891f, 1.22879291f},
    {-3.00813293f, 1.33876193f, 1.66937101f},
    {-2.92150354f, 1.38925076f, 1.53225291f},
    {-2.59566998f, 1.23775721f, 1.3579129f},
    {-2.73340631f, 1.34397519f, 1.38943124f},
    {-3.82784176f, 1.68758059f, 2.14026117f},
    {-2.7602067f, 1.16799951f, 1.59220707f},
    {-4.29519081f, 2.10041952f, 2.19477129f},
    {-3.23161936f, 1.44414079f, 1.78747857f},
    {-3.26675248f, 1.2743777f, 1.99237478f},
    {-2.77414799f, 1.42439389f, 1.3497541f},
    {-3.038692f, 1.65556383f, 1.38312817f},
    {-2.54506469f, 1.13475907f, 1.41030562f},
    {-2.59344625f, 1.30658412f, 1.28686213f},
    {-3.11476803f, 1.56236649f, 1.55240166f},
    {-3.06602597f, 1.40841162f, 1.65761423f},
    {-3.6765995f, 1.92189753f, 1.75470185f},
    {-2.57555723f, 1.24536431f, 1.3301928f},
    {-3.06104326f, 1.22132003f, 1.83972323f},
    {-3.64076686f, 1.74669075f, 1.89407599f},
    {-3.36394191f, 1.18799317f, 2.17594886f},
    {-3.16316652f, 1.70423579f, 1.45893085f},
    {-3.45728374f, 1.45816636f, 1.99911737f},
    {-3.20876241f, 1.54633164f, 1.66243076f},
    {-5.10234404f, 2.33442879f, 2.76791525f},
    {-2.93732309f, 1.56984437f, 1.36747873f}
};

/* Epistemica B: tabella di calibrazione (bordi su p_pc, u = a_L / sqrt(3) in logit per intervallo) */
static const float tarlo_CAL_EDGES[5] = {
    0.333333343f, 0.666666687f, 0.800000012f, 0.933333337f, 1.0f,
};
static const float tarlo_CAL_U[4] = {
    0.750102401f, 0.511958301f, 0.623564065f, 0.844937205f,
};

/* Fattore di copertura di Student k_t(nu_eff): tabella in 1/nu (decrescente, ultimo = 0 -> normale) */
static const float tarlo_KTAB_INV_NU[13] = {
    0.0344827585f, 0.0333333351f, 0.0285714287f, 0.0250000004f, 0.0199999996f, 0.0166666675f, 0.0125000002f,
    0.00999999978f, 0.00666666683f, 0.00499999989f, 0.00200000009f, 0.00100000005f, 0.0f,
};
static const float tarlo_KTAB_K[13] = {
    2.04522967f, 2.04227257f, 2.03010798f, 2.02107549f, 2.00855923f, 2.00029778f, 1.99006343f,
    1.98397148f, 1.9759053f, 1.97189617f, 1.96471989f, 1.96233904f, 1.95996404f,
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

typedef struct {
    tarlo_class_t cls;                 /* classe assegnata (modello nominale) */
    float p[TARLO_N_CLASSES];         /* probabilità del modello nominale */
    float p_pc;                      /* probabilità della classe assegnata */
    float L;                         /* misurando: logit(p_pc) */
    float u_epi_a, u_epi_b, u_ale_a, u_ale_b;   /* incertezze standard di L (logit) */
    float u_c;                       /* incertezza combinata di L (quadratura) */
    float nu_eff;                    /* gradi di libertà effettivi (Welch-Satterthwaite) */
    float k;                         /* fattore di copertura di Student */
    float U;                         /* incertezza estesa di L (logit, copertura TARLO_COVERAGE) */
    float p_lo, p_hi;                /* intervallo di p_pc in probabilità: sigmoid(L -/+ U) */
    float m;                         /* log(p_pc / p_seconda) */
    float U_m;                       /* incertezza estesa di m */
    uint8_t ambiguous;               /* 1 se m - U_m <= 0 (seconda classe non esclusa) */
} tarlo_uq_t;

/* log(exp(a) + exp(b)) senza overflow */
static inline float tarlo_logaddexp(float a, float b)
{
    const float mx = (a > b) ? a : b;
    return mx + log1pf(expf(-fabsf(a - b)));
}

/* L e m dagli score z per le classi c (assegnata) e c2 (seconda); 3 classi.
 * Log-probabilità limitate a TARLO_LOGP_FLOOR (= log 1e-12) come in Python: evita logit enormi con modelli
 * molto sicuri (L massimo circa 27.6). */
#define TARLO_LOGP_FLOOR (-27.6310211f)
static inline void tarlo_logit_measurands(const float z[TARLO_N_CLASSES], int c, int c2, float *L, float *m)
{
    const int o = 3 - c - c2;                        /* terza classe */
    const float lse = tarlo_logaddexp(tarlo_logaddexp(z[0], z[1]), z[2]);
    float lc = z[c] - lse, l2 = z[c2] - lse, lo = z[o] - lse;
    if (lc < TARLO_LOGP_FLOOR) lc = TARLO_LOGP_FLOOR;
    if (l2 < TARLO_LOGP_FLOOR) l2 = TARLO_LOGP_FLOOR;
    if (lo < TARLO_LOGP_FLOOR) lo = TARLO_LOGP_FLOOR;
    *L = lc - tarlo_logaddexp(l2, lo);
    *m = lc - l2;
}

static inline float tarlo_sigmoid(float x)
{
    return 1.0f / (1.0f + expf(-x));
}

/* Fattore di copertura di Student da 1/nu_eff (interpolazione lineare nella tabella) */
static inline float tarlo_k_student(float inv_nu)
{
    if (inv_nu > tarlo_KTAB_INV_NU[0]) inv_nu = tarlo_KTAB_INV_NU[0];
    int t = 0;
    while (t < TARLO_N_KTAB - 2 && inv_nu < tarlo_KTAB_INV_NU[t + 1]) ++t;
    const float w = (inv_nu - tarlo_KTAB_INV_NU[t + 1]) / (tarlo_KTAB_INV_NU[t] - tarlo_KTAB_INV_NU[t + 1]);
    return tarlo_KTAB_K[t + 1] + w * (tarlo_KTAB_K[t] - tarlo_KTAB_K[t + 1]);
}

/* 1/nu_eff (Welch-Satterthwaite): solo l'epistemica A ha nu finito */
static inline float tarlo_inv_nu_eff(float ua2, float uc2)
{
    return (uc2 > 0.0f) ? (ua2 / uc2) * (ua2 / uc2) / TARLO_NU_EPI_A : 0.0f;
}

/* Score del modello j dell'ensemble */
static inline void tarlo_ens_scores(int j, const float feat[TARLO_N_FEATURES], float z[TARLO_N_CLASSES])
{
    float x[TARLO_N_FEATURES];
    for (int i = 0; i < TARLO_N_FEATURES; ++i) x[i] = (feat[i] - tarlo_ENS_MEAN[j][i]) * tarlo_ENS_INV_STD[j][i];
    for (int o = 0; o < 3; ++o) {
        float v = tarlo_ENS_B1[j][o];
        for (int i = 0; i < 6; ++i) v += tarlo_ENS_W1[j][o][i] * x[i];
        z[o] = v;
    }
}

/*
 * Inferenza con incertezza. Stessa classe di tarlo_predict(); in più calcola il budget per l'evento in logit:
 * epistemica A = deviazione standard di L sull'ensemble (x sqrt(1+1/N)), epistemica B = tabella di
 * calibrazione, aleatorie = costanti caratterizzate offline, k_t di Student da nu_eff, intervallo in probabilità.
 * Costo: 31 inferenze del modello + circa 191 tra expf/log1pf.
 */
static inline tarlo_class_t tarlo_predict_uq(const float feat[TARLO_N_FEATURES], tarlo_uq_t *out)
{
    float z[TARLO_N_CLASSES];
    const tarlo_class_t c = tarlo_predict(feat, z);
    int c2 = -1;
    for (int o = 0; o < TARLO_N_CLASSES; ++o)
        if (o != (int)c && (c2 < 0 || z[o] > z[c2])) c2 = o;

    /* probabilità (softmax) */
    float mx = z[0], s = 0.0f;
    for (int o = 1; o < TARLO_N_CLASSES; ++o) if (z[o] > mx) mx = z[o];
    for (int o = 0; o < TARLO_N_CLASSES; ++o) { out->p[o] = expf(z[o] - mx); s += out->p[o]; }
    for (int o = 0; o < TARLO_N_CLASSES; ++o) out->p[o] /= s;
    out->cls = c;
    out->p_pc = out->p[c];
    tarlo_logit_measurands(z, (int)c, c2, &out->L, &out->m);

    /* epistemica A su L e su m: deviazione standard campionaria (Welford, ddof = 1) */
    float mL = 0.0f, m2L = 0.0f, mM = 0.0f, m2M = 0.0f;
    for (int j = 0; j < TARLO_N_ENSEMBLE; ++j) {
        float zj[TARLO_N_CLASSES], Lj, Mj;
        tarlo_ens_scores(j, feat, zj);
        tarlo_logit_measurands(zj, (int)c, c2, &Lj, &Mj);
        const float dL = Lj - mL, dM = Mj - mM;
        mL += dL / (float)(j + 1);
        mM += dM / (float)(j + 1);
        m2L += dL * (Lj - mL);
        m2M += dM * (Mj - mM);
    }
    out->u_epi_a = sqrtf(m2L / (float)(TARLO_N_ENSEMBLE - 1)) * TARLO_EPI_A_SCALE;
    const float u_epi_a_m = sqrtf(m2M / (float)(TARLO_N_ENSEMBLE - 1)) * TARLO_EPI_A_SCALE;

    /* epistemica B: intervallo di calibrazione che contiene p_pc (vale anche per m) */
    int b = 0;
    while (b < TARLO_N_CAL_BINS - 1 && out->p_pc >= tarlo_CAL_EDGES[b + 1]) ++b;
    out->u_epi_b = tarlo_CAL_U[b];
    out->u_ale_a = TARLO_U_ALE_A;
    out->u_ale_b = TARLO_U_ALE_B;

    /* L: combinata, gradi di libertà, copertura, intervallo in probabilità */
    const float ua2 = out->u_epi_a * out->u_epi_a;
    const float ub2 = out->u_epi_b * out->u_epi_b;
    const float uc2 = ua2 + ub2 + out->u_ale_a * out->u_ale_a + out->u_ale_b * out->u_ale_b;
    out->u_c = sqrtf(uc2);
    const float inv_nu = tarlo_inv_nu_eff(ua2, uc2);
    out->nu_eff = (inv_nu > 1.0e-6f) ? 1.0f / inv_nu : 1.0e6f;
    out->k = tarlo_k_student(inv_nu);
    out->U = out->k * out->u_c;
    out->p_lo = tarlo_sigmoid(out->L - out->U);
    out->p_hi = tarlo_sigmoid(out->L + out->U);

    /* m: stesso budget con le proprie componenti -> evento ambiguo */
    const float ua2m = u_epi_a_m * u_epi_a_m;
    const float uc2m = ua2m + ub2 + TARLO_U_ALE_A_M * TARLO_U_ALE_A_M + TARLO_U_ALE_B_M * TARLO_U_ALE_B_M;
    out->U_m = tarlo_k_student(tarlo_inv_nu_eff(ua2m, uc2m)) * sqrtf(uc2m);
    out->ambiguous = (uint8_t)((out->m - out->U_m) <= 0.0f);
    return c;
}

#ifdef __cplusplus
}
#endif
#endif /* TARLO_MODEL_H */
