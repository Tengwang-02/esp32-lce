/* lce_sense.c */
#include "lce_sense.h"
#include "board_config.h"
#include <math.h>

/* 标定曲面 R(T,ε)：二维表，存于 flash/PSRAM，这里用静态占位 */
static float s_R_table[CAL_T_POINTS][CAL_EPS_POINTS];
static bool  s_cal_loaded = false;

void lce_sense_init(void) {
    /* TODO: 从 NVS/SPIFFS 加载标定表到 s_R_table */
    s_cal_loaded = true;
}

/* 双线性插值查 R(T,ε)，供反演用 */
static float R_interp(float t, float eps) {
    float ft = (t - CAL_T_MIN_C) / 1.0f;
    float fe = eps / 0.01f;
    int it = (int)ft; if (it < 0) it = 0; if (it > CAL_T_POINTS-2) it = CAL_T_POINTS-2;
    int ie = (int)fe; if (ie < 0) ie = 0; if (ie > CAL_EPS_POINTS-2) ie = CAL_EPS_POINTS-2;
    float at = ft - it, ae = fe - ie;
    float r00 = s_R_table[it][ie],   r01 = s_R_table[it][ie+1];
    float r10 = s_R_table[it+1][ie], r11 = s_R_table[it+1][ie+1];
    return (1-at)*(1-ae)*r00 + (1-at)*ae*r01 + at*(1-ae)*r10 + at*ae*r11;
}

/* 反演：给定 R，找 (T,ε)。ε 由外部形变估计或上一周期保持，
   这里用"固定 ε 扫 T"简化；实际用双变量 Newton/查表联合反演。 */
void lce_sense_update(float sense_volts, lce_state_t *out) {
    if (!s_cal_loaded) { out->valid = false; return; }
    float r = sense_volts / (I_DRIVE_A * AMP_GAIN) - SENSE_R_LEAD_OHM;
    out->r_ohm = r;

    /* 以当前形变假设（示例 0）做 T 扫描反演，双程表需区分升/降温分支 */
    float eps_guess = out->strain;
    float best_t = CAL_T_MIN_C, best_err = 1e9f;
    for (float t = CAL_T_MIN_C; t <= CAL_T_MAX_C; t += 0.5f) {
        float err = fabsf(R_interp(t, eps_guess) - r);
        if (err < best_err) { best_err = err; best_t = t; }
    }
    out->temp_c = best_t;
    out->valid = (best_err < 0.02f);  /* 超阈值判无效 */
}