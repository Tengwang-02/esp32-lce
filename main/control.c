/* control.c */
#include "control.h"
#include "board_config.h"
#include <math.h>
#include <stddef.h>

static float s_ff_table_t[6] = {30, 50, 70, 85, 95, 100};
static float s_ff_table_d[6] = {0.15f, 0.30f, 0.50f, 0.65f, 0.80f, 0.90f};

static float ff_lookup(float t) {
    if (t <= s_ff_table_t[0]) return s_ff_table_d[0];
    if (t >= s_ff_table_t[5]) return s_ff_table_d[5];
    for (int i = 0; i < 5; i++) {
        if (t <= s_ff_table_t[i+1]) {
            float a = (t - s_ff_table_t[i]) / (s_ff_table_t[i+1] - s_ff_table_t[i]);
            return s_ff_table_d[i] + a * (s_ff_table_d[i+1] - s_ff_table_d[i]);
        }
    }
    return 0.5f;
}

/* 增益调度：低温段增益小、高温段增益大（相变区非线性） */
static void schedule_gains(float t, ctrl_state_t *c) {
    float kp = 0.02f + 0.0004f * (t - 30.0f);
    if (kp < 0.01f) kp = 0.01f;
    if (kp > 0.08f) kp = 0.08f;
    c->kp = kp;
    c->ki = kp * 0.15f;
    c->kd = 0.0f;   /* 热系统惯性大，D 项易放大噪声，默认关 */
}

void control_init(ctrl_state_t *c) {
    if (c == NULL) return;
    c->t_ref_c = 0.0f;   /* 收到 SET 之前不加热：0°C 低于标定量程，输出保持为 0 */
    c->duty = 0.0f;
    c->i_term = 0.0f;
    c->kp = 0.0f;
    c->ki = 0.0f;
    c->kd = 0.0f;
}

void control_step(const lce_state_t *s, float dt_s, ctrl_state_t *c) {
    if (!s->valid) { c->duty = 0.0f; return; }

    float ff = ff_lookup(s->temp_c);          /* 分段热前馈 */
    schedule_gains(s->temp_c, c);

    float err = c->t_ref_c - s->temp_c;
    c->i_term += err * c->ki * dt_s;
    if (c->i_term > 0.4f) c->i_term = 0.4f;
    if (c->i_term < 0.0f) c->i_term = 0.0f;

    float duty = ff + c->kp * err + c->i_term;

    /* 率相关逆补偿占位：按 dT/dt 对 duty 做超前修正 */
    /* TODO: 用上一周期温度差分乘以补偿系数叠加 */

    if (duty < 0.0f) duty = 0.0f;
    if (duty > 1.0f) duty = 1.0f;
    c->duty = duty;
}
