/* control.h */
#pragma once
#include "lce_sense.h"
typedef struct {
    float t_ref_c;
    float duty;          /* 0~1 输出 */
    float i_term;
    float kp, ki, kd;
} ctrl_state_t;

void control_init(void);
void control_step(const lce_state_t *s, float dt_s, ctrl_state_t *c);