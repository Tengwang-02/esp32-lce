/* control.h */
#pragma once
#include "lce_sense.h"
typedef struct {
    float t_ref_c;
    float duty;          /* 0~1 输出 */
    float i_term;
    float kp, ki, kd;
} ctrl_state_t;

/* 复位控制器状态；t_ref_c 默认 0（不加热），等待上位机 SET */
void control_init(ctrl_state_t *c);
void control_step(const lce_state_t *s, float dt_s, ctrl_state_t *c);
