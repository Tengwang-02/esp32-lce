/* lce_sense.h */
#pragma once
#include <stdbool.h>
typedef struct {
    float r_ohm;    /* 测得电阻 */
    float temp_c;   /* 反演温度 */
    float strain;   /* 反演形变 0~0.1 */
    bool  valid;
} lce_state_t;

void lce_sense_init(void);
/* 由采样电压计算 R、反演 T/ε；需标定曲面已加载 */
void lce_sense_update(float sense_volts, lce_state_t *out);