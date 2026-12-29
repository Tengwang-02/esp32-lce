/* ads1115.h */
#pragma once
#include "esp_err.h"
#include <stdint.h>

typedef enum {
    ADS1115_PGA_6_144 = 0,
    ADS1115_PGA_4_096,
    ADS1115_PGA_2_048,
    ADS1115_PGA_1_024,
    ADS1115_PGA_0_512,
} ads1115_pga_t;

esp_err_t ads1115_init(void);
/* 单次差分采样，返回伏特（已含 PGA 换算） */
esp_err_t ads1115_read_diff_volts(uint8_t ch_pos, ads1115_pga_t pga, float *volts);