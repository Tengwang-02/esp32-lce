#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/stream_buffer.h"
#include "lce_sense.h"

typedef struct {
    float temp_c;
    float strain;
    float duty;
    float current_a;
    int64_t ts_us;
} sample_t;

extern StreamBufferHandle_t g_sample_stream;   /* Core1 → Core0 */
extern volatile bool g_estop;