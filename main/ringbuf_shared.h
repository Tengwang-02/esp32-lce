#pragma once
#include "freertos/FreeRTOS.h"
#include "freertos/message_buffer.h"
#include "lce_sense.h"

typedef struct {
    float temp_c;
    float strain;
    float duty;
    float current_a;
    int64_t ts_us;
} sample_t;

/* Core1 → Core0：定长样本按消息传递；空间不足时整帧拒绝，不会写出半帧 */
extern MessageBufferHandle_t g_sample_stream;
extern volatile bool g_estop;
