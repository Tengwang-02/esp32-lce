#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_log.h"
#include "board_config.h"
#include "ads1115.h"
#include "lce_sense.h"
#include "control.h"
#include "protection.h"
#include "ringbuf_shared.h"
#include "comm.h"

/* 在 main.c 中定义 */
StreamBufferHandle_t g_sample_stream;
volatile bool g_estop = false;

static const char *TAG = "app";
static ctrl_state_t g_ctrl;
static sample_t g_last_sample;

/* ---------- PWM 初始化（LEDC，20kHz） ---------- */
static void pwm_init(void) {
    ledc_timer_config_t t = {
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .duty_resolution = PWM_RES_BITS,
        .timer_num = LEDC_TIMER_0,
        .freq_hz = PWM_FREQ_HZ,
        .clk_cfg = LEDC_AUTO_CLK,
    };
    ESP_ERROR_CHECK(ledc_timer_config(&t));
    ledc_channel_config_t c = {
        .gpio_num = PIN_MOS_PWM,
        .speed_mode = LEDC_LOW_SPEED_MODE,
        .channel = LEDC_CHANNEL_0,
        .timer_sel = LEDC_TIMER_0,
        .duty = 0,
        .hpoint = 0,
    };
    ESP_ERROR_CHECK(ledc_channel_config(&c));
}
static void pwm_set(float duty) {
    if (!(duty > 0.0f)) duty = 0.0f;   /* 同时拦下负值与 NaN */
    if (duty > 1.0f) duty = 1.0f;
    uint32_t d = (uint32_t)(duty * (float)((1u << PWM_RES_BITS) - 1u) + 0.5f);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0, d);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, LEDC_CHANNEL_0);
}

/* ---------- Core1：200Hz 采样 + 控制 ---------- */
static void control_task(void *arg) {
    int64_t next = esp_timer_get_time();
    const int64_t period = CTRL_PERIOD_US;
    bool soft_active = false;

    while (1) {
        float v = 0;
        if (ads1115_read_diff_volts(ADS1115_CH_SENSE, ADS1115_PGA, &v) != ESP_OK) {
            /* 采样失败必须主动关断；保持上一拍占空比会在无反馈下继续加热 */
            if (!g_estop) ESP_LOGW(TAG, "ads1115 read fail, output disabled");
            g_estop = true;
            g_ctrl.duty = 0.0f;
            pwm_set(0.0f);
            goto wait;
        }
        lce_state_t s = {0};
        lce_sense_update(v, &s);

        float current_a = v / (LCE_R_NOMINAL_OHM * AMP_GAIN); /* 由恒流源设定更准 */
        prot_status_t p = protection_check(&s, current_a);
        if (protection_tripped() || (p != PROT_OK && p != PROT_OVERTEMP_SOFT)) {
            g_estop = true;
        }

        if (p == PROT_OVERTEMP_SOFT) {
            if (!soft_active) ESP_LOGW(TAG, "soft overtemp: heating paused");
            soft_active = true;
        } else {
            if (soft_active) ESP_LOGI(TAG, "soft overtemp cleared");
            soft_active = false;
        }

        float applied = 0.0f;
        if (g_estop || p == PROT_OVERTEMP_SOFT) {
            /* 硬故障/急停锁存；软限温不锁存，温度回落到阈值以下自动恢复 */
            g_ctrl.duty = 0.0f;
        } else {
            control_step(&s, CTRL_PERIOD_US / 1e6f, &g_ctrl);
            applied = g_ctrl.duty;
        }
        pwm_set(applied);

        g_last_sample = (sample_t){
            .temp_c = s.temp_c, .strain = s.strain,
            .duty = applied, .current_a = current_a,
            .ts_us = esp_timer_get_time()
        };
        xStreamBufferSend(g_sample_stream, &g_last_sample, sizeof(sample_t), 0);

    wait:
        next += period;
        int64_t now = esp_timer_get_time();
        if (next > now) vTaskDelay(pdMS_TO_TICKS((next - now) / 1000));
        else next = now;   /* 丢拍保护 */
    }
}

/* ---------- Core0：通信/记录 ---------- */
static void comm_task(void *arg) {
    while (1) {
        sample_t s;
        if (xStreamBufferReceive(g_sample_stream, &s, sizeof(s), pdMS_TO_TICKS(100)) == sizeof(s)) {
            comm_send_sample(&s);   /* 串口协议/CSV 流 */
        }
        comm_poll_rx(&g_ctrl, &g_estop);  /* 接收上位机设定值/急停 */
    }
}

void app_main(void) {
    /* 先把功率级置于安全状态：PWM=0，恒流源关闭 */
    pwm_init();

    gpio_config_t io = {
        .pin_bit_mask = (1ULL << PIN_CC_EN),
        .mode = GPIO_MODE_OUTPUT,
    };
    ESP_ERROR_CHECK(gpio_config(&io));
    gpio_set_level(PIN_CC_EN, 0);

    ESP_ERROR_CHECK(ads1115_init());
    lce_sense_init();
    control_init(&g_ctrl);

    g_sample_stream = xStreamBufferCreate(64 * sizeof(sample_t), sizeof(sample_t));
    if (g_sample_stream == NULL) {
        ESP_LOGE(TAG, "create sample stream failed");
        pwm_set(0.0f);
        gpio_set_level(PIN_CC_EN, 0);
        return;
    }
    ESP_ERROR_CHECK(comm_init());

    if (xTaskCreatePinnedToCore(control_task, "ctrl", 4096, NULL, 20, NULL, 1) != pdPASS) {
        ESP_LOGE(TAG, "create control task failed");
        pwm_set(0.0f);
        gpio_set_level(PIN_CC_EN, 0);
        return;
    }
    if (xTaskCreatePinnedToCore(comm_task, "comm", 4096, NULL, 10, NULL, 0) != pdPASS) {
        ESP_LOGW(TAG, "create comm task failed, control keeps running");
    }

    ESP_LOGI(TAG, "started, ctrl=%dHz, period=%dus", CTRL_HZ, CTRL_PERIOD_US);
    /* PIN_CC_EN 由 protection_check() 在无故障时使能，故障或急停期间保持关闭 */
}
