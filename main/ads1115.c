/* ads1115.c */
#include "ads1115.h"
#include "board_config.h"
#include "driver/i2c.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <stddef.h>

static const char *TAG = "ads1115";

#define REG_CONV   0x00
#define REG_CONFIG 0x01

#define CFG_OS              (1u << 15)
#define CFG_OS_READY        (1u << 15)
#define CFG_MUX(x)          (((uint16_t)(x) & 0x07u) << 12)
#define CFG_PGA(x)          (((uint16_t)(x) & 0x07u) << 9)
#define CFG_MODE_SINGLE     (0u << 8)
#define CFG_DR_860SPS       (7u << 5)   /* 860SPS：高于 200Hz 控制周期，避免读到重复样点 */
#define CFG_COMP_OFF        (3u << 0)

#define I2C_TIMEOUT_MS      50
#define CONVERSION_TIMEOUT_US 20000

static esp_err_t write_reg(uint8_t reg, uint16_t val) {
    uint8_t buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
    return i2c_master_write_to_device(I2C_PORT, ADS1115_ADDR, buf, sizeof(buf),
                                      pdMS_TO_TICKS(I2C_TIMEOUT_MS));
}

static esp_err_t read_reg(uint8_t reg, uint16_t *val) {
    uint8_t rx[2];
    esp_err_t e = i2c_master_write_read_device(I2C_PORT, ADS1115_ADDR, &reg, 1,
                                               rx, sizeof(rx), pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    if (e == ESP_OK) *val = ((uint16_t)rx[0] << 8) | rx[1];
    return e;
}

esp_err_t ads1115_init(void) {
    i2c_config_t conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = I2C_FREQ_HZ,
    };
    esp_err_t err = i2c_param_config(I2C_PORT, &conf);
    if (err != ESP_OK) return err;
    err = i2c_driver_install(I2C_PORT, conf.mode, 0, 0, 0);
    if (err != ESP_OK) return err;

    /* 探测一次：传感器未接/地址错误时在启动阶段就暴露，而不是带着空读数运行 */
    uint16_t probe = 0;
    err = read_reg(REG_CONFIG, &probe);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "ADS1115 no response at 0x%02X: %s", ADS1115_ADDR, esp_err_to_name(err));
        return err;
    }

    ESP_LOGI(TAG, "init ok, config=0x%04X", probe);
    return ESP_OK;
}

esp_err_t ads1115_read_diff_volts(uint8_t ch_pos, ads1115_pga_t pga, float *volts) {
    if (volts == NULL || ch_pos > 7) return ESP_ERR_INVALID_ARG;
    if ((unsigned)pga > (unsigned)ADS1115_PGA_0_512) return ESP_ERR_INVALID_ARG;

    /* 单次转换：MUX/PGA 随本次请求写入，保证入参与实际采样一致 */
    uint16_t cfg = CFG_OS | CFG_MUX(ch_pos) | CFG_PGA(pga) |
                   CFG_MODE_SINGLE | CFG_DR_860SPS | CFG_COMP_OFF;
    esp_err_t err = write_reg(REG_CONFIG, cfg);
    if (err != ESP_OK) return err;

    int64_t deadline = esp_timer_get_time() + CONVERSION_TIMEOUT_US;
    uint16_t status = 0;
    do {
        err = read_reg(REG_CONFIG, &status);
        if (err != ESP_OK) return err;
        if (status & CFG_OS_READY) break;
        vTaskDelay(1);
    } while (esp_timer_get_time() < deadline);
    if ((status & CFG_OS_READY) == 0) {
        ESP_LOGW(TAG, "conversion timeout");
        return ESP_ERR_TIMEOUT;
    }

    uint16_t raw = 0;
    err = read_reg(REG_CONV, &raw);
    if (err != ESP_OK) return err;

    float fs;
    switch (pga) {
        case ADS1115_PGA_6_144: fs = 6.144f; break;
        case ADS1115_PGA_4_096: fs = 4.096f; break;
        case ADS1115_PGA_2_048: fs = 2.048f; break;
        case ADS1115_PGA_1_024: fs = 1.024f; break;
        case ADS1115_PGA_0_512: fs = 0.512f; break;
        default: return ESP_ERR_INVALID_ARG;
    }
    *volts = (float)(int16_t)raw * fs / 32768.0f;
    return ESP_OK;
}
