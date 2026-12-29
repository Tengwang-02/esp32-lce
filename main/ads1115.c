/* ads1115.c */
#include "ads1115.h"
#include "board_config.h"
#include "driver/i2c_master.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static const char *TAG = "ads1115";
static i2c_master_bus_handle_t s_bus;
static i2c_master_dev_handle_t s_dev;

#define REG_CONV   0x00
#define REG_CONFIG 0x01

static esp_err_t write_reg(uint8_t reg, uint16_t val) {
    uint8_t buf[3] = {reg, (uint8_t)(val >> 8), (uint8_t)(val & 0xFF)};
    return i2c_master_transmit(s_dev, buf, 3, 50);
}
static esp_err_t read_reg(uint8_t reg, uint16_t *val) {
    uint8_t tx = reg, rx[2];
    esp_err_t e = i2c_master_transmit_receive(s_dev, &tx, 1, rx, 2, 50);
    if (e == ESP_OK) *val = ((uint16_t)rx[0] << 8) | rx[1];
    return e;
}

esp_err_t ads1115_init(void) {
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = I2C_PORT,
        .sda_io_num = PIN_I2C_SDA,
        .scl_io_num = PIN_I2C_SCL,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    ESP_ERROR_CHECK(i2c_new_master_bus(&bus_cfg, &s_bus));

    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = ADS1115_ADDR,
        .scl_speed_hz = I2C_FREQ_HZ,
    };
    ESP_ERROR_CHECK(i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev));

    /* 连续转换模式，128SPS，AIN0-AIN1 差分，PGA 按宏 */
    uint16_t cfg = 0;
    cfg |= (1 << 15);                       /* OS=1 启动 */
    cfg |= (0 << 12);                       /* MUX=000 AIN0-AIN1 */
    cfg |= ((uint16_t)ADS1115_PGA << 9);
    cfg |= (1 << 8);                        /* MODE=1 连续 */
    cfg |= (4 << 5);                        /* DR=100 128SPS */
    cfg |= (0 << 4);                        /* 比较器禁用 */
    cfg |= (3 << 0);                        /* 禁用比较器 */
    ESP_ERROR_CHECK(write_reg(REG_CONFIG, cfg));
    ESP_LOGI(TAG, "init ok");
    return ESP_OK;
}

esp_err_t ads1115_read_diff_volts(uint8_t ch_pos, ads1115_pga_t pga, float *volts) {
    /* 连续模式下直接读转换寄存器；单次模式需等待 OS 置位 */
    uint16_t raw = 0;
    esp_err_t e = read_reg(REG_CONV, &raw);
    if (e != ESP_OK) return e;
    int16_t s = (int16_t)raw;
    float fs = 6.144f;
    switch (pga) {
        case ADS1115_PGA_6_144: fs = 6.144f; break;
        case ADS1115_PGA_4_096: fs = 4.096f; break;
        case ADS1115_PGA_2_048: fs = 2.048f; break;
        case ADS1115_PGA_1_024: fs = 1.024f; break;
        case ADS1115_PGA_0_512: fs = 0.512f; break;
    }
    *volts = (float)s * fs / 32768.0f;
    return ESP_OK;
}