/* comm.c */
#include "comm.h"
#include "board_config.h"
#include "protection.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include <ctype.h>
#include <inttypes.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

static const char *TAG = "comm";

#define COMM_LINE_MAX 64

static char s_rx_line[COMM_LINE_MAX];
static size_t s_rx_len;
static bool s_rx_overflow;

static char *trim(char *s) {
    while (*s && isspace((unsigned char)*s)) s++;
    char *end = s + strlen(s);
    while (end > s && isspace((unsigned char)end[-1])) *--end = '\0';
    return s;
}

static void handle_line(char *line, ctrl_state_t *c, volatile bool *estop) {
    line = trim(line);
    if (*line == '\0') return;

    if (strcmp(line, "STOP") == 0) {
        *estop = true;
        ESP_LOGI(TAG, "STOP received");
        return;
    }
    if (strcmp(line, "RUN") == 0) {
        /* 清除锁存；若故障条件仍存在，下一控制周期会立即重新触发 */
        protection_clear();
        *estop = false;
        ESP_LOGI(TAG, "RUN received");
        return;
    }
    if (strncmp(line, "SET:", 4) == 0) {
        char *end = NULL;
        float v = strtof(line + 4, &end);
        if (end == line + 4) {
            ESP_LOGW(TAG, "invalid SET: %s", line);
            return;
        }
        while (*end && isspace((unsigned char)*end)) end++;
        if (*end != '\0' || !isfinite(v)) {
            ESP_LOGW(TAG, "invalid SET: %s", line);
            return;
        }
        if (v < CAL_T_MIN_C) v = CAL_T_MIN_C;
        if (v > CAL_T_MAX_C) v = CAL_T_MAX_C;
        c->t_ref_c = v;
        ESP_LOGI(TAG, "t_ref=%.2f C", v);
        return;
    }
    ESP_LOGW(TAG, "unknown command: %s", line);
}

esp_err_t comm_init(void) {
    usb_serial_jtag_driver_config_t cfg = USB_SERIAL_JTAG_DRIVER_CONFIG_DEFAULT();
    cfg.rx_buffer_size = 256;
    cfg.tx_buffer_size = 1024;
    esp_err_t err = usb_serial_jtag_driver_install(&cfg);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "usb_serial_jtag_driver_install failed: %s", esp_err_to_name(err));
        return err;
    }
    s_rx_len = 0;
    s_rx_overflow = false;
    ESP_LOGI(TAG, "usb-serial-jtag ready");
    return ESP_OK;
}

/* 简单文本帧：T:xx.x,E:x.xxx,D:x.xxx,I:x.xxx,TS:xxxx\r\n */
void comm_send_sample(const sample_t *s) {
    char buf[128];
    int n = snprintf(buf, sizeof(buf), "T:%.2f,E:%.4f,D:%.3f,I:%.2f,TS:%" PRId64 "\r\n",
                     s->temp_c, s->strain, s->duty, s->current_a, s->ts_us);
    if (n <= 0) return;
    size_t len = (size_t)n < sizeof(buf) ? (size_t)n : sizeof(buf) - 1;
    size_t off = 0;
    while (off < len) {
        int w = usb_serial_jtag_write_bytes(buf + off, len - off, pdMS_TO_TICKS(10));
        if (w <= 0) break;
        off += (size_t)w;
    }
}

/* 上位机下行：SET:80.0  / STOP */
void comm_poll_rx(ctrl_state_t *c, volatile bool *estop) {
    uint8_t chunk[32];
    int n = usb_serial_jtag_read_bytes(chunk, sizeof(chunk), 0);
    for (int i = 0; i < n; i++) {
        char ch = (char)chunk[i];
        if (ch == '\r' || ch == '\n') {
            if (s_rx_overflow) {
                ESP_LOGW(TAG, "rx line too long, dropped");
            } else if (s_rx_len > 0) {
                s_rx_line[s_rx_len] = '\0';
                handle_line(s_rx_line, c, estop);
            }
            s_rx_len = 0;
            s_rx_overflow = false;
        } else if (!s_rx_overflow) {
            if (s_rx_len < sizeof(s_rx_line) - 1) {
                s_rx_line[s_rx_len++] = ch;
            } else {
                /* 超长行整行丢弃，等待下一个换行符重新同步，避免越界与错位解析 */
                s_rx_overflow = true;
            }
        }
    }
}
