/* comm.c */
#include "comm.h"
#include "driver/usb_serial_jtag.h"
#include "esp_log.h"
#include <string.h>

void comm_init(void) { /* usb_serial_jtag_driver_install 或 uart 配置 */ }

/* 简单文本帧：T:xx.x,E:x.xxx,D:x.xxx,I:x.xxx,TS:xxxx\r\n */
void comm_send_sample(const sample_t *s) {
    char buf[128];
    int n = snprintf(buf, sizeof(buf), "T:%.2f,E:%.4f,D:%.3f,I:%.2f,TS:%lld\r\n",
                     s->temp_c, s->strain, s->duty, s->current_a, s->ts_us);
    usb_serial_jtag_write_bytes(buf, n, 10);
}

/* 上位机下行：SET:80.0  / STOP */
void comm_poll_rx(ctrl_state_t *c, volatile bool *estop) {
    uint8_t buf[64];
    int n = usb_serial_jtag_read_bytes(buf, sizeof(buf), 0);
    if (n <= 0) return;
    buf[n] = 0;
    if (strstr((char*)buf, "STOP")) *estop = true;
    char *p = strstr((char*)buf, "SET:");
    if (p) c->t_ref_c = strtof(p + 4, NULL);
    p = strstr((char*)buf, "RUN");
    if (p) *estop = false;
}