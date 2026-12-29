/* protection.c */
#include "protection.h"
#include "board_config.h"
#include "driver/gpio.h"

static bool s_tripped = false;
static prot_status_t s_reason = PROT_OK;

prot_status_t protection_check(const lce_state_t *s, float current_a) {
    /* 已锁存的故障必须保持：不能让后续正常读数把返回原因覆盖成 PROT_OK */
    if (!s_tripped) {
        if (current_a > I_OCP_A) { s_tripped = true; s_reason = PROT_OVERCURRENT; }
        else if (s->valid && s->temp_c > T_FUSE_C) { s_tripped = true; s_reason = PROT_FUSE; }
        else if (s->valid && s->temp_c > T_HARD_LIMIT_C) { s_tripped = true; s_reason = PROT_OVERTEMP_HARD; }
        else if (s->valid && s->temp_c > T_SOFT_LIMIT_C) { s_reason = PROT_OVERTEMP_SOFT; }
        else { s_reason = PROT_OK; }
    }

    if (s_tripped) {
        gpio_set_level(PIN_CC_EN, 0);   /* 关恒流源使能 */
        return s_reason;
    }

    /* 无故障时恢复恒流源；RUN 清除锁存后若条件仍不满足，本次调用会先重新锁存再走到这里 */
    gpio_set_level(PIN_CC_EN, 1);
    return s_reason;
}
bool protection_tripped(void) { return s_tripped; }
void protection_clear(void) { s_tripped = false; s_reason = PROT_OK; }
