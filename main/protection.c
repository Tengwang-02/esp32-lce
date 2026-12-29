/* protection.c */
#include "protection.h"
#include "board_config.h"
#include "driver/gpio.h"

static bool s_tripped = false;
static prot_status_t s_reason = PROT_OK;

prot_status_t protection_check(const lce_state_t *s, float current_a) {
    if (current_a > I_OCP_A) { s_tripped = true; s_reason = PROT_OVERCURRENT; }
    else if (s->valid && s->temp_c > T_FUSE_C) { s_tripped = true; s_reason = PROT_FUSE; }
    else if (s->valid && s->temp_c > T_HARD_LIMIT_C) { s_tripped = true; s_reason = PROT_OVERTEMP_HARD; }
    else if (s->valid && s->temp_c > T_SOFT_LIMIT_C) { s_reason = PROT_OVERTEMP_SOFT; }
    else { s_reason = PROT_OK; }

    if (s_tripped) {
        gpio_set_level(PIN_CC_EN, 0);   /* 关恒流源使能 */
    }
    return s_reason;
}
bool protection_tripped(void) { return s_tripped; }
void protection_clear(void) { s_tripped = false; s_reason = PROT_OK; }