/* protection.h */
#pragma once
#include "lce_sense.h"
#include <stdbool.h>

typedef enum {
    PROT_OK = 0,
    PROT_OVERCURRENT,
    PROT_OVERTEMP_SOFT,
    PROT_OVERTEMP_HARD,
    PROT_FUSE,
} prot_status_t;

prot_status_t protection_check(const lce_state_t *s, float current_a);
bool protection_tripped(void);
void protection_clear(void);