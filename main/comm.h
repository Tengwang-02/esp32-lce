/* comm.h */
#pragma once
#include "ringbuf_shared.h"
#include "control.h"
#include <stdbool.h>

void comm_init(void);
void comm_send_sample(const sample_t *s);
void comm_poll_rx(ctrl_state_t *c, volatile bool *estop);