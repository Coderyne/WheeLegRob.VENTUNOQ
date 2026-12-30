#pragma once
#include "tx_api.h"
#include <stdint.h>

extern volatile uint32_t diag_led_beats;
void Diag_Tick(const uint32_t *frame);
_Noreturn void Diag_Fault(const uint32_t *frame, uint32_t exc_return);
_Noreturn void Diag_StackError(TX_THREAD *thread);
