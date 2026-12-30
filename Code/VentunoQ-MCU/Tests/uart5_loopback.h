#pragma once
#include "tx_api.h"
#include <stdint.h>

typedef struct
{
    int poll, dma;
    uint32_t poll_fail, dma_fail, duration_us, sequence;
} LoopbackReport;

void Loopback_WaitReport(LoopbackReport *out);

UINT UART5_Loopback_Init(void);
void Loopback_RxDoneIRQ(void);
void Loopback_TxDoneIRQ(void);
void Loopback_ErrorIRQ(void);
