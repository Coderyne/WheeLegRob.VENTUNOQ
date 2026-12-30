#pragma once
#include "xbox_receiver.h"

typedef struct
{
    uint32_t irqs, bytes, frames, rejected, errors, last_error;
} XboxRxStats;

extern volatile XboxRxStats xbox_rx;
void XboxUart_Start(void);
void XboxUart_RxIRQ(void);
XboxFrame XboxUart_Take(void);
