#pragma once
#include "tx_api.h"
#include <stdint.h>

typedef struct
{
    uint32_t sent, skipped;
} VofaStats;

extern volatile VofaStats vofa_stats;
UINT App_Vofa_Init(void);
