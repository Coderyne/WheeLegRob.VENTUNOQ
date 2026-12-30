#pragma once
#include <stdint.h>
typedef uint32_t ULONG;
typedef int32_t LONG;
typedef unsigned UINT;
typedef struct
{
    void (*entry)(ULONG);
} TX_THREAD;
#define TX_TIMER_TICKS_PER_SECOND 1000U
#define TX_NO_TIME_SLICE 0U
#define TX_AUTO_START 1U
ULONG tx_time_get(void);
void tx_thread_sleep(ULONG ticks);
UINT tx_thread_create(TX_THREAD *, const char *, void (*)(ULONG), ULONG, void *, ULONG, UINT, UINT,
                      ULONG, UINT);
