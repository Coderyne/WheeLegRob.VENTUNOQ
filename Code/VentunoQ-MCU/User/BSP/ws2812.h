#pragma once
#include <stdbool.h>
#include <stdint.h>

#define WS2812_COUNT 8U

typedef struct
{
    uint8_t r, g, b;
} LedRgb;

void WS2812_Init(void);
void WS2812_UpdateIRQ(void);
bool WS2812_NeedsRetry(void);
bool WS2812_Send(const LedRgb pixels[WS2812_COUNT]);
