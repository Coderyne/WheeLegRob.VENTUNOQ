#pragma once
#include "ws2812.h"

/* TIM1 250 MHz，周期 312 个计数。GRB，高位在前。 */
#define WS2812_SLOTS (24U * WS2812_COUNT + 2U)
static inline void WS2812_Encode(const LedRgb pixels[WS2812_COUNT], uint16_t pwm[WS2812_SLOTS])
{
    for (unsigned i = 0; i < WS2812_COUNT; ++i)
    {
        uint32_t grb = ((uint32_t)pixels[i].g << 16) | ((uint32_t)pixels[i].r << 8) | pixels[i].b;
        for (uint32_t mask = 1U << 23; mask; mask >>= 1)
            *pwm++ = (grb & mask) ? 160U : 80U;
    }
    /* CCR4 有预装载，第二个零写入时，第一个零已经生效。 */
    *pwm++ = 0;
    *pwm = 0;
}
