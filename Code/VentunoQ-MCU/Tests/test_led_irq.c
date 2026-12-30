#include "main.h"
#include "ws2812_encode.h"
#include <stdio.h>
#include <stdlib.h>

#define check(x) do { if (!(x)) { fprintf(stderr, "LED IRQ line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

TIM_HandleTypeDef htim1 = {.State = HAL_TIM_STATE_READY};
TestPwm test_pwm = {.ARR = 311, .CCMR2 = TIM_CCMR2_OC4PE};
static TestTimer timer;
static int irq_step;
extern volatile uint32_t ws2812_frames, ws2812_errors;
TestTimer *TestClock(void) { return &timer; }
void TestIrq(int step) { check(step == ++irq_step); }

int main(void)
{
    LedRgb pixels[8] = {{0x40, 0x80, 0x01}, [7] = {0, 0, 1}};
    uint16_t expected[WS2812_SLOTS];
    WS2812_Encode(pixels, expected);
    timer.CNT = UINT32_MAX - 450U;
    WS2812_Init();
    check(!WS2812_Send(pixels));
    timer.CNT += 320U;
    for (unsigned pass = 0; pass < 2; ++pass)
    {
        uint32_t start = timer.CNT;
        check(WS2812_Send(pixels));
        check(!WS2812_Send(pixels));
        WS2812_UpdateIRQ(); /* 无 UIF 的伪中断不能消耗数据。 */
        for (unsigned i = 1; i < WS2812_SLOTS; ++i)
        {
            check(TIM1->CCR4 == expected[i - 1]);
            check(TIM1->DIER == TIM_DIER_UIE && (TIM1->CR1 & TIM_CR1_CEN));
            timer.CNT = start + i * 1248U / 1000U + pass * 10U;
            TIM1->SR = TIM_SR_UIF;
            WS2812_UpdateIRQ();
        }
        check(!TIM1->CCR4 && !TIM1->DIER && !TIM1->CR1);
        check(ws2812_frames == 1 && ws2812_errors == pass);
        check(WS2812_NeedsRetry() == (pass != 0));
        timer.CNT += 319U;
        check(!WS2812_Send(pixels));
        ++timer.CNT;
    }
    check(WS2812_Send(pixels));
    timer.CNT += 20000U;
    check(WS2812_NeedsRetry() && ws2812_errors == 2 && irq_step == 3);
    check(!TIM1->CCR4 && !TIM1->DIER && !TIM1->CR1);
    timer.CNT += 320U;
    check(WS2812_Send(pixels));
    puts("PASS: TIM1 PWM preload, 193 interrupts, stop, wrap, late and lost IRQ recovery");
}
