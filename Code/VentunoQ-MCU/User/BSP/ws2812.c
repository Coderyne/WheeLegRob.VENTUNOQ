#include "led_config.h"
#if ENABLE_WS2812
#include "ws2812_encode.h"
#include "main.h"

extern TIM_HandleTypeDef htim1;
static uint16_t pwm[WS2812_SLOTS];
static volatile unsigned next;
static volatile bool retry;
static bool ready;
static volatile uint32_t low_since;
static uint32_t started;
volatile uint32_t ws2812_frames, ws2812_errors;

/* TIM1 仅用于灯板。关闭更新中断后用 UG 把零占空比写入活动寄存器。 */
static void stop_frame(bool failed)
{
    TIM1->DIER = 0;
    TIM1->CR1 &= ~TIM_CR1_CEN;
    TIM1->CCR4 = 0;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    low_since = TIM2->CNT;
    if (failed)
        ++ws2812_errors;
    else
        ++ws2812_frames;
    retry = failed;
    next = 0;
}

void WS2812_Init(void)
{
    if (htim1.State != HAL_TIM_STATE_READY || HAL_RCC_GetPCLK2Freq() != 250000000U ||
        TIM1->ARR != 311U || TIM1->PSC != 0U || !(TIM1->CCMR2 & TIM_CCMR2_OC4PE))
    {
        ++ws2812_errors;
        return;
    }
    TIM1->DIER = 0;
    TIM1->CCR4 = 0;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->CCER |= TIM_CCER_CC4E;
    TIM1->BDTR |= TIM_BDTR_MOE;
    low_since = TIM2->CNT;
    ready = true;
}

/* 每周期只有 312 个 CPU 时钟。直接更新预装载寄存器，不调用 HAL 或 RTOS。 */
void WS2812_UpdateIRQ(void)
{
    if (!(TIM1->SR & TIM_SR_UIF))
        return;
    TIM1->SR = 0;
    unsigned i = next;
    if (!i || i >= WS2812_SLOTS)
    {
        stop_frame(true);
        return;
    }
    TIM1->CCR4 = pwm[i];
    if (i + 1U == WS2812_SLOTS)
    {
        /* 193 个周期约 240.86 us。若发生明显抢占，下一次刷新补发。 */
        stop_frame(TIM2->CNT - started > 242U);
        return;
    }
    next = i + 1U;
}

bool WS2812_NeedsRetry(void)
{
    /* 状态线程兜底，丢失中断时也不会一直占用定时器。 */
    if (next && TIM2->CNT - started >= 1000U)
    {
        HAL_NVIC_DisableIRQ(TIM1_UP_IRQn);
        if (next)
            stop_frame(true);
        HAL_NVIC_ClearPendingIRQ(TIM1_UP_IRQn);
        HAL_NVIC_EnableIRQ(TIM1_UP_IRQn);
    }
    return retry;
}

bool WS2812_Send(const LedRgb pixels[WS2812_COUNT])
{
    if (!ready || next || TIM2->CNT - low_since < 320U)
        return false;
    WS2812_Encode(pixels, pwm);
    /* 初始活动值为零。第一次溢出输出第 0 位，中断同时预装第 1 位。 */
    TIM1->CCR4 = pwm[0];
    TIM1->SR = 0;
    next = 1;
    __DMB();
    TIM1->DIER = TIM_DIER_UIE;
    started = TIM2->CNT;
    TIM1->CR1 |= TIM_CR1_CEN;
    return true;
}
#endif
