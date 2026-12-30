#pragma once
/* 主机测试用的最小 HAL 接口。 */
#include <stdint.h>
typedef struct
{
    uint16_t RxXferSize;
} UART_HandleTypeDef;
typedef struct
{
    uint32_t CNT;
} TestTimer;
TestTimer *TestClock(void);
#define TIM2 TestClock()
#define HAL_OK 0
#define HAL_UARTEx_SetTxFifoThreshold(h, t) HAL_OK
#define HAL_UARTEx_SetRxFifoThreshold(h, t) HAL_OK
#define HAL_UARTEx_EnableFifoMode(h) HAL_OK
#define __HAL_UART_CLEAR_FLAG(h, f) ((void)0)
#define __HAL_UART_SEND_REQ(h, r) ((void)0)
#define HAL_NVIC_DisableIRQ(n) TestIrq(1)
#define HAL_NVIC_ClearPendingIRQ(n) TestIrq(2)
#define HAL_NVIC_EnableIRQ(n) TestIrq(3)
void TestIrq(int step);
void HAL_UART_Abort(UART_HandleTypeDef *h);
int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *data, uint16_t n);
int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n);
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h);
void HAL_UART_ErrorCallback(UART_HandleTypeDef *h);

/* WS2812 更新中断测试用寄存器。 */
typedef struct { uint32_t State; } TIM_HandleTypeDef;
typedef struct { uint32_t ARR, PSC, CCMR2, CCR4, BDTR, CCER, DIER, CR1, SR, EGR; } TestPwm;
extern TestPwm test_pwm;
#define TIM1 (&test_pwm)
#define TIM_CCMR2_OC4PE 1U
#define TIM_BDTR_MOE 1U
#define TIM_CCER_CC4E 1U
#define TIM_EGR_UG 1U
#define TIM_DIER_UIE 1U
#define TIM_CR1_CEN 1U
#define TIM_SR_UIF 1U
#define HAL_TIM_STATE_READY 1U
#define HAL_RCC_GetPCLK2Freq() 250000000U
#define __DMB() ((void)0)
