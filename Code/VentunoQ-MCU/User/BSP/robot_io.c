#include "robot_io.h"

#if defined(IMU_PROBE) || defined(UART5_LOOPBACK)
static DMA_HandleTypeDef dma[2];

static void link_channel(unsigned i, DMA_Channel_TypeDef *channel, IRQn_Type irq,
                         UART_HandleTypeDef *uart, uint32_t request, int receive)
{
    DMA_HandleTypeDef *h = &dma[i];
    h->Instance = channel;
    h->Init.Request = request;
    h->Init.BlkHWRequest = DMA_BREQ_SINGLE_BURST;
    h->Init.Direction = receive ? DMA_PERIPH_TO_MEMORY : DMA_MEMORY_TO_PERIPH;
    h->Init.SrcInc = receive ? DMA_SINC_FIXED : DMA_SINC_INCREMENTED;
    h->Init.DestInc = receive ? DMA_DINC_INCREMENTED : DMA_DINC_FIXED;
    h->Init.SrcDataWidth = DMA_SRC_DATAWIDTH_BYTE;
    h->Init.DestDataWidth = DMA_DEST_DATAWIDTH_BYTE;
    h->Init.SrcBurstLength = 1;
    h->Init.DestBurstLength = 1;
    h->Init.Priority = receive ? DMA_LOW_PRIORITY_HIGH_WEIGHT : DMA_LOW_PRIORITY_LOW_WEIGHT;
    h->Init.TransferAllocatedPort = DMA_SRC_ALLOCATED_PORT0 | DMA_DEST_ALLOCATED_PORT0;
    h->Init.TransferEventMode = DMA_TCEM_BLOCK_TRANSFER;
    h->Init.Mode = DMA_NORMAL;
    if (HAL_DMA_Init(h) != HAL_OK)
        Error_Handler();
    if (receive)
    {
        __HAL_LINKDMA(uart, hdmarx, dma[i]);
    }
    else
    {
        __HAL_LINKDMA(uart, hdmatx, dma[i]);
    }
    HAL_NVIC_SetPriority(irq, 5, 0);
    HAL_NVIC_EnableIRQ(irq);
}

void GPDMA1_Channel0_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&dma[0]);
}
void GPDMA1_Channel1_IRQHandler(void)
{
    HAL_DMA_IRQHandler(&dma[1]);
}
#endif

void RobotIO_Start(void)
{
#if defined(IMU_PROBE) || defined(UART5_LOOPBACK)
    __HAL_RCC_GPDMA1_CLK_ENABLE();
#ifdef IMU_PROBE
    link_channel(0, GPDMA1_Channel0, GPDMA1_Channel0_IRQn, &huart3, GPDMA1_REQUEST_USART3_RX, 1);
    link_channel(1, GPDMA1_Channel1, GPDMA1_Channel1_IRQn, &huart3, GPDMA1_REQUEST_USART3_TX, 0);
#else
    link_channel(0, GPDMA1_Channel0, GPDMA1_Channel0_IRQn, &huart5, GPDMA1_REQUEST_UART5_RX, 1);
    link_channel(1, GPDMA1_Channel1, GPDMA1_Channel1_IRQn, &huart5, GPDMA1_REQUEST_UART5_TX, 0);
#endif
#endif

    /* APB1 不分频，TIM2 使用 PCLK1，TIM7 保留给 HAL。 */
    __HAL_RCC_TIM2_CLK_ENABLE();
    TIM2->PSC = HAL_RCC_GetPCLK1Freq() / 1000000U - 1U;
    TIM2->ARR = UINT32_MAX;
    TIM2->EGR = TIM_EGR_UG;
    TIM2->CCR1 = CONTROL_PERIOD_US;
    TIM2->CCR2 = DEBUG_PERIOD_US;
    TIM2->SR = 0;
#ifndef UART5_LOOPBACK
    /* 仅在 USART3 请求期间启用 CC3。 */
    TIM2->DIER = 0;
#else
    TIM2->DIER = TIM_DIER_CC1IE;
#endif
#ifdef UART5_LOOPBACK
    TIM2->DIER |= TIM_DIER_CC2IE;
#endif
    /* 超时与收发完成中断同级，避免同时写入事件组。 */
    HAL_NVIC_SetPriority(TIM2_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
    TIM2->CR1 = TIM_CR1_CEN;
}

void RobotIO_CancelDeadline(void)
{
    TIM2->DIER &= ~TIM_DIER_CC3IE;
    TIM2->SR = ~TIM_SR_CC3IF;
}

void RobotIO_SetDeadline(uint32_t deadline)
{
    TIM2->CCR3 = deadline;
    TIM2->SR = ~TIM_SR_CC3IF;
    TIM2->DIER |= TIM_DIER_CC3IE;
    if ((int32_t)(TIM2->CNT - deadline) >= 0)
        TIM2->EGR = TIM_EGR_CC3G;
}

#ifndef MOTOR_POLL
static uint32_t next_compare(uint32_t prev, uint32_t period)
{
    uint32_t next = prev + period;
    uint32_t now = TIM2->CNT;
    return (int32_t)(next - now) > 0 ? next : now + period;
}

#endif
void TIM2_IRQHandler(void)
{
    uint32_t flags = TIM2->SR & TIM2->DIER;
    TIM2->SR = ~flags;
    if (flags & TIM_SR_CC3IF)
    {
        RobotIO_CancelDeadline();
        RobotIO_TimeoutIRQ();
    }
#ifndef MOTOR_POLL
    if (flags & TIM_SR_CC1IF)
    {
        TIM2->CCR1 = next_compare(TIM2->CCR1, CONTROL_PERIOD_US);
        RobotIO_ControlIRQ();
    }
    if (flags & TIM_SR_CC2IF)
    {
        TIM2->CCR2 = next_compare(TIM2->CCR2, DEBUG_PERIOD_US);
        RobotIO_DebugIRQ();
    }
#endif
}
