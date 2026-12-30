#include "fault_diag.h"
#include "main.h"

extern TX_THREAD *_tx_thread_current_ptr;
volatile uint32_t diag_led_beats;
volatile struct
{
    uint32_t reason, cfsr, hfsr, mmfar, bfar, exc_return;
    uint32_t pc, lr, xpsr, psp, psplim, icsr, uart5_isr, usart3_isr, dma_rx, dma_tx;
    TX_THREAD *thread;
} fault_diag;

/* 故障处理禁用浮点指令，避免浮点延迟压栈再次出错。 */
static uint32_t encode_uint(uint32_t n)
{
    if (!n)
        return 0;
    uint32_t exp = 31U - __CLZ(n);
    return ((127U + exp) << 23) | ((n << (23U - exp)) & 0x7fffffU);
}

static uint32_t flash_offset(uint32_t address)
{
    return address - FLASH_BASE < 0x400000U ? address - FLASH_BASE : 0U;
}

static void capture(const uint32_t *frame, uint32_t reason, uint32_t exc_return, TX_THREAD *thread,
                    uint32_t packet[7])
{
    uint32_t fault = SCB->CFSR;
    fault_diag.reason = reason;
    fault_diag.cfsr = fault;
    fault_diag.hfsr = SCB->HFSR;
    fault_diag.mmfar = SCB->MMFAR;
    fault_diag.bfar = SCB->BFAR;
    fault_diag.exc_return = exc_return;
    fault_diag.psp = __get_PSP();
    fault_diag.psplim = __get_PSPLIM();
    fault_diag.icsr = SCB->ICSR;
    fault_diag.thread = thread;
    if (__HAL_RCC_UART5_IS_CLK_ENABLED())
        fault_diag.uart5_isr = UART5->ISR;
    if (__HAL_RCC_USART3_IS_CLK_ENABLED())
        fault_diag.usart3_isr = USART3->ISR;
    if (__HAL_RCC_GPDMA1_IS_CLK_ENABLED())
    {
        fault_diag.dma_rx = GPDMA1_Channel0->CSR;
        fault_diag.dma_tx = GPDMA1_Channel1->CSR;
    }
    fault_diag.pc = fault_diag.lr = fault_diag.xpsr = 0;
    uintptr_t sp = (uintptr_t)frame;
    if (sp >= 0x20000000U && sp <= 0x20180000U - 32U && !(sp & 3U) &&
        !(fault & (SCB_CFSR_STKOF_Msk | SCB_CFSR_MSTKERR_Msk | SCB_CFSR_STKERR_Msk)))
    {
        fault_diag.pc = frame[6];
        fault_diag.lr = frame[5];
        fault_diag.xpsr = frame[7];
    }
    packet[0] = encode_uint(flash_offset(fault_diag.pc));
    packet[1] = encode_uint(fault & 0xffffU);
    packet[2] = encode_uint(fault >> 16);
    packet[3] = 0x80000000U | encode_uint(reason);
    /* 栈检查没有异常栈帧，改用线程控制块定位。 */
    uint32_t tcb_offset = (uintptr_t)thread - 0x20000000U;
    packet[4] = encode_uint(reason == 7 && tcb_offset < 0x180000U ? tcb_offset
                                                                  : flash_offset(fault_diag.lr));
    packet[5] = encode_uint(fault_diag.xpsr & 0x1ffU);
    packet[6] = 0x7f800000U;
}

/* 故障上报不依赖调度器、HAL 超时或串口中断。 */
static int tx_ready(void)
{
    return __HAL_RCC_UART7_IS_CLK_ENABLED() && (UART7->ISR & USART_ISR_TEACK);
}

static _Noreturn void trap(const uint32_t *frame, uint32_t reason, uint32_t exc_return,
                           TX_THREAD *thread)
{
    __disable_irq();
    uint32_t packet[7];
    capture(frame, reason, exc_return, thread, packet);
    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_GPIOK_CLK_ENABLE();
    GPIO_PinState level = GPIO_PIN_RESET;
    for (;;)
    {
        HAL_GPIO_WritePin(LED1_R_GPIO_Port, LED1_R_Pin, level);
        HAL_GPIO_WritePin(LED1_G_GPIO_Port, LED1_G_Pin, level);
        HAL_GPIO_WritePin(LED1_B_GPIO_Port, LED1_B_Pin, level);
        level = level == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET;
        if (tx_ready())
        {
            for (unsigned i = 0; i < sizeof packet; ++i)
            {
                unsigned n = 100000U;
                while (!(UART7->ISR & USART_ISR_TXE_TXFNF) && n)
                    --n;
                if (!n)
                    break;
                UART7->TDR = ((const uint8_t *)packet)[i];
            }
        }
        for (volatile unsigned i = 0; i < 3000000U; ++i)
            __NOP();
    }
}

_Noreturn void Diag_Fault(const uint32_t *frame, uint32_t exc_return)
{
    trap(frame, __get_IPSR(), exc_return, _tx_thread_current_ptr);
}

_Noreturn void Diag_StackError(TX_THREAD *thread)
{
    trap(NULL, 7, 0, thread);
}

/* LED 心跳停顿 1 秒后采样上下文，串口空闲时每个节拍发送一字节。 */
void Diag_Tick(const uint32_t *frame)
{
    static uint32_t last, silent, packet[7];
    static unsigned index;
    uint32_t beats = diag_led_beats;
    if (last != beats)
    {
        last = beats;
        silent = 0;
        index = 0;
        return;
    }
    if (!beats || ++silent < TX_TIMER_TICKS_PER_SECOND)
        return;
    if (silent == TX_TIMER_TICKS_PER_SECOND)
        capture(frame, 8, 0, _tx_thread_current_ptr, packet);
    if (tx_ready() && !(UART7->CR1 & (USART_CR1_TXEIE_TXFNFIE | USART_CR1_TCIE)) &&
        (UART7->ISR & USART_ISR_TXE_TXFNF))
    {
        UART7->TDR = ((const uint8_t *)packet)[index++];
        if (index == sizeof packet)
        {
            index = 0;
            silent = 0;
        }
    }
}
