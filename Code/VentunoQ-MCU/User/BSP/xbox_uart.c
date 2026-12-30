#include "xbox_uart.h"
#include "robot_io.h"
#include "tx_api.h"

static XboxReceiver receiver;
volatile XboxRxStats xbox_rx;

void XboxUart_Start(void)
{
    /* USART6 专用于手柄，线路出错后仍保持接收中断开启。 */
    USART6->RQR = USART_RQR_RXFRQ;
    USART6->ICR = USART_ICR_ORECF | USART_ICR_FECF | USART_ICR_NECF | USART_ICR_PECF;
    SET_BIT(USART6->CR3, USART_CR3_EIE);
    SET_BIT(USART6->CR1, USART_CR1_RXNEIE_RXFNEIE);
}

void XboxUart_RxIRQ(void)
{
    ++xbox_rx.irqs;
    for (;;)
    {
        uint32_t flags = USART6->ISR;
        uint32_t error = flags & (USART_ISR_ORE | USART_ISR_FE | USART_ISR_NE | USART_ISR_PE);
        if (error)
        {
            /* 错误标志与清除位的位置相同。 */
            USART6->ICR = error;
            xbox_rx.last_error = error;
            ++xbox_rx.errors;
            receiver.used = 0;
        }
        if (!(flags & USART_ISR_RXNE_RXFNE))
            break;
        uint8_t byte = (uint8_t)USART6->RDR;
        ++xbox_rx.bytes;
        if (!error)
        {
            Xbox_Push(&receiver, byte, RobotIO_Us());
            xbox_rx.frames = receiver.latest.frames;
            xbox_rx.rejected = receiver.rejected;
        }
    }
}

/* 读取最新帧并清除锁存的急停事件，期间禁止中断。 */
XboxFrame XboxUart_Take(void)
{
    XboxFrame frame;
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    frame = receiver.latest;
    receiver.latest.emergency = false;
    TX_RESTORE
    return frame;
}
