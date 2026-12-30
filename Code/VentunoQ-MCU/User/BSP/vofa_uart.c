#include "vofa_uart.h"
#include "robot_io.h"

bool VofaUart_Ready(void)
{
    return huart7.gState == HAL_UART_STATE_READY;
}

bool VofaUart_Abort(void)
{
    return HAL_UART_AbortTransmit(&huart7) == HAL_OK && VofaUart_Ready();
}

bool VofaUart_Send(const uint8_t *frame, uint16_t size, bool blocking)
{
    if (blocking)
        return HAL_UART_Transmit(&huart7, frame, size, 10) == HAL_OK;
    return HAL_UART_Transmit_IT(&huart7, frame, size) == HAL_OK;
}
