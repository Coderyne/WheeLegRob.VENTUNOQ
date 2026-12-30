#include "imu_poll.h"
#include "robot_io.h"
#include "dm_imu.h"
#include <string.h>

/* 仅在两次传输之间切换模式。 */
void IMU_PollMode(bool enable)
{
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    HAL_StatusTypeDef rc =
        enable ? HAL_UARTEx_EnableFifoMode(&huart3) : HAL_UARTEx_DisableFifoMode(&huart3);
    if (rc != HAL_OK)
        Error_Handler();
    __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    if (!enable)
        HAL_NVIC_EnableIRQ(USART3_IRQn);
}

PollResult IMU_PollFrame(const uint8_t *request, uint8_t *response, bool *echo, uint32_t budget_us)
{
    uint32_t start = RobotIO_Us();
    unsigned tx = 0, rx = 0;
    bool skipped = false;
    __HAL_UART_CLEAR_FLAG(&huart3, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
    /* 发送时排空回显，发送完成后保留首个应答字节。 */
    while (RobotIO_Us() - start < budget_us)
    {
        uint32_t flags = USART3->ISR;
        if (flags & (USART_ISR_FE | USART_ISR_NE | USART_ISR_ORE))
            return POLL_LINE_ERROR;
        if ((flags & USART_ISR_RXNE_RXFNE) && rx < DM_FRAME_SIZE)
        {
            response[rx++] = (uint8_t)USART3->RDR;
            if (rx == DM_FRAME_SIZE && !skipped && (request[3] == DM_QUAT || *echo) &&
                !memcmp(response, request, DM_FRAME_SIZE))
            {
                skipped = true;
                rx = 0;
            }
        }
        if (tx < DM_FRAME_SIZE && (flags & USART_ISR_TXE_TXFNF))
        {
            USART3->TDR = request[tx++];
        }
        else if (tx == DM_FRAME_SIZE && rx == DM_FRAME_SIZE && (flags & USART_ISR_TC))
        {
            if (request[3] == DM_QUAT)
                *echo = skipped;
            return POLL_OK;
        }
    }
    return POLL_TIMEOUT;
}
