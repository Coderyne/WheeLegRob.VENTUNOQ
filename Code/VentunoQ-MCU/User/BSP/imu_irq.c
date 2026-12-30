#include "imu_irq.h"
#include "robot_io.h"
#include "dm_imu.h"
#include "tx_api.h"
#include <string.h>

enum
{
    DONE = 1,
    EXPIRED = 2,
    FAILED = 4
};
static TX_EVENT_FLAGS_GROUP events;
/* USART3 由采集线程独占，与 TIM2 中断同级。 */
static const uint8_t *command;
static uint8_t *reply;
static volatile bool active, tx_done, rx_done, skip_echo, echoed;
static volatile uint32_t deadline_us, arrival_us;

bool IMU_IrqInit(void)
{
    return tx_event_flags_create(&events, "IMU IRQ") == TX_SUCCESS &&
           HAL_UARTEx_SetTxFifoThreshold(&huart3, UART_TXFIFO_THRESHOLD_1_2) == HAL_OK &&
           HAL_UARTEx_SetRxFifoThreshold(&huart3, UART_RXFIFO_THRESHOLD_1_2) == HAL_OK &&
           HAL_UARTEx_EnableFifoMode(&huart3) == HAL_OK;
}

static void finish_irq(ULONG event)
{
    if (!active)
        return;
    active = false;
    RobotIO_CancelDeadline();
    tx_event_flags_set(&events, event, TX_OR);
}

void RobotIO_TimeoutIRQ(void)
{
    finish_irq(EXPIRED);
}
void IMU_ErrorIRQ(void)
{
    finish_irq(FAILED);
}

static void check_complete(void)
{
    if (tx_done && rx_done)
        finish_irq((int32_t)(arrival_us - deadline_us) > 0 ? EXPIRED : DONE);
}

void IMU_TxDoneIRQ(void)
{
    if (!active)
        return;
    tx_done = true;
    check_complete();
}

void IMU_RxDoneIRQ(void)
{
    if (!active)
        return;
    /* 仅用四元数区分回显和有效零值。 */
    if (skip_echo && !echoed && !memcmp(reply, command, DM_FRAME_SIZE))
    {
        echoed = true;
        if (HAL_UART_Receive_IT(&huart3, reply, DM_FRAME_SIZE) != HAL_OK)
            finish_irq(FAILED);
        return;
    }
    arrival_us = RobotIO_Us();
    rx_done = true;
    check_complete();
}

ImuIrqResult IMU_IrqFrame(const uint8_t *request, uint8_t *response, bool *echo, uint32_t deadline,
                          uint32_t *received_us)
{
    ULONG bits = 0;
    tx_event_flags_get(&events, DONE | EXPIRED | FAILED, TX_OR_CLEAR, &bits, TX_NO_WAIT);
    command = request;
    reply = response;
    skip_echo = request[3] == DM_QUAT || *echo;
    echoed = rx_done = tx_done = false;
    deadline_us = deadline;
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    __HAL_UART_CLEAR_FLAG(&huart3, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    ImuIrqResult result = IMU_IRQ_ERROR;
    if ((int32_t)(deadline - RobotIO_Us()) < 480)
    {
        result = IMU_IRQ_TIMEOUT;
        goto abort;
    }
    if (HAL_UART_Receive_IT(&huart3, response, DM_FRAME_SIZE) != HAL_OK ||
        HAL_UART_Transmit_IT(&huart3, request, DM_FRAME_SIZE) != HAL_OK)
        goto abort;
    active = true;
    RobotIO_SetDeadline(deadline);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    /* CC3 控制微秒级超时，系统节拍用于兜底。 */
    if (tx_event_flags_get(&events, DONE | EXPIRED | FAILED, TX_OR_CLEAR, &bits, 5) != TX_SUCCESS ||
        (bits & EXPIRED))
        result = IMU_IRQ_TIMEOUT;
    else if (bits == DONE)
    {
        if (request[3] == DM_QUAT)
            *echo = echoed;
        *received_us = arrival_us;
        return IMU_IRQ_OK;
    }
abort:
    HAL_NVIC_DisableIRQ(USART3_IRQn);
    active = false;
    RobotIO_CancelDeadline();
    HAL_UART_Abort(&huart3);
    __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
    HAL_NVIC_ClearPendingIRQ(USART3_IRQn);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
    return result;
}
