#include "motor_bus.h"
#include "robot_io.h"
#include "communication_config.h"
#include <string.h>

volatile MotorStats motor_stats[UT_COUNT];
volatile uint32_t motor_echo;
static uint8_t reply[UT_TX + UT_RX];

/* 零优先级中断只收发数据，超时和校验由线程处理。 */
enum
{
    RX_OK = 1,
    TX_OK = 2,
    LINE_ERROR = 4
};
static volatile unsigned completion;

bool MotorBus_Init(void)
{
    /* 4 Mbaud 下每次中断处理 4 字节，尾部交给 HAL。 */
    if (HAL_UARTEx_SetTxFifoThreshold(&huart5, UART_TXFIFO_THRESHOLD_1_2) != HAL_OK ||
        HAL_UARTEx_SetRxFifoThreshold(&huart5, UART_RXFIFO_THRESHOLD_1_2) != HAL_OK ||
        HAL_UARTEx_EnableFifoMode(&huart5) != HAL_OK)
        return false;
    return true;
}

void MotorBus_RxDoneIRQ(void)
{
    UART_HandleTypeDef *h = &huart5;
    if (h->RxXferSize == UT_RX && reply[0] == 0xFE && reply[1] == 0xEE)
    {
        /* 已收到 16 字节回显，保留 FIFO，继续接收末字节和应答。 */
        if (HAL_UART_Receive_IT(h, reply + UT_RX, UT_TX) != HAL_OK)
            completion |= LINE_ERROR;
        return;
    }
    completion |= RX_OK;
}

void MotorBus_TxDoneIRQ(void)
{
    completion |= TX_OK;
}
void MotorBus_ErrorIRQ(void)
{
    completion |= LINE_ERROR;
}

bool MotorBus_Exchange(uint8_t id, const uint8_t cmd[UT_TX], UT_Feedback *out)
{
    if (!id || id > UT_COUNT)
        return false;
    volatile MotorStats *stats = &motor_stats[id - 1];
    __HAL_UART_CLEAR_FLAG(&huart5, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
    completion = 0;
    uint32_t start = RobotIO_Us();
    if (HAL_UART_Receive_IT(&huart5, reply, UT_RX) != HAL_OK ||
        HAL_UART_Transmit_IT(&huart5, cmd, UT_TX) != HAL_OK)
    {
        ++stats->line_errors;
        goto abort;
    }
    ++stats->sent;
    while (completion != (RX_OK | TX_OK))
    {
        if (completion & LINE_ERROR)
        {
            ++stats->line_errors;
            goto abort;
        }
        if (RobotIO_Us() - start >= MOTOR_TIMEOUT_US)
        {
            ++stats->timeouts;
            goto abort;
        }
    }
    unsigned offset = huart5.RxXferSize == UT_TX ? UT_TX : 0;
    motor_echo = offset != 0;
    if (offset && memcmp(cmd, reply, UT_TX))
    {
        ++stats->bad_header;
        return false;
    }
    switch (UT_Decode(id, reply + offset, out))
    {
        case UT_BAD_HEADER:
            ++stats->bad_header;
            return false;
        case UT_BAD_CRC:
            ++stats->bad_crc;
            return false;
        case UT_BAD_ID:
            ++stats->wrong_id;
            return false;
        case UT_OK:
            break;
    }
    stats->last_us = RobotIO_Us() - start;
    if (stats->last_us > stats->max_us)
        stats->max_us = stats->last_us;
    ++stats->received;
    return true;
abort:
    HAL_NVIC_DisableIRQ(UART5_IRQn);
    HAL_UART_Abort(&huart5);
    /* 出错后等到本次传输窗口结束再重试。 */
    while (RobotIO_Us() - start < MOTOR_TIMEOUT_US)
    {
    }
    __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
    HAL_NVIC_ClearPendingIRQ(UART5_IRQn);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
    return false;
}
