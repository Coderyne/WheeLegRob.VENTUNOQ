/* UART5 回环测试（4 Mbaud）。先隔离外部驱动器，再短接 PB6 和 PB5。 */
#include "robot_io.h"
#include "uart5_loopback.h"
#include <string.h>

enum
{
    EV_DUE = 1,
    EV_REPORT = 32,
    EV_RX = 2,
    EV_TX = 4,
    EV_ERROR = 8,
    EV_TIMEOUT = 16,
    EV_IO = EV_RX | EV_TX | EV_ERROR | EV_TIMEOUT
};
enum
{
    PASS = 1,
    NO_RX = -1,
    MISMATCH = -2,
    START_ERROR = -3,
    UART_ERROR = -4,
    NO_TX = -5
};
static TX_EVENT_FLAGS_GROUP events;
static TX_THREAD worker;
static LoopbackReport latest;
static ULONG stack[1024];
static uint8_t pattern[24], received[24];

void RobotIO_ControlIRQ(void) {}
void RobotIO_DebugIRQ(void)
{
    tx_event_flags_set(&events, EV_DUE, TX_OR);
}
void RobotIO_TimeoutIRQ(void)
{
    tx_event_flags_set(&events, EV_TIMEOUT, TX_OR);
}

void Loopback_RxDoneIRQ(void)
{
    tx_event_flags_set(&events, EV_RX, TX_OR);
}

void Loopback_TxDoneIRQ(void)
{
    tx_event_flags_set(&events, EV_TX, TX_OR);
}

void Loopback_ErrorIRQ(void)
{
    tx_event_flags_set(&events, EV_ERROR, TX_OR);
}

static void flush_rx(void)
{
    __HAL_UART_CLEAR_FLAG(&huart5,
                          UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF | UART_CLEAR_PEF);
    __HAL_UART_SEND_REQ(&huart5, UART_RXDATA_FLUSH_REQUEST);
}

static int poll_test(void)
{
    /* 关闭 FIFO 后逐字节收发，避免溢出。 */
    flush_rx();
    for (unsigned i = 0; i < sizeof pattern; ++i)
    {
        uint8_t b;
        if (HAL_UART_Transmit(&huart5, &pattern[i], 1, 2) != HAL_OK)
            return NO_TX;
        if (HAL_UART_Receive(&huart5, &b, 1, 2) != HAL_OK)
            return NO_RX;
        if (b != pattern[i])
            return MISMATCH;
    }
    return PASS;
}

static int dma_test(void)
{
    ULONG bits, done = 0;
    int result = START_ERROR;
    flush_rx();
    tx_event_flags_get(&events, EV_IO, TX_OR_CLEAR, &bits, TX_NO_WAIT);
    memset(received, 0, sizeof received);
    RobotIO_SetDeadline(RobotIO_Us() + 2500U);
    if (HAL_UART_Receive_DMA(&huart5, received, sizeof received) != HAL_OK ||
        HAL_UART_Transmit_DMA(&huart5, pattern, sizeof pattern) != HAL_OK)
        goto cleanup;
    while (done != (EV_TX | EV_RX))
    {
        if (tx_event_flags_get(&events, EV_IO, TX_OR_CLEAR, &bits, 5) != TX_SUCCESS)
            bits = EV_TIMEOUT;
        done |= bits & (EV_TX | EV_RX);
        if (bits & EV_ERROR)
        {
            result = UART_ERROR;
            goto cleanup;
        }
        if (bits & EV_TIMEOUT)
        {
            result = (done & EV_TX) ? NO_RX : NO_TX;
            goto cleanup;
        }
    }
    result = memcmp(received, pattern, sizeof pattern) ? MISMATCH : PASS;
cleanup:
    RobotIO_CancelDeadline();
    if (result != PASS)
        HAL_UART_Abort(&huart5);
    return result;
}

static void run(ULONG arg)
{
    (void)arg;
    ULONG bits;
    uint32_t seq = 0, poll_fail = 0, dma_fail = 0;
    RobotIO_Start();
    for (;;)
    {
        tx_event_flags_get(&events, EV_DUE, TX_OR_CLEAR, &bits, TX_WAIT_FOREVER);
        pattern[0] = 0x55;
        pattern[1] = 0xaa;
        pattern[2] = 0;
        pattern[3] = 0xff;
        for (unsigned i = 4; i < sizeof pattern; ++i)
            pattern[i] = (uint8_t)(seq + 37U * i);
        int poll = poll_test();
        if (poll != PASS)
        {
            ++poll_fail;
            HAL_UART_Abort(&huart5);
        }
        pattern[0] = 0xa5;
        uint32_t start = RobotIO_Us();
        int dma = dma_test();
        uint32_t duration = RobotIO_Us() - start;
        if (dma != PASS)
            ++dma_fail;
        latest = (LoopbackReport){poll, dma, poll_fail, dma_fail, duration, seq++};
        tx_event_flags_set(&events, EV_REPORT, TX_OR);
    }
}

void Loopback_WaitReport(LoopbackReport *out)
{
    ULONG bits;
    tx_event_flags_get(&events, EV_REPORT, TX_OR_CLEAR, &bits, TX_WAIT_FOREVER);
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    *out = latest;
    TX_RESTORE
}

UINT UART5_Loopback_Init(void)
{
    UINT rc = tx_event_flags_create(&events, "UART5 loopback");
    if (rc != TX_SUCCESS)
        return rc;
    return tx_thread_create(&worker, "UART5 test", run, 0, stack, sizeof stack, 4, 4,
                            TX_NO_TIME_SLICE, TX_AUTO_START);
}
