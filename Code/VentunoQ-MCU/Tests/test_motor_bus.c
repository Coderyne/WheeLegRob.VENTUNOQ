#include "motor_bus.h"
#include "robot_io.h"
#include "imu_irq.h"
#include "communication_config.h"
#include <assert.h>
#include <stdio.h>
#include <string.h>

UART_HandleTypeDef huart3, huart5, huart7;
static enum
{
    DIRECT,
    ECHO,
    BAD_ECHO,
    BAD_CRC,
    TIMEOUT,
    LINE_ERROR
} mode;
static uint8_t *rx;
static unsigned imu_events, aborts;
static int irq_step;
static TestTimer timer;

TestTimer *TestClock(void)
{
    ++timer.CNT;
    return &timer;
}

void IMU_RxDoneIRQ(void)
{
    imu_events |= 1;
}
void IMU_TxDoneIRQ(void)
{
    imu_events |= 2;
}
void IMU_ErrorIRQ(void)
{
    imu_events |= 4;
}

void TestIrq(int step)
{
    assert(step == irq_step + 1);
    irq_step = step == 3 ? 0 : step;
}

void HAL_UART_Abort(UART_HandleTypeDef *h)
{
    assert(h == &huart5 && irq_step == 1);
    ++aborts;
}

int HAL_UART_Receive_IT(UART_HandleTypeDef *h, uint8_t *data, uint16_t n)
{
    assert(h == &huart5 && (n == UT_RX || n == UT_TX));
    rx = data;
    h->RxXferSize = n;
    return HAL_OK;
}

int HAL_UART_Transmit_IT(UART_HandleTypeDef *h, const uint8_t *cmd, uint16_t n)
{
    static const uint8_t feedback[UT_RX] = {0xfd, 0xee, 0x14, 0,  0xff, 1, 0,    0,
                                            0x80, 0xff, 0xff, 39, 3,    0, 0xa5, 0x19};
    assert(h == &huart5 && n == UT_TX && h->RxXferSize == UT_RX);
    HAL_UART_TxCpltCallback(h);
    if (mode == TIMEOUT)
        return HAL_OK;
    if (mode == LINE_ERROR)
    {
        HAL_UART_ErrorCallback(h);
        return HAL_OK;
    }
    if (mode == ECHO || mode == BAD_ECHO)
    {
        memcpy(rx, cmd, UT_RX);
        if (mode == BAD_ECHO)
            rx[3] ^= 1;
        HAL_UART_RxCpltCallback(h);
        assert(h->RxXferSize == UT_TX);
        *rx++ = cmd[UT_RX];
    }
    memcpy(rx, feedback, UT_RX);
    if (mode == BAD_CRC)
        rx[7] ^= 1;
    HAL_UART_RxCpltCallback(h);
    return HAL_OK;
}

int main(void)
{
    uint8_t cmd[UT_TX];
    UT_Feedback out = {0};
    assert(MotorBus_Init() && UT_ZeroTorque(4, cmd));
    HAL_UART_ErrorCallback(&huart7);
    assert(!imu_events);
    HAL_UART_RxCpltCallback(&huart3);
    HAL_UART_TxCpltCallback(&huart3);
    HAL_UART_ErrorCallback(&huart3);
    assert(imu_events == 7);
    assert(MotorBus_Exchange(4, cmd, &out) && !motor_echo && out.encoder == -32768);
    mode = ECHO;
    assert(MotorBus_Exchange(4, cmd, &out) && motor_echo);
    out.encoder = 123;
    mode = BAD_ECHO;
    assert(!MotorBus_Exchange(4, cmd, &out) && motor_stats[3].bad_header == 1);
    mode = BAD_CRC;
    assert(!MotorBus_Exchange(4, cmd, &out) && motor_stats[3].bad_crc == 1);
    mode = TIMEOUT;
    uint32_t start = timer.CNT = UINT32_MAX - 100U;
    assert(!MotorBus_Exchange(4, cmd, &out) && motor_stats[3].timeouts == 1);
    assert(timer.CNT - start >= MOTOR_TIMEOUT_US && aborts == 1 && !irq_step);
    mode = LINE_ERROR;
    assert(!MotorBus_Exchange(4, cmd, &out) && motor_stats[3].line_errors == 1);
    assert(aborts == 2 && !irq_step && out.encoder == 123);
    mode = DIRECT;
    assert(MotorBus_Exchange(4, cmd, &out) && motor_stats[3].received == 3);
    puts("PASS: UART dispatch, motor echo, CRC, timer wrap, abort and recovery");
}
