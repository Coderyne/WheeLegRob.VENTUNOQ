#include "app_imu.h"
#include "control_config.h"
#include "communication_config.h"
#include "robot_io.h"
#include "imu_irq.h"
#ifdef IMU_PROBE
#include "imu_poll.h"
#else
static uint32_t received_us;
#endif
#include <string.h>

_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "ThreadX tick mismatch");

/* 有效四元数不会全为零，可用 RID 3 识别本地回显。 */
static bool local_echo;

#define IMU_TICKS (TX_TIMER_TICKS_PER_SECOND / IMU_HZ)
#define IMU_PERIOD_US (1000000U / IMU_HZ)
#define GROUP_BUDGET_US (IMU_PERIOD_US - 300U)
_Static_assert(TX_TIMER_TICKS_PER_SECOND % IMU_HZ == 0, "IMU tick mismatch");

#ifdef IMU_PROBE
#define PERIOD 1UL
#define RX_DONE 4UL
#define TX_DONE 8UL
#define TIMEOUT 16UL
#define IO_ERROR 32UL
#define IO_EVENTS (RX_DONE | TX_DONE | TIMEOUT | IO_ERROR)

static TX_EVENT_FLAGS_GROUP events;
#endif
static TX_THREAD imu_thread;
static _Alignas(8) ULONG imu_stack[1024];
static uint8_t request[DM_FRAME_SIZE], response[2 * DM_FRAME_SIZE];
static INS_t latest;
volatile IMU_Stats imu_stats;

#ifdef IMU_PROBE
void RobotIO_ControlIRQ(void)
{
    tx_event_flags_set(&events, PERIOD, TX_OR);
}
/* 调试输出独立于 TIM2 和 IMU 事件组。 */
void RobotIO_DebugIRQ(void) {}
void RobotIO_TimeoutIRQ(void)
{
    tx_event_flags_set(&events, TIMEOUT, TX_OR);
}

void IMU_RxDoneIRQ(void)
{
    tx_event_flags_set(&events, RX_DONE, TX_OR);
}

void IMU_TxDoneIRQ(void)
{
    tx_event_flags_set(&events, TX_DONE, TX_OR);
}

void IMU_ErrorIRQ(void)
{
    tx_event_flags_set(&events, IO_ERROR, TX_OR);
}

/* 阶段 0～6 依次为空闲、四元数、三组数据、融合、全速、四分之一速 DMA、全速 DMA。 */
static volatile uint32_t stage, announced;
static volatile uint32_t good_groups;
static volatile uint32_t trace[5] __attribute__((section(".imu_trace")));
static uint32_t previous_run[4];
#define TRACE_MAGIC 0x494D5542U
#define STEP(n) (trace[2] = (n))
#define USING_FIFO (stage < 5U)
#else
#define STEP(n) ((void)0)
#endif

static bool transfer_rid(uint8_t rid, DM_Sample *s, uint32_t group_start)
{
    STEP(10U + rid);
    DM_Request(request, rid);
    uint32_t begin = RobotIO_Us();
    uint32_t elapsed = begin - group_start;
    /* 1 Mbaud 下，收发各 24 字节至少需要 480 μs。 */
    if (elapsed > GROUP_BUDGET_US - 480U)
    {
        ++imu_stats.budget_exhausted;
        return false;
    }
    uint32_t budget = GROUP_BUDGET_US - elapsed;
    if (budget > IMU_REQUEST_TIMEOUT_US)
        budget = IMU_REQUEST_TIMEOUT_US;
#ifdef IMU_PROBE
    PollResult result = IMU_PollFrame(request, response, &local_echo, budget);
    bool success = result == POLL_OK;
    bool timed_out = result == POLL_TIMEOUT;
#else
    ImuIrqResult result =
        IMU_IrqFrame(request, response, &local_echo, begin + budget, &received_us);
    bool success = result == IMU_IRQ_OK;
    bool timed_out = result == IMU_IRQ_TIMEOUT;
#endif
    if (!success)
    {
        if (timed_out)
            ++imu_stats.timeouts;
        else
            ++imu_stats.uart_errors;
        return false;
    }
    uint32_t us = RobotIO_Us() - begin;
    imu_stats.last_us[rid] = us;
    if (us > imu_stats.max_us[rid])
        imu_stats.max_us[rid] = us;
    imu_stats.local_echo = local_echo;
    STEP(30U + rid);
    if (DM_Parse(response, rid, s))
        return true;
    ++imu_stats.invalid;
    return false;
}

#ifdef IMU_PROBE
static bool read_rid(uint8_t rid, DM_Sample *s, uint32_t start_us)
{
    if (USING_FIFO)
        return transfer_rid(rid, s, start_us);
    ULONG bits, done = 0;
    STEP(10U + rid);
    DM_Request(request, rid);
    tx_event_flags_get(&events, IO_EVENTS, TX_OR_CLEAR, &bits, TX_NO_WAIT);
    __HAL_UART_CLEAR_FLAG(&huart3, UART_CLEAR_OREF | UART_CLEAR_FEF | UART_CLEAR_NEF);
    __HAL_UART_SEND_REQ(&huart3, UART_RXDATA_FLUSH_REQUEST);
    uint32_t start = RobotIO_Us();
    RobotIO_SetDeadline(start + IMU_REQUEST_TIMEOUT_US);
    /* 先启用接收，避免漏掉首字节。 */
    if (HAL_UART_Receive_DMA(&huart3, response, local_echo ? 2 * DM_FRAME_SIZE : DM_FRAME_SIZE) !=
            HAL_OK ||
        HAL_UART_Transmit_DMA(&huart3, request, sizeof request) != HAL_OK)
    {
        ++imu_stats.uart_errors;
        goto abort;
    }
    STEP(20U + rid);
    while (done != (RX_DONE | TX_DONE))
    {
        UINT rc = tx_event_flags_get(&events, IO_EVENTS, TX_OR_CLEAR, &bits, 5);
        if (rc != TX_SUCCESS || (bits & TIMEOUT))
        {
            ++imu_stats.timeouts;
            goto abort;
        }
        if (bits & IO_ERROR)
        {
            ++imu_stats.uart_errors;
            goto abort;
        }
        done |= bits & (RX_DONE | TX_DONE);
    }
    RobotIO_CancelDeadline();
    uint32_t elapsed = RobotIO_Us() - start;
    imu_stats.last_us[rid] = elapsed;
    if (elapsed > imu_stats.max_us[rid])
        imu_stats.max_us[rid] = elapsed;
    STEP(30U + rid);
    if (rid == DM_QUAT)
    {
        bool echoed = memcmp(response, request, DM_FRAME_SIZE) == 0;
        if (echoed != local_echo)
        {
            local_echo = echoed;
            imu_stats.local_echo = echoed;
            return false; /* 留出时间排空剩余字节。 */
        }
    }
    if ((local_echo && memcmp(response, request, DM_FRAME_SIZE)) ||
        !DM_Parse(response + (local_echo ? DM_FRAME_SIZE : 0), rid, s))
    {
        ++imu_stats.invalid;
        return false;
    }
    return true;
abort:
    STEP(60U + rid);
    RobotIO_CancelDeadline();
    HAL_UART_Abort(&huart3);
    if (rid == DM_QUAT)
    {
        local_echo = false;
        imu_stats.local_echo = 0;
    }
    return false;
}

#else
#define read_rid transfer_rid
#endif

bool IMU_GetSnapshotWithCount(INS_t *out, uint32_t *count)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    *out = latest;
    *count = imu_stats.samples;
    TX_RESTORE
    if (RobotIO_Us() - out->timestamp_us > DM_IMU_MAX_AGE_US)
        out->ins_flag = 0;
    return out->ins_flag != 0;
}

bool IMU_GetSnapshot(INS_t *out)
{
    uint32_t count;
    return IMU_GetSnapshotWithCount(out, &count);
}

static void acquire(ULONG arg)
{
    (void)arg;
    INS_t state = {0};
#ifndef MOTOR_POLL
    RobotIO_Start();
    IMU_PollMode(true);
#endif
    ULONG next = tx_time_get();
#ifdef IMU_PROBE
    ULONG bits;
    if (trace[0] == TRACE_MAGIC && trace[1] <= 6U)
    {
        for (unsigned i = 0; i < 4; ++i)
            previous_run[i] = trace[i + 1];
    }
    trace[0] = 0;
    tx_thread_sleep(3000);
    ULONG since = tx_time_get();
    uint32_t baseline = 0;
    stage = 1;
    unsigned divider = 0;
#endif
    for (;;)
    {
#ifdef IMU_PROBE
        if (stage < 6 && tx_time_get() - since >= 5000 && good_groups - baseline >= 100)
        {
            ++stage;
            since = tx_time_get();
            baseline = good_groups;
        }
        if (stage != announced)
        {
            tx_thread_sleep(1);
            continue;
        }
        if (trace[0] != TRACE_MAGIC || trace[1] != stage)
        {
            trace[1] = stage;
            STEP(1);
            trace[0] = TRACE_MAGIC;
            if (stage == 5)
            {
                IMU_PollMode(false);
                TIM2->CCR1 = RobotIO_Us() + CONTROL_PERIOD_US;
                TIM2->SR = 0;
                TIM2->DIER = TIM_DIER_CC1IE;
            }
            next = tx_time_get();
        }
        trace[3] = good_groups;
        trace[4] = imu_stats.uart_errors + imu_stats.timeouts + imu_stats.invalid;
        STEP(2);
        if (!USING_FIFO)
        {
            if (tx_event_flags_get(&events, PERIOD, TX_OR_CLEAR, &bits, TX_WAIT_FOREVER) !=
                TX_SUCCESS)
            {
                tx_thread_sleep(1);
                continue;
            }
            if (stage == 5 && (++divider % 4U))
                continue;
        }
        else
#endif
        {
            ULONG period = IMU_TICKS;
#ifdef IMU_PROBE
            period = stage < 4 ? 12U : CONTROL_PERIOD_US / 1000U;
#endif
            /* 按绝对时刻调度，错过的周期直接跳过。 */
            next += period;
            ULONG now_tick = tx_time_get();
            if ((LONG)(next - now_tick) <= 0)
            {
                ULONG skipped = (now_tick - next) / period + 1U;
                imu_stats.missed_periods += skipped;
                next += skipped * period;
            }
            tx_thread_sleep(next - now_tick);
        }
        DM_Sample s;
        uint32_t start = RobotIO_Us();
        bool ok = read_rid(DM_QUAT, &s, start);
#ifdef IMU_PROBE
        if (stage == 1)
        {
            if (ok)
                ++good_groups;
            continue;
        }
#endif
        ok = ok && read_rid(DM_GYRO, &s, start) && read_rid(DM_ACCEL, &s, start);
#ifdef IMU_PROBE
        if (ok)
            ++good_groups;
        if (stage == 2)
            continue;
#endif
        uint32_t now = RobotIO_Us();
#ifndef IMU_PROBE
        if (ok)
            now = received_us; /* 使用接收时间，排除线程唤醒延迟。 */
#endif
        if (now - state.timestamp_us > DM_IMU_MAX_AGE_US)
            state.ins_flag = 0;
        if (ok)
        {
            STEP(40);
            DM_Update(&state, &s, now);
        }
        STEP(50);
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        if (ok)
            ++imu_stats.samples;
        latest = state;
        TX_RESTORE
        uint32_t elapsed = RobotIO_Us() - start;
        imu_stats.cycle_us = elapsed;
        if (elapsed > imu_stats.max_cycle_us)
            imu_stats.max_cycle_us = elapsed;
        if (elapsed >= IMU_PERIOD_US)
            ++imu_stats.overruns;
    }
}

UINT App_IMU_Init(void)
{
#ifdef IMU_PROBE
    UINT rc = tx_event_flags_create(&events, "IMU events");
    if (rc != TX_SUCCESS)
        return rc;
#endif
#ifdef MOTOR_POLL
    /* 在线程运行前启动共享时基。 */
    RobotIO_Start();
    if (!IMU_IrqInit())
        return TX_THREAD_ERROR;
#endif
    return tx_thread_create(&imu_thread, "DM-IMU", acquire, 0, imu_stack, sizeof imu_stack, 4, 4,
                            TX_NO_TIME_SLICE, TX_AUTO_START);
}

#ifdef IMU_PROBE
void IMU_GetProbeSnapshot(ImuProbeSnapshot *out)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    out->stage = stage;
    out->good_groups = good_groups;
    out->needs_announcement = stage != announced;
    memcpy(out->previous_run, previous_run, sizeof previous_run);
    TX_RESTORE
}

void IMU_ProbeAnnounce(uint32_t current)
{
    announced = current;
}
#endif
