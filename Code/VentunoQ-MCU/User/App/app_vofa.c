#include "app_vofa.h"
#include "communication_config.h"
#if ENABLE_VOFA
#include "vofa_protocol.h"
#include "vofa_uart.h"
#include <string.h>

#ifdef UART5_LOOPBACK
#include "uart5_loopback.h"
#else
#include "app_imu.h"
#ifdef MOTOR_POLL
#include "app_chassis.h"
#endif
#endif

#define VOFA_PRIORITY 15U
#define VOFA_PERIOD_TICKS (TX_TIMER_TICKS_PER_SECOND / VOFA_HZ)
_Static_assert(TX_TIMER_TICKS_PER_SECOND % VOFA_HZ == 0, "VOFA period must be integral");

static TX_THREAD vofa_thread;
static _Alignas(8) ULONG vofa_stack[1024];
static uint8_t frame[VOFA_FULL_BYTES];
volatile VofaStats vofa_stats;

#ifdef IMU_PROBE
static void pack_probe(const ImuProbeSnapshot *probe, uint32_t last_good)
{
    float channels[6];
    memcpy(channels, frame, sizeof channels);
    channels[5] += (float)(100U * probe->stage);
    if (!probe->stage && probe->previous_run[0])
    {
        for (unsigned i = 0; i < 3; ++i)
            channels[i] = (float)probe->previous_run[i];
        channels[3] = -9;
        channels[4] = (float)probe->previous_run[3];
    }
    else if (probe->stage <= 2)
        channels[4] = (float)(probe->good_groups - last_good);
    Vofa_PackSix(channels, frame);
}
#endif

#ifndef UART5_LOOPBACK
static uint16_t pack_snapshot(uint32_t previous, uint32_t *samples)
{
    INS_t imu;
    IMU_GetSnapshotWithCount(&imu, samples);
    Vofa_PackImu(&imu, *samples - previous, vofa_stats.sent, frame);
#ifdef MOTOR_POLL
    MotorSnapshot motors;
    Motor_GetSnapshot(&motors);
    uint8_t *dst = frame + VOFA_IMU_BYTES - 4;
#ifdef MOTOR_ZERO_ONLY
    Vofa_AppendMotors(dst, motors.positions, motors.valid, NULL);
    return VOFA_MOTOR_BYTES;
#else
    Vofa_AppendMotors(dst, motors.positions, motors.valid, motors.diagnostics);
    return VOFA_FULL_BYTES;
#endif
#else
    return VOFA_IMU_BYTES;
#endif
}
#endif

static void vofa_task(ULONG arg)
{
    (void)arg;
#ifndef UART5_LOOPBACK
    ULONG next = tx_time_get();
    uint32_t previous = 0;
#endif
#ifdef IMU_PROBE
    uint32_t last_good = 0;
#endif
    for (;;)
    {
#ifdef UART5_LOOPBACK
        LoopbackReport report;
        Loopback_WaitReport(&report);
#else
        next += VOFA_PERIOD_TICKS;
        LONG wait = (LONG)(next - tx_time_get());
        if (wait > 0)
            tx_thread_sleep((ULONG)wait);
        else
            next = tx_time_get();
#endif
        /* 上一帧仍在发送时，先中止再复用缓冲区。 */
        if (!VofaUart_Ready())
        {
            ++vofa_stats.skipped;
            if (!VofaUart_Abort())
                continue;
        }

        bool blocking = false;
#ifdef UART5_LOOPBACK
        float channels[6] = {report.poll,     report.dma,         report.poll_fail,
                             report.dma_fail, report.duration_us, report.sequence % 20U};
        Vofa_PackSix(channels, frame);
        uint16_t size = VOFA_IMU_BYTES;
#else
        uint32_t samples;
        uint16_t size = pack_snapshot(previous, &samples);
#endif
#ifdef IMU_PROBE
        ImuProbeSnapshot probe;
        IMU_GetProbeSnapshot(&probe);
        pack_probe(&probe, last_good);
        /* 探测阶段标记必须发完后才能切换。 */
        blocking = probe.needs_announcement;
#endif
        if (!VofaUart_Send(frame, size, blocking))
        {
            ++vofa_stats.skipped;
            continue;
        }

        ++vofa_stats.sent;
#ifndef UART5_LOOPBACK
        previous = samples;
#endif
#ifdef IMU_PROBE
        last_good = probe.good_groups;
        if (blocking)
            IMU_ProbeAnnounce(probe.stage);
#endif
    }
}

UINT App_Vofa_Init(void)
{
    return tx_thread_create(&vofa_thread, "VOFA+ UART7", vofa_task, 0, vofa_stack,
                            sizeof vofa_stack, VOFA_PRIORITY, VOFA_PRIORITY, TX_NO_TIME_SLICE,
                            TX_AUTO_START);
}
#endif
