#include "app_vofa.h"
#include "vofa_uart.h"
#include "app_imu.h"
#include "app_chassis.h"
#include "uart5_loopback.h"
#include <assert.h>
#include <setjmp.h>
#include <stdio.h>
#include <string.h>

static jmp_buf done;
static unsigned cycle, attempts, aborts;
static void (*task)(ULONG);
static const uint8_t *pending;
static uint8_t saved[116];
static uint16_t length;

UINT tx_thread_create(TX_THREAD *thread, const char *name, void (*entry)(ULONG), ULONG arg,
                      void *stack, ULONG size, UINT priority, UINT threshold, ULONG slice,
                      UINT start)
{
    assert(thread && name && stack && size && !arg && !slice && start);
    assert(priority == 15 && threshold == priority);
    task = entry;
    return 0;
}

static void advance(void)
{
    if (++cycle == 5)
        longjmp(done, 1);
}

ULONG tx_time_get(void)
{
    return cycle * 50U;
}
void tx_thread_sleep(ULONG ticks)
{
    assert(ticks == 50);
    advance();
}

void Loopback_WaitReport(LoopbackReport *out)
{
    advance();
    *out = (LoopbackReport){1, -2, 3, 4, 120, cycle};
}

bool IMU_GetSnapshotWithCount(INS_t *out, uint32_t *count)
{
    *out = (INS_t){.ins_flag = 1};
    *count = cycle * 12;
    return true;
}

void Motor_GetSnapshot(MotorSnapshot *out)
{
    *out = (MotorSnapshot){.positions = {42}, .valid = 1, .diagnostics = {19}};
}

#ifdef IMU_PROBE
static unsigned announced;
void IMU_GetProbeSnapshot(ImuProbeSnapshot *out)
{
    *out =
        (ImuProbeSnapshot){.stage = 1, .good_groups = cycle * 12, .needs_announcement = !announced};
}
void IMU_ProbeAnnounce(uint32_t stage)
{
    assert(stage == 1 && cycle == 2);
    ++announced;
}
#endif

bool VofaUart_Ready(void)
{
    return cycle != 3 && cycle != 4;
}
bool VofaUart_Abort(void)
{
    assert(pending && !memcmp(saved, pending, length));
    ++aborts;
    return cycle == 4;
}

bool VofaUart_Send(const uint8_t *frame, uint16_t size, bool blocking)
{
    assert(cycle != 3);
    ++attempts;
    float ch[28];
    assert(size <= sizeof saved && size >= 28);
    assert(!memcmp(frame + size - 4, (uint8_t[]){0, 0, 0x80, 0x7f}, 4));
    memcpy(ch, frame, size - 4);
#ifdef UART5_LOOPBACK
    assert(size == 28 && ch[0] == 1 && ch[1] == -2 && ch[4] == 120 && ch[5] == cycle);
#else
    assert(ch[4] == (cycle == 1 ? 12 : 24));
#ifdef IMU_PROBE
    assert(size == 28 && ch[5] == 100 + vofa_stats.sent && blocking == !announced);
#else
    assert(ch[5] == vofa_stats.sent && ch[6] == 42);
#ifdef MOTOR_ZERO_ONLY
    assert(size == 52);
#else
    assert(size == 116 && ch[12] == 19);
#endif
#endif
#endif
#ifndef IMU_PROBE
    assert(!blocking);
#endif
    pending = frame;
    length = size;
    memcpy(saved, frame, size);
    return cycle != 1;
}

int main(void)
{
    assert(!App_Vofa_Init() && task);
    if (!setjmp(done))
        task(0);
    assert(attempts == 3 && aborts == 2);
    assert(vofa_stats.sent == 2 && vofa_stats.skipped == 3);
#ifdef IMU_PROBE
    assert(announced == 1);
#endif
    printf("PASS: VOFA task, %u bytes, busy buffer and retry\n", length);
}
