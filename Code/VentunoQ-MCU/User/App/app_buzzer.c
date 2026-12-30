#include "app_buzzer.h"
#include "main.h"

extern TIM_HandleTypeDef htim15;
static TX_THREAD thread;
static _Alignas(8) ULONG stack[384];
static TX_EVENT_FLAGS_GROUP events;
static volatile bool playing;

#define COUNTER_HZ 1000000U
#define PRIORITY 18U
_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000, "Buzzer durations use 1 ms ticks");

typedef struct
{
    uint16_t hz, ms;
} Note;

/* 沿用 H723 提示音，按优先级排列。 */
enum
{
    STOP,
    ERROR_TONE,
    CALIB,
    START,
    BOOT,
    LOW_BATT,
    CUE_COUNT
};
static const Note cues[CUE_COUNT][6] = {
    [STOP] = {{1047, 90}, {0, 50}, {784, 90}, {0, 50}, {523, 160}},
    [ERROR_TONE] = {{392, 200}, {0, 60}, {262, 300}},
    [CALIB] = {{880, 110}, {0, 50}, {1175, 240}},
    [START] = {{2000, 90}, {0, 80}, {2000, 90}, {0, 80}, {2000, 90}},
    [BOOT] = {{659, 120}, {784, 120}, {1047, 400}},
    [LOW_BATT] = {{1500, 100}, {0, 90}, {1500, 100}}
};

void App_Buzzer_Update(const Chassis *c, uint32_t now_us)
{
    static RobotState previous = BOOT_WAIT;
    static RobotFault fault = NONE;
    static bool warned;
    bool soon = Chassis_HomeSoon(c, now_us);
    unsigned cue = CUE_COUNT;
    if (c->state == FAULT && (previous != FAULT || fault != c->fault))
        cue = (c->fault == PAD_STOP || c->fault == STOP_REQUEST) ? STOP : ERROR_TONE;
    else if (c->state == READY &&
             (Chassis_Homing(previous) || (previous == FAULT && fault == PAD_STOP)))
        cue = BOOT;
    else if (c->state == STANDING && previous != STANDING)
        cue = START;
    else if (c->state == SOFT_STOP && previous != SOFT_STOP)
        cue = STOP;
    else if (soon && !warned)
        cue = CALIB;
    previous = c->state;
    fault = c->fault;
    warned = soon;
    if (cue != CUE_COUNT)
        tx_event_flags_set(&events, 1UL << cue, TX_OR);
}

void App_Buzzer_LowBattery(void)
{
    if (!playing)
        tx_event_flags_set(&events, 1UL << LOW_BATT, TX_OR);
}

static void tone(unsigned hz)
{
    uint32_t period = hz ? COUNTER_HZ / hz : 0U;
    if (period)
        __HAL_TIM_SET_AUTORELOAD(&htim15, period - 1U);
    __HAL_TIM_SET_COMPARE(&htim15, TIM_CHANNEL_1, period / 2U);
    htim15.Instance->EGR = TIM_EGR_UG;
}

static void buzzer_task(ULONG arg)
{
    (void)arg;
    /* PC12 接 TIM15_CH1，APB2 不分频。 */
    __HAL_TIM_SET_PRESCALER(&htim15, HAL_RCC_GetPCLK2Freq() / COUNTER_HZ - 1U);
    tone(0);
    if (HAL_TIM_PWM_Start(&htim15, TIM_CHANNEL_1) != HAL_OK)
        return;

    const Note *note = NULL;
    for (;;)
    {
        ULONG flags;
        UINT status = tx_event_flags_get(&events, (1UL << CUE_COUNT) - 1U, TX_OR_CLEAR, &flags,
                                         note ? note->ms : TX_WAIT_FOREVER);
        if (status == TX_SUCCESS)
        {
            unsigned cue = 0;
            while (!(flags & (1UL << cue)))
                ++cue;
            note = cues[cue];
        }
        else if (status == TX_NO_EVENTS && note)
        {
            ++note;
            if (!note->ms)
                note = NULL;
        }
        else
        {
            tone(0);
            return;
        }
        playing = note != NULL;
        tone(note ? note->hz : 0U);
    }
}

UINT App_Buzzer_Init(void)
{
    UINT status = tx_event_flags_create(&events, "Buzzer cues");
    if (status != TX_SUCCESS)
        return status;
    return tx_thread_create(&thread, "Buzzer", buzzer_task, 0, stack, sizeof stack, PRIORITY,
                            PRIORITY, TX_NO_TIME_SLICE, TX_AUTO_START);
}
