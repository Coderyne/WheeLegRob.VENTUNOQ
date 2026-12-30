#include "led_config.h"
#if ENABLE_WS2812
#include "app_led.h"
#endif
#include "app_chassis.h"
#include "app_imu.h"
#include "motor_bus.h"
#include "communication_config.h"
#include "robot_config.h"
#include "chassis.h"
#ifdef ROS2_CDC
#include "xbox_uart.h"
#include "app_ros2.h"
#include "app_buzzer.h"
#endif
#include "robot_io.h"

#ifdef MOTOR_ZERO_ONLY
#define PERIOD_TICKS (TX_TIMER_TICKS_PER_SECOND / 50U)
#define MOTOR_PRIORITY 5U
#else
#define PERIOD_TICKS (TX_TIMER_TICKS_PER_SECOND / BALANCE_HZ)
#define MOTOR_PRIORITY 3U /* 优先级高于 IMU 采集线程。 */
#endif
_Static_assert(TX_TIMER_TICKS_PER_SECOND % BALANCE_HZ == 0, "Motor period must be integral");

Chassis chassis;
volatile uint32_t chassis_request;
static TX_THREAD thread;
static _Alignas(8) ULONG stack[2048];
#if ENABLE_VOFA
static MotorSnapshot latest;
#endif
static uint8_t commands[UT_COUNT][UT_TX];
volatile uint32_t motor_rounds, motor_missed, motor_round_us, motor_max_us;

#ifndef MOTOR_ZERO_ONLY
static Control control;
static XboxControl pad;
#endif

#if ENABLE_VOFA
void Motor_GetSnapshot(MotorSnapshot *out)
{
    TX_INTERRUPT_SAVE_AREA
    TX_DISABLE
    *out = latest;
    TX_RESTORE
    uint32_t now = RobotIO_Us();
    for (unsigned i = 0; i < UT_COUNT; ++i)
        if (now - out->stamp_us[i] >= MOTOR_STALE_US)
            out->valid &= ~(1U << i);
}
#endif

#ifndef MOTOR_ZERO_ONLY
/* 部分关节可能已收到力矩指令，故障后立即向全部电机补发零力矩。 */
static void release_all(void)
{
    UT_Feedback discard;
    for (unsigned i = 0; i < UT_COUNT; ++i)
    {
        UT_ZeroTorque(i + 1, commands[i]);
        (void)MotorBus_Exchange(i + 1, commands[i], &discard);
    }
}

#endif

static void poll_motors(ULONG arg)
{
    (void)arg;
    /* 与 IMU 采集错开半个周期。 */
    ULONG next = tx_time_get() + 2U;
    static const uint8_t order[UT_COUNT] = MOTOR_POLL_ORDER;
    MotorSnapshot round = {0};
    Chassis_Init(&chassis, RobotIO_Us());
#ifndef MOTOR_ZERO_ONLY
    XboxUart_Start();
#endif
    for (;;)
    {
        ULONG now = tx_time_get();
        if ((LONG)(next - now) < 0)
        {
            ULONG missed = (now - next + PERIOD_TICKS - 1U) / PERIOD_TICKS;
            motor_missed += missed;
            next += missed * PERIOD_TICKS;
        }
        if (next != now)
            tx_thread_sleep(next - now);
        next += PERIOD_TICKS;
#ifndef MOTOR_ZERO_ONLY
        INS_t imu;
        IMU_GetSnapshot(&imu);
        XboxFrame frame = XboxUart_Take();
#endif
        uint32_t start = RobotIO_Us();
#ifndef MOTOR_ZERO_ONLY
        RobotState before = chassis.state;
        RosInput input;
        App_RosTake(&input);
        uint32_t ms = tx_time_get();
        RobotRequest request = Control_Update(&control, &input, &pad, frame, &chassis, start, ms);
        if (chassis_request == ESTOP_REQUEST)
            request = ESTOP_REQUEST;
        else if (chassis_request == LOWER_REQUEST)
        {
            if (request != PAD_STOP_REQUEST && request != ESTOP_REQUEST)
                request = LOWER_REQUEST;
            chassis_request = NO_REQUEST;
        }
        /* 根据上一轮完整反馈计算本轮指令。 */
        Chassis_Step(&chassis, &imu, round.motor, round.valid, start, request);
        const bool closed_loop = Chassis_ClosedLoop(chassis.state);
#endif
        round.valid = 0;
        /* 标定时向两轮发送零力矩，避免看门狗超时。 */
        for (unsigned k = 0; k < UT_COUNT; ++k)
        {
            uint8_t id = order[k], i = id - 1;
#ifndef MOTOR_ZERO_ONLY
            if (chassis_request == ESTOP_REQUEST)
                Chassis_Fail(&chassis, STOP_REQUEST, 0);
            if (closed_loop && Control_Overdue(RobotIO_Us() - start))
                Chassis_Fail(&chassis, DEADLINE, 0);
            if (!UT_Torque(id, chassis.torque[i], commands[i]))
                Chassis_Fail(&chassis, GEOMETRY, id);
#endif
            bool received = MotorBus_Exchange(id, commands[i], &round.motor[i]);
            if (received)
            {
#if ENABLE_VOFA
                round.stamp_us[i] = RobotIO_Us();
#endif
                round.valid |= 1U << i;
            }
#ifndef MOTOR_ZERO_ONLY
            if (closed_loop)
                Chassis_MotorFail(&chassis, Chassis_MotorIssue(&round.motor[i], received, id));
            if (closed_loop && Control_Overdue(RobotIO_Us() - start))
                Chassis_Fail(&chassis, DEADLINE, 0);
            if (before != FAULT && chassis.state == FAULT)
            {
                release_all();
                break;
            }
#endif
        }
#ifndef MOTOR_ZERO_ONLY
        /* 首轮没有历史反馈。 */
        if (!motor_rounds && chassis.state == BOOT_WAIT)
            chassis.last_block = 0;
        Control_Finish(&control, &chassis);
#if ENABLE_WS2812
        Led_Publish(&chassis, control.owner);
#endif
#if ENABLE_VOFA
        Xbox_Diagnostics(&pad, before, &chassis, round.diagnostics);
        Control_Diagnostics(&control, &input, ms, round.diagnostics);
#endif
        App_Buzzer_Update(&chassis, start);
        App_RosPublish(&chassis, &imu, ms);
#endif
#if ENABLE_VOFA
        Chassis_VofaPositions(&chassis, round.motor, round.positions);
        TX_INTERRUPT_SAVE_AREA
        TX_DISABLE
        latest = round;
        TX_RESTORE
#endif
        motor_round_us = RobotIO_Us() - start;
        if (motor_round_us > motor_max_us)
            motor_max_us = motor_round_us;
        ++motor_rounds;
    }
}

UINT App_Chassis_Init(void)
{
    if (!MotorBus_Init())
        return TX_THREAD_ERROR;
    for (unsigned i = 0; i < UT_COUNT; ++i)
        if (!UT_ZeroTorque(i + 1, commands[i]))
            return TX_THREAD_ERROR;
    return tx_thread_create(&thread, "Unitree chassis", poll_motors, 0, stack, sizeof stack,
                            MOTOR_PRIORITY, MOTOR_PRIORITY, TX_NO_TIME_SLICE, TX_AUTO_START);
}
