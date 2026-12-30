#include "vofa_protocol.h"
#include "chassis.h"
#include "xbox.h"
#include <stdlib.h>
/* 测试失败时禁止 Windows 弹窗。 */
#define assert(expr)                                                                               \
    do                                                                                             \
    {                                                                                              \
        if (!(expr))                                                                               \
        {                                                                                          \
            fprintf(stderr, "line %d: %s\n", __LINE__, #expr);                                     \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)
#include <math.h>
#include <stdio.h>
#include <string.h>

enum
{
    START_TICK = 10 * BALANCE_HZ,
    TIMEOUT_TICK = 20 * BALANCE_HZ
};
static Chassis c;
static UT_Feedback m[6];
static INS_t imu;
static uint32_t now;
static const unsigned hips[] = {0, 1, 3, 4};

static void reset(void)
{
    now = UINT32_MAX - 10500000U;
    Chassis_Init(&c, now);
    imu = (INS_t){.ins_flag = 1};
    memset(m, 0, sizeof m);
    for (unsigned i = 0; i < 6; ++i)
        m[i].mode = 1;
}

static void check_zero(void)
{
    for (unsigned i = 0; i < 6; ++i)
        assert(c.torque[i] == 0);
}

static void step_valid(RobotRequest r, uint8_t valid)
{
    now += 4000;
    imu.timestamp_us = now;
    Chassis_Step(&c, &imu, m, valid, now, r);
    if (c.state == BOOT_WAIT || c.state == READY || c.state == FAULT)
        check_zero();
    if (Chassis_ClosedLoop(c.state))
    {
        for (unsigned i = 0; i < UT_COUNT; ++i)
            assert(fabsf(c.torque[i]) <= (i % 3 == 2 ? 5.0f : 12.0f));
    }
    if (c.state == CAL_LOW || c.state == CAL_HIGH)
    {
        assert(c.torque[2] == 0 && c.torque[5] == 0);
        assert(c.torque[0] <= 0 && c.torque[0] == c.torque[1]);
        assert(c.torque[3] == -c.torque[0] && c.torque[3] == c.torque[4]);
    }
}

static void step(RobotRequest r)
{
    step_valid(r, 63);
}

static void home(int frozen, float pitch, float roll)
{
    reset();
    imu.Pitch = pitch;
    imu.Roll = roll;
    for (unsigned i = 1; i <= START_TICK + 3 * BALANCE_HZ; ++i)
    {
        if (i > START_TICK)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                int dir = j < 2 ? -1 : 1;
                m[hips[j]].torque_q8 = dir * 80;
                if (!frozen && i <= START_TICK + 100)
                    m[hips[j]].encoder += dir * 50;
            }
        }
        step(i == START_TICK - 150 ? STAND_REQUEST : NO_REQUEST);
        if (i < START_TICK)
            assert(c.state == BOOT_WAIT);
        assert(Chassis_HomeSoon(&c, now) == (i >= START_TICK - BALANCE_HZ / 2 && i < START_TICK));
        if (i == START_TICK)
            assert(c.state == CAL_LOW);
        if (i == START_TICK + 250)
            assert(c.torque[0] == -1.5f);
        if (i == START_TICK + 550)
            assert(c.torque[0] == -2.5f);
    }
}

static XboxReceiver rx;
static XboxControl pad;
static uint8_t packet[] = {7, 33, 128, 128, 128, 128, 200, 50, 0, 0, 0};

static void send_frame(unsigned buttons, int corrupt)
{
    packet[8] = buttons;
    packet[10] = corrupt;
    for (unsigned i = 0; i < 10; ++i)
        packet[10] += packet[i];
    for (unsigned i = 0; i < 11; ++i)
        Xbox_Push(&rx, packet[i], now + 100 * i);
}

static float diag[DIAG_COUNT];
static void control(void)
{
    RobotState before = c.state;
    RobotRequest request = Xbox_Update(&pad, rx.latest, &c, now + 4000, false);
    rx.latest.emergency = false;
    step(request);
    Xbox_Diagnostics(&pad, before, &c, diag);
}

static void test_pad(void)
{
    reset();
    send_frame(7, 1);
    control();
    assert(!pad.online && !rx.latest.frames && rx.rejected);
    Xbox_Push(&rx, 7, now);
    Xbox_Push(&rx, 33, now);
    send_frame(7, 0);
    send_frame(0, 0);
    control();
    assert(c.fault == PAD_STOP && !c.calibrated && rx.latest.frames == 2);
    send_frame(0, 0);
    control();
    send_frame(7, 0);
    control();
    assert(c.state == FAULT);
    home(0, 0, 0);
    for (int i = 0; i < 150; ++i)
    {
        send_frame(8, 0);
        control();
    }
    assert(c.state == READY && pad.online && rx.latest.lt == 100 && rx.latest.rt == 50);
    send_frame(0, 0);
    control();
    packet[2] = 133;
    send_frame(8, 0);
    control();
    assert(c.state == READY);
    assert(diag[2] == 1 && diag[3] == 0 && diag[4] == 0 && diag[5] == 3);
    packet[2] = 132;
    send_frame(0, 0);
    control();
    assert(diag[2] == 0 && diag[3] == 1 && diag[4] == 1 && diag[5] == 3);
    assert(diag[6] == c.balance.leg[0].length && diag[7] == c.balance.leg[1].length);
    int32_t saved = m[3].encoder;
    m[3].encoder += 120000;
    send_frame(8, 0);
    control();
    assert(diag[4] == 0 && diag[5] == 904 && isnan(diag[6]) && isnan(diag[7]));
    m[3].encoder = saved;
    for (int i = 0; i < 18; ++i)
    {
        send_frame(8, 0);
        control();
    }
    assert(diag[5] == 904 && diag[4] == 0 && c.state == READY);
    send_frame(0, 0);
    control();
    assert(diag[4] == 1 && diag[5] == 904);
    m[4].timeout = 1;
    send_frame(8, 0);
    control();
    assert(diag[5] == 335 && c.state == READY);
    m[4].timeout = 0;
    send_frame(0, 0);
    control();
    imu.Pitch = 0.53f;
    send_frame(8, 0);
    control();
    assert(diag[5] == 7 && diag[4] == 0);
    imu.Pitch = 0;
    send_frame(0, 0);
    control();
    send_frame(8, 0);
    control();
    assert(c.state == STANDING);
    assert(diag[5] == 0 && diag[4] == 0 && diag[0] == STANDING);
    packet[2] = packet[3] = packet[4] = 255;
    packet[5] = 0;
    for (int i = 0; i < 160; ++i)
    {
        send_frame(8, 0);
        control();
    }
    assert(c.state == STANDING && c.balance.velocity_set > 0 && c.balance.heading < -1);
    assert(c.balance.roll_set == -0.4f && c.balance.height <= 0.32f);
    send_frame(1, 0);
    control();
    assert(c.balance.roll_set == 0);
    Chassis active = c;
    send_frame(8, 0);
    control();
    assert(c.state == SOFT_STOP && c.balance.velocity_set == 0);
    c = active;
    now = c.last;
    for (int i = 0; i < 26; ++i)
    {
        send_frame(8, 1);
        control();
    }
    assert(!pad.online && c.state == STANDING && c.balance.velocity_set == 0);
    Balance held = c.balance;
    for (int i = 0; i < 150; ++i)
        control();
    assert(c.state == STANDING && c.fault == NONE && c.balance.velocity_set == 0);
    assert(c.balance.position_set == held.position_set && c.balance.heading == held.heading);
    assert(c.balance.height == held.height && c.balance.roll_set == held.roll_set);
    send_frame(8, 0);
    control();
    assert(c.state == STANDING && pad.online && c.balance.velocity_set > 0);
    send_frame(15, 0);
    control();
    assert(c.fault == PAD_STOP);
    send_frame(0, 0);
    control();
    send_frame(7, 0);
    control();
    send_frame(7, 0);
    control();
    assert(c.state == READY && c.fault == NONE);
    puts("PASS: Xbox checksum, resync, start interlock, motion, timeout, stop and unlock");
}

int main(void)
{
    test_pad();
    reset();
    m[2].timeout = m[5].timeout = 1;
    for (int i = 1; i <= START_TICK + 750; ++i)
    {
        step(NO_REQUEST);
        if (i >= START_TICK)
        {
            Chassis_MotorFail(&c, 12);
            assert(c.state != FAULT);
            for (unsigned id = 3; id <= 6; id += 3)
            {
                uint8_t cmd[UT_TX], zero[UT_TX];
                assert(UT_Torque(id, c.torque[id - 1], cmd) && UT_ZeroTorque(id, zero));
                assert(!memcmp(cmd, zero, sizeof cmd));
            }
        }
    }
    assert(c.state == READY && c.calibrated);
    step(NO_REQUEST);
    for (int i = 0; i < 180; ++i)
        step(NO_REQUEST);
    assert(Chassis_Status(&c) == 3 && !c.preview_valid);
    m[2].timeout = m[5].timeout = 0;
    for (unsigned id = 1; id <= 6; ++id)
    {
        UT_Feedback *motor = &m[id - 1];
        step_valid(STAND_REQUEST, 63 ^ (1U << (id - 1)));
        assert(c.state == READY && c.calibrated && !c.preview_valid);
        motor->error = 1;
        step(STAND_REQUEST);
        motor->error = 0;
        motor->mode = 0;
        step(STAND_REQUEST);
        motor->mode = 1;
        motor->temperature = 90;
        step(STAND_REQUEST);
        motor->temperature = 0;
        assert(c.state == READY && c.fault == NONE);
    }
    step(NO_REQUEST);
    assert(c.state == READY && c.preview_valid);
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    /* 接收和下一轮控制检查同一帧，丢帧只计一次。 */
    for (unsigned n = 1; n <= 9; ++n)
    {
        Chassis_MotorFail(&c, 12);
        step_valid(NO_REQUEST, 61);
        assert(c.state == STANDING && c.missed_rounds[1] == n);
    }
    step_valid(NO_REQUEST, 62);
    assert(c.state == STANDING && c.missed_rounds[1] == 0 && c.missed_rounds[0] == 1);
    for (unsigned n = 1; n <= 9; ++n)
    {
        Chassis_MotorFail(&c, 12);
        step_valid(NO_REQUEST, 61);
        assert(c.state == STANDING && c.missed_rounds[1] == n);
    }
    Chassis_MotorFail(&c, 12);
    assert(Chassis_Status(&c) == 312);
    check_zero();
    Chassis lost = c;
    for (int i = 0; i < 24; ++i)
        step(STAND_REQUEST);
    assert(Chassis_Status(&c) == 312);
    step_valid(NO_REQUEST, 61);
    for (int i = 0; i < 24; ++i)
        step(STAND_REQUEST);
    assert(Chassis_Status(&c) == 312);
    step(STAND_REQUEST);
    assert(c.state == READY && c.calibrated && c.fault == NONE && !c.fault_id);
    assert(!memcmp(c.zero, lost.zero, sizeof c.zero));
    for (int i = 0; i < 130; ++i)
        step(NO_REQUEST);
    assert(c.state == READY);
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    step_valid(NO_REQUEST, 61);
    assert(c.state == STANDING);
    m[2].timeout = 1;
    step(NO_REQUEST);
    assert(Chassis_Status(&c) == 333);
    m[2].timeout = 0;
    for (int i = 0; i < 25; ++i)
        step(NO_REQUEST);
    assert(c.state == READY);
    c = lost;
    step(PAD_STOP_REQUEST);
    for (int i = 0; i < 30; ++i)
        step(NO_REQUEST);
    assert(c.state == FAULT && c.fault == PAD_STOP);
    puts(
        "PASS: per-drive dropped frames, consecutive loss, watchdog recovery and emergency priority");
    puts("PASS: READY ignores motor errors and recovers without losing calibration");
    for (unsigned soft = 0; soft < 2; ++soft)
    {
        home(0, 0, 0);
        for (unsigned i = 0; i < 150; ++i)
            step(NO_REQUEST);
        assert(c.preview_valid);
        imu.ins_flag = 0;
        step(STAND_REQUEST);
        assert(Chassis_Status(&c) == 3 && !c.preview_valid && c.calibrated);
        imu.ins_flag = 1;
        now += 4000;
        imu.timestamp_us = now - 25001U;
        Chassis_Step(&c, &imu, m, 63, now, STAND_REQUEST);
        check_zero();
        assert(c.state == READY && c.fault == NONE && !c.preview_valid);
        step(NO_REQUEST);
        assert(c.state == READY && c.preview_valid);
        step(STAND_REQUEST);
        assert(c.state == STANDING);
        if (soft)
        {
            for (unsigned i = 0; i < 150; ++i)
                step(NO_REQUEST);
            step(LOWER_REQUEST);
            assert(c.state == SOFT_STOP);
        }
        now += 4000;
        imu.timestamp_us = now - 25000U;
        Chassis_Step(&c, &imu, m, 63, now, NO_REQUEST);
        assert(c.state == (soft ? SOFT_STOP : STANDING));
        now += 4000;
        imu.timestamp_us = now - 25001U;
        Chassis_Step(&c, &imu, m, 63, now, NO_REQUEST);
        check_zero();
        assert(Chassis_Status(&c) == 400);
        step(STAND_REQUEST);
        assert(c.state == FAULT && c.fault == IMU_LINK);
    }
    puts("PASS: READY recovers from IMU loss, closed loop latches beyond 25 ms");
    for (unsigned j = 0; j < 4; ++j)
    {
        home(0, 0, 0);
        for (unsigned i = 0; i < 150; ++i)
            step(NO_REQUEST);
        unsigned index = hips[j];
        int32_t original = m[index].encoder;
        int32_t delta = (int32_t)(3.3f / UT_COUNT_RAD);
        for (int dir = -1; dir <= 1; dir += 2)
        {
            m[index].encoder = original + dir * delta;
            step(STAND_REQUEST);
            assert(Chassis_Status(&c) == 3 && c.calibrated && c.fault == NONE);
            assert(!c.preview_valid && fabsf(c.angle[j]) > 2.6f);
            m[index].encoder = original;
            step(NO_REQUEST);
            assert(c.state == READY && c.preview_valid);
        }
        step(STAND_REQUEST);
        assert(c.state == STANDING);
        if (j % 2)
        {
            for (unsigned i = 0; i < 150; ++i)
                step(NO_REQUEST);
            step(LOWER_REQUEST);
            assert(c.state == SOFT_STOP);
        }
        m[index].encoder += delta;
        step(NO_REQUEST);
        assert(Chassis_Status(&c) == 901 + (int)index);
        m[index].encoder = original;
        step(STAND_REQUEST);
        assert(c.state == FAULT && c.fault == JOINT_RANGE);
    }
    puts("PASS: all hip limits block READY starts and latch only in closed loop");
    float positions[UT_COUNT];
    reset();
    for (unsigned i = 0; i < UT_COUNT; ++i)
        m[i].encoder = (int)i - 3;
    Chassis_VofaPositions(&c, m, positions);
    const float deg_per_count = 360.0f / (32768.0f * 6.33f);
    for (unsigned j = 0; j < 4; ++j)
        assert(fabsf(positions[hips[j]] - m[hips[j]].encoder * deg_per_count) < 1e-6f);
    assert(positions[2] == -1 && positions[5] == 2);
    home(0, 0.8f, -1.1f);
    assert(c.state == READY && c.calibrated && c.fault == NONE);
    m[2].encoder = -12345;
    m[5].encoder = 67890;
    const int direction[] = {-1, 1, -1, 1};
    for (unsigned j = 0; j < 4; ++j)
        m[hips[j]].encoder += 100;
    Chassis_VofaPositions(&c, m, positions);
    for (unsigned j = 0; j < 4; ++j)
        assert(fabsf(positions[hips[j]] -
                     (c.angle[j] * 57.29578f + direction[j] * 100 * deg_per_count)) < 0.01f);
    assert(positions[2] == -12345 && positions[5] == 67890);
    assert(m[0].encoder == -4900 && m[3].encoder == 5100);
    uint8_t encoded[(UT_COUNT + DIAG_COUNT + 1) * 4];
    XboxControl offline = {0};
    Xbox_Diagnostics(&offline, READY, &c, diag);
    Vofa_AppendMotors(encoded, positions, 0x2f, diag);
    float channels[8];
    memcpy(channels, encoded, sizeof channels);
    assert(channels[0] == positions[0] && isnan(channels[4]) && channels[6] == 3 &&
           channels[7] == 0);
    /* 左右对称地离开限位，转角为 90° − 32.0627°。 */
    for (unsigned j = 0; j < 4; ++j)
        m[hips[j]].encoder =
            c.limit_encoder[j] + (j < 2 ? 1 : -1) * lroundf(57.93728f / deg_per_count);
    Chassis_VofaPositions(&c, m, positions);
    const float horizontal[4] = {-90, 90, 90, -90};
    for (unsigned j = 0; j < 4; ++j)
        assert(fabsf(positions[hips[j]] - horizontal[j]) < 0.002f);
    puts("PASS: VOFA raw and calibrated degrees, horizontal hips, wheel counts and invalid frames");
    check_zero();
    reset();
    imu.Gyro[1] = 0.3f;
    for (int i = 0; i < START_TICK + 50; ++i)
        step(NO_REQUEST);
    assert(c.state == CAL_LOW);
    uint8_t frame[17];
    assert(UT_Torque(1, -1.5f, frame) && frame[3] == 196 && frame[4] == 255);
    assert(UT_Torque(4, 2.5f, frame) && frame[3] == 101 && frame[4] == 0);
    for (uint8_t id = 1; id <= UT_COUNT; ++id)
    {
        int expected = (id == 3 || id == 6) ? 202 : 485;
        for (int sign = -1; sign <= 1; sign += 2)
        {
            assert(UT_Torque(id, sign * 40.0f, frame));
            assert((int16_t)(frame[3] | (frame[4] << 8)) == sign * expected);
        }
    }
    assert(!UT_Torque(3, NAN, frame) && !frame[3] && !frame[4]);
    home(1, 0, 0);
    assert(c.state == READY && c.calibrated);
    home(0, 0, 0);
    assert(c.calibrated && c.state == READY);
    step(NO_REQUEST);
    assert(fabsf(c.angle[0] + 0.5596f) < 1e-5f && fabsf(c.angle[1] - 0.5596f) < 1e-5f);
    assert(fabsf(c.angle[2] - 0.5596f) < 1e-5f && fabsf(c.angle[3] + 0.5596f) < 1e-5f);
    for (unsigned i = 0; i < 200; ++i)
        step(NO_REQUEST);
    assert(c.state == READY && c.preview_valid);
    assert(c.preview[0] != 0);
    Chassis ready = c;
    for (unsigned i = 0; i < UT_COUNT; ++i)
    {
        c = ready;
        now = c.last;
        m[i].speed_q8 = 100;
        assert(m[i].speed_q8 * UT_SPEED_RAD > STATIONARY_LIMIT_RAD_S);
        step(STAND_REQUEST);
        assert(c.state == STANDING && !c.stand_block);
        m[i].speed_q8 = 0;
    }
    for (unsigned side = 0; side < 2; ++side)
    {
        c = ready;
        now = c.last;
        unsigned i = 3 * side;
        int32_t delta = (int32_t)(1.4f / UT_COUNT_RAD);
        m[i].encoder -= delta;
        m[i + 1].encoder += delta;
        step(NO_REQUEST);
        assert(c.preview_valid && !c.stand_block && fabsf(c.balance.leg[side].theta) >= 1.3f);
        step(STAND_REQUEST);
        assert(c.state == STANDING && c.fault == NONE);
        for (unsigned t = 4000; t < STAND_RAMP_US; t += 4000)
        {
            step(NO_REQUEST);
            assert(c.state == STANDING);
        }
        step(NO_REQUEST);
        assert(c.state == FAULT && c.fault == GEOMETRY);
        m[i].encoder += delta;
        m[i + 1].encoder -= delta;
    }
    puts("PASS: moving motors and either leg tilt allowed at start, tilt guard after ramp");
    for (int dir = -1; dir <= 1; dir += 2)
    {
        c = ready;
        now = c.last;
        imu.Pitch = dir * 0.524f;
        step(STAND_REQUEST);
        assert(c.state == READY && c.stand_block == 7);
        imu.Pitch = 0;
        imu.Roll = dir * 0.26f;
        step(STAND_REQUEST);
        assert(c.state == READY && c.stand_block == 7);
        imu.Roll = dir * 0.259f;
        imu.Pitch = dir * 0.5235987756f;
        for (int axis = 0; axis < 3; ++axis)
            imu.Gyro[axis] = dir * 0.5f;
        step(STAND_REQUEST);
        assert(c.state == STANDING && c.fault == NONE);
    }
    puts("PASS: +/-30 degree pitch inclusive, original roll limit, no gyro speed gate");
    c = ready;
    now = c.last;
    imu = (INS_t){.ins_flag = 1};
    check_zero();
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    for (unsigned i = 0; i < 200; ++i)
        step(NO_REQUEST);
    assert(c.state == STANDING && fabsf(c.balance.leg[0].length - c.balance.leg[1].length) < 1e-6f);
    assert(fabsf(c.torque[0] + c.torque[3]) < 1e-4f && fabsf(c.torque[1] + c.torque[4]) < 1e-4f);
    imu.Pitch = 0.08f;
    step(NO_REQUEST);
    assert(c.state == STANDING && fabsf(c.torque[2] + c.torque[5]) < 1e-4f);
    assert(fabsf(c.torque[2]) > 0.001f);
    Chassis active = c;
    c = ready;
    now = UINT32_MAX - 500000U;
    c.last = now;
    c.since = now - READY_DELAY_US;
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    step(LOWER_REQUEST);
    assert(Chassis_Status(&c) == 100 && c.start_aborted);
    Chassis stopped = c;
    for (unsigned i = 1; i < BALANCE_HZ; ++i)
        step(NO_REQUEST);
    assert(c.state == FAULT);
    step(NO_REQUEST);
    assert(c.state == READY && !c.start_aborted && c.calibrated && !c.preview_valid);
    assert(!memcmp(c.zero, ready.zero, sizeof c.zero));
    step(STAND_REQUEST);
    assert(c.state == READY && c.stand_block == 5);

    for (int scenario = 0; scenario < 7; ++scenario)
    {
        c = stopped;
        now = c.last;
        for (unsigned i = 1; i < BALANCE_HZ; ++i)
            step(NO_REQUEST);
        UT_Feedback saved = m[0];
        INS_t level = imu;
        if (scenario == 0)
            m[0].speed_q8 = 100;
        if (scenario == 1)
            m[0].error = 1;
        if (scenario == 2)
            imu.ins_flag = 0;
        if (scenario == 3)
            imu.Roll = 0.3f;
        if (scenario == 4)
            m[0].encoder += 200000;
        if (scenario == 5)
            now += 30000;
        step_valid(NO_REQUEST, scenario == 6 ? 62 : 63);
        m[0] = saved;
        imu = level;
        for (unsigned i = 1; i < BALANCE_HZ; ++i)
            step(NO_REQUEST);
        assert(c.state == FAULT);
        step(NO_REQUEST);
        assert(c.state == READY);
    }

    for (unsigned i = 0; i < 2; ++i)
    {
        c = stopped;
        now = c.last;
        step(i ? PAD_STOP_REQUEST : ESTOP_REQUEST);
        for (unsigned j = 0; j <= BALANCE_HZ; ++j)
            step(NO_REQUEST);
        assert(!c.start_aborted && c.state == FAULT);
        assert(c.fault == (i ? PAD_STOP : STOP_REQUEST));
    }
    puts("PASS: startup stop recovery, timer wrap, interrupted checks and emergency priority");
    c = active;
    now = c.last;
    for (unsigned wheel = 2; wheel < UT_COUNT; wheel += 3)
    {
        for (int dir = -1; dir <= 1; dir += 2)
        {
            c = active;
            now = c.last;
            m[wheel].speed_q8 = (int16_t)(dir * 40.0f / UT_SPEED_RAD);
            assert(fabsf(m[wheel].speed_q8 * UT_SPEED_RAD) > 30.0f);
            step(NO_REQUEST);
            assert(c.state == STANDING && c.fault == NONE);
            step(LOWER_REQUEST);
            step(NO_REQUEST);
            assert(c.state == SOFT_STOP && c.fault == NONE);
            m[wheel].speed_q8 = 0;
        }
    }
    puts("PASS: both wheels above 30 rad/s in either direction during standing and soft stop");
    c = active;
    now = c.last;
    step(LOWER_REQUEST);
    assert(c.state == SOFT_STOP);
    step(ESTOP_REQUEST);
    assert(c.fault == STOP_REQUEST);
    step(STAND_REQUEST);
    assert(c.state == FAULT);
    c = active;
    now = c.last;
    step(LOWER_REQUEST);
    for (unsigned i = 1; i < 5 * BALANCE_HZ; ++i)
        step(NO_REQUEST);
    assert(c.state == SOFT_STOP && now - c.since == 4996000U);
    step(NO_REQUEST);
    assert(Chassis_Status(&c) == 3 && c.fault == NONE && c.calibrated);
    assert(!memcmp(c.zero, active.zero, sizeof c.zero));
    check_zero();
    for (int i = 0; i < 130; ++i)
        step(NO_REQUEST);
    assert(c.state == READY);
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    puts("PASS: soft stop releases at 5 s without fault, preserves calibration and allows restart");
    c = active;
    now = c.last;
    imu.Roll = 0.62f;
    for (int n = 1; n <= 9; ++n)
    {
        step(NO_REQUEST);
        assert(c.state == STANDING && c.tilt_frames == n);
    }
    now += 4000;
    Chassis_Step(&c, &imu, m, 63, now, NO_REQUEST);
    assert(c.state == STANDING && c.tilt_frames == 9);
    imu.Roll = 0;
    step(NO_REQUEST);
    assert(c.tilt_frames == 0);
    for (int soft = 0; soft < 2; ++soft)
    {
        c = active;
        now = c.last;
        imu.Roll = soft ? 0 : -0.62f;
        imu.Pitch = soft ? 0.63f : 0;
        for (int n = 1; n <= 9; ++n)
        {
            step(soft && n == 1 ? LOWER_REQUEST : NO_REQUEST);
            assert(c.state == (soft ? SOFT_STOP : STANDING) && c.tilt_frames == n);
        }
        step(NO_REQUEST);
        assert(Chassis_Status(&c) == 500 && c.tilt_frames == 10);
        Chassis tripped = c;
        step(STAND_REQUEST);
        assert(c.fault == TILT);
        imu.Roll = imu.Pitch = 0;
        imu.ins_flag = 0;
        step(NO_REQUEST);
        assert(c.fault == TILT);
        imu.ins_flag = 1;
        step(STAND_REQUEST);
        assert(c.state == READY && c.calibrated && c.fault == NONE && !c.tilt_frames);
        assert(!memcmp(c.zero, active.zero, sizeof c.zero));
        for (int n = 0; n < 130; ++n)
            step(NO_REQUEST);
        assert(c.state == READY);
        step(STAND_REQUEST);
        assert(c.state == STANDING);
        c = tripped;
        step(soft ? ESTOP_REQUEST : PAD_STOP_REQUEST);
        step(NO_REQUEST);
        assert(c.state == FAULT && c.fault == (soft ? STOP_REQUEST : PAD_STOP));
    }
    puts(
        "PASS: ten distinct tilted samples, reset on level, safe READY recovery and stop priority");
    c = active;
    now = c.last;
    imu.Roll = 0;
    for (int n = 0; n < 9; ++n)
        step_valid(NO_REQUEST, 62);
    assert(c.state == STANDING);
    step_valid(NO_REQUEST, 62);
    assert(c.fault == MOTOR_LINK && c.fault_id == 1);
    check_zero();
    c = active;
    now = c.last;
    step(LOWER_REQUEST);
    for (int n = 0; n < 9; ++n)
        step_valid(NO_REQUEST, 61);
    assert(c.state == SOFT_STOP);
    step_valid(NO_REQUEST, 61);
    assert(Chassis_Status(&c) == 312);
    c = active;
    now = c.last;
    m[0].error = 1;
    step(NO_REQUEST);
    m[0].error = 0;
    for (int i = 0; i < 30; ++i)
        step(NO_REQUEST);
    assert(Chassis_Status(&c) == 321);
    check_zero();
    /* 5 号电机间歇丢帧，末帧也丢失；轮电机正常应答，IMU 离线不影响标定。 */
    reset();
    imu.ins_flag = 0;
    m[4].error = 1;
    m[3].timeout = 1;
    m[0].temperature = 85;
    m[1].mode = 0;
    for (int i = 1; i <= START_TICK + 750; ++i)
    {
        uint8_t valid = 63;
        if ((START_TICK + 750 - i) % 3 == 0)
            valid &= ~(1U << 4);
        m[4].encoder = i;
        step_valid(NO_REQUEST, valid);
        if (i < START_TICK)
            assert(c.state == BOOT_WAIT);
        else if (i < START_TICK + 750)
        {
            for (unsigned j = 0; j < 4; ++j)
            {
                assert(UT_Torque(hips[j] + 1, c.torque[hips[j]], frame));
                assert(frame[3] || frame[4]);
            }
        }
    }
    assert(c.state == READY && c.calibrated);
    assert(c.limit_encoder[3] == START_TICK + 749);
    for (unsigned i = 0; i < 6; ++i)
        m[i] = (UT_Feedback){.mode = 1};
    imu.ins_flag = 1;
    step_valid(NO_REQUEST, 47);
    assert(Chassis_Status(&c) == 3 && c.calibrated);
    assert(!Chassis_ClosedLoop(BOOT_WAIT));
    assert(!Chassis_ClosedLoop(CAL_LOW));
    assert(!Chassis_ClosedLoop(CAL_HIGH));
    assert(!Chassis_ClosedLoop(READY));
    assert(Chassis_ClosedLoop(STANDING));
    assert(Chassis_ClosedLoop(SOFT_STOP));
    reset();
    for (int i = 0; i < START_TICK; ++i)
        step(NO_REQUEST);
    now += 9000;
    step(NO_REQUEST);
    assert(c.state == CAL_LOW && c.torque[0] < 0);
    now -= 3500;
    step(NO_REQUEST);
    assert(c.state == CAL_LOW && c.torque[0] < 0);
    while (now - c.since < 2990000U)
        step(NO_REQUEST);
    assert(c.state == CAL_HIGH);
    now += 9000;
    step(NO_REQUEST);
    assert(c.state == READY && c.calibrated);
    now += 21001;
    step(NO_REQUEST);
    assert(Chassis_Status(&c) == 3 && c.calibrated && !c.preview_valid && c.stand_block == 5);
    for (unsigned i = 0; i < 150; ++i)
    {
        now += 9000;
        step(NO_REQUEST);
        assert(Chassis_Status(&c) == 3 && c.calibrated);
    }
    now += 21001;
    step(STAND_REQUEST);
    assert(c.state == READY && !c.preview_valid && c.stand_block == 600);
    step(NO_REQUEST);
    assert(c.preview_valid);
    step(STAND_REQUEST);
    assert(c.state == STANDING);
    assert(!Control_Overdue(25000U) && Control_Overdue(25001U));
    now += 9000;
    step(NO_REQUEST);
    assert(c.state == STANDING);
    now -= 3500;
    step(NO_REQUEST);
    assert(c.state == STANDING);
    now += 21000;
    step(NO_REQUEST);
    assert(c.state == STANDING);
    now += 21001;
    step(NO_REQUEST);
    assert(Chassis_Status(&c) == 600);
    puts("PASS: delayed READY cycles keep calibration, closed-loop deadline still active");
    for (int scenario = 1; scenario < 6; ++scenario)
    {
        reset();
        for (int i = 0; i < START_TICK + 740; ++i)
            step(NO_REQUEST);
        assert(c.state == CAL_HIGH);
        if (scenario == 1)
            m[0].speed_q8 = 100;
        for (int i = 0; i < 10; ++i)
        {
            if (scenario == 2)
                for (unsigned j = 0; j < 4; ++j)
                    m[hips[j]].encoder = 1000 * i + 100 * j;
            step_valid(scenario == 4   ? ESTOP_REQUEST
                       : scenario == 5 ? LOWER_REQUEST
                                       : NO_REQUEST,
                       scenario == 3 ? 47 : 63);
        }
        if (scenario <= 3)
        {
            assert(c.state == READY && c.calibrated);
            float corrected[6];
            Chassis_VofaPositions(&c, m, corrected);
            for (unsigned j = 0; j < 4; ++j)
            {
                assert(c.limit_encoder[j] == m[hips[j]].encoder);
                assert(fabsf(corrected[hips[j]] / 57.29578f - c.angle[j]) < 1e-5f);
            }
        }
        else
        {
            assert(c.state == FAULT && !c.calibrated);
            assert(c.fault == STOP_REQUEST);
            for (unsigned j = 0; j < 4; ++j)
                assert(c.zero[j] == 0);
        }
        check_zero();
    }
    reset();
    for (int i = 1; i <= START_TICK + 750; ++i)
    {
        m[1].encoder = i;
        step_valid(NO_REQUEST, i > START_TICK + 730 ? 61 : 63);
    }
    assert(Chassis_Status(&c) == 3 && c.limit_encoder[1] == START_TICK + 730);
    reset();
    for (int i = 1; i <= START_TICK + 750; ++i)
        step_valid(NO_REQUEST, i > START_TICK + 500 ? 61 : 63);
    assert(!c.calibrated && Chassis_Status(&c) == 1402);
    puts("PASS: last ID 2 sample survives 80 ms dropout, absent encoder cannot set zero");
    reset();
    m[5].speed_q8 = 100;
    for (int i = 0; i < TIMEOUT_TICK; ++i)
        step(NO_REQUEST);
    assert(Chassis_Status(&c) == 266);
    reset();
    for (int i = 0; i < TIMEOUT_TICK; ++i)
        step_valid(NO_REQUEST, 47);
    assert(Chassis_Status(&c) == 215);
    reset();
    step(NO_REQUEST);
    now += 9000;
    step(NO_REQUEST);
    assert(Chassis_Status(&c) == 0);
    for (unsigned i = 0; i < BALANCE_HZ; ++i)
        step(NO_REQUEST);
    assert(Chassis_Status(&c) == 0);
    puts("PASS: six-motor polling, nonzero Q8, final encoder offsets, ID 5 dropouts and deadline");
    puts("PASS: CH12 wait reasons, startup timeout and READY motor checks");
    puts("PASS: torque, mirrored calibration, rollover, stand, stop and fault interlocks");
}
