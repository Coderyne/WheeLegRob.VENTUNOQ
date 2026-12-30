#include "control_source.h"
#include <math.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#ifdef TEST_LEGACY
#include "legacy_ros2.h"
#endif
#define CHECK(x)                                                                                   \
    do                                                                                             \
    {                                                                                              \
        if (!(x))                                                                                  \
        {                                                                                          \
            fprintf(stderr, "line %d: %s\n", __LINE__, #x);                                        \
            exit(1);                                                                               \
        }                                                                                          \
    } while (0)

/* 用 Python 按 <6fB 打包，独立计算 CRC。 */
static const uint8_t cmd[31] = {0xaa, 0x55, 2, 25, 0, 0, 128, 63, 0, 0, 0, 63, 0, 0,    128, 190,
                                0,    0,    0, 62, 0, 0, 128, 62, 0, 0, 0, 0,  1, 0xa3, 0x9f};
static void protocol(void)
{
    RosParser parser = {0};
    RosCommand value = {0};
    int count = 0;
    uint8_t data[sizeof cmd];
    for (unsigned n = 0; n < 5; ++n)
    {
        memcpy(data, cmd, sizeof data);
        if (n == 0)
            data[3] = 24;
        if (n == 1)
            data[30] ^= 1;
        if (n == 2)
        {
            for (unsigned i = 0; i < 14; ++i)
                CHECK(!Ros_ParseByte(&parser, cmd[i], &value));
        }
        for (unsigned i = 0; i < sizeof data; ++i)
            count += Ros_ParseByte(&parser, data[i], &value);
    }
    CHECK(count == 3 && parser.bad == 3 && value.flags == 1 && value.timestamp == 1);
    CHECK(value.speed == 0.5f && value.yaw_rate == -0.25f && value.roll == 0.125f &&
          value.height == 0.25f);
    RosTelemetry t = {
        1,     2,         3,
        4,     {5, 6, 7},
             {8, 9, 10},
        11,    12,        {{13, 14, 15, 16, 17}, {18, 19, 20, 21, 22}},
        23,    1,         0,
        {1, 0}
    };
    uint8_t frame[102];
    Ros_Pack(&t, frame);
    CHECK(frame[0] == 0xaa && frame[1] == 0x55 && frame[2] == 1 && frame[3] == 96);
    CHECK(frame[100] == 0x6b && frame[101] == 0x2e);
    CHECK(!memcmp(&value, cmd + 4, 25));
    for (unsigned i = 0; i < 23; ++i)
    {
        float field;
        memcpy(&field, frame + 4 + 4 * i, 4);
        CHECK(field == (float)(i + 1));
    }
    CHECK(frame[96] == 1 && frame[97] == 0 && frame[98] == 1 && frame[99] == 0);
#ifdef TEST_LEGACY
    ros2_command_t original_cmd = {0};
    ROS2_UnpackCommand(cmd + 4, 25, &original_cmd);
    CHECK(sizeof original_cmd == 25 && !memcmp(&value, &original_cmd, sizeof original_cmd));
    ros2_telemetry_t original = {1,  2,  3,  4,  5,  6,  7,  8,  9,  10, 11, 12, 13, 14,
                                 15, 16, 17, 18, 19, 20, 21, 22, 23, 1,  0,  1,  0};
    uint8_t legacy[ROS2_TLM_BUF_SIZE];
    CHECK(ROS2_PackTelemetry(&original, legacy) == sizeof frame);
    CHECK(!memcmp(frame, legacy, sizeof frame));
#endif
    uint8_t invalid[31];
    memcpy(invalid, cmd, sizeof cmd);
    /* 固定 NaN 位型，CRC 由 Python 独立计算。 */
    uint32_t nan_bits = 0x7fc00000U;
    memcpy(invalid + 8, &nan_bits, 4);
    uint16_t crc = 0x3781;
    memcpy(invalid + 29, &crc, 2);
    for (unsigned i = 0; i < sizeof invalid; ++i)
        CHECK(!Ros_ParseByte(&parser, invalid[i], &value));
    CHECK(parser.bad == 4);
    puts("PASS: CDC command, telemetry, CRC, bad length, truncation and concatenation");
}

static Control ctl;
static RosInput in;
static Chassis c;
static XboxControl pad;
static XboxFrame xbox;
static INS_t imu;
static UT_Feedback motors[6];
static uint32_t ms;
static float diag[DIAG_COUNT];

static void command(unsigned flags)
{
    RosCommand v = {.flags = flags, .speed = 8, .yaw_rate = 1, .height = 0.25f, .roll = 0.12f};
    Control_Receive(&in, &v, ms);
}

static void tick(void)
{
    ms += 4;
    uint32_t us = ms * 1000U;
    imu.timestamp_us = us;
    RobotState before = c.state;
    RobotRequest r = Control_Update(&ctl, &in, &pad, xbox, &c, us, ms);
    Chassis_Step(&c, &imu, motors, 63, us, r);
    Xbox_Diagnostics(&pad, before, &c, diag);
    Control_Finish(&ctl, &c);
    Control_Diagnostics(&ctl, &in, ms, diag);
    in.fresh = in.stop = in.emergency = in.disconnected = false;
    xbox.emergency = false;
}

static void ready(void)
{
    ms = 0;
    ctl = (Control){0};
    in = (RosInput){.connected = true};
    pad = (XboxControl){0};
    xbox = (XboxFrame){0};
    imu = (INS_t){.ins_flag = 1};
    for (int i = 0; i < 6; ++i)
        motors[i].mode = 1;
    Chassis_Init(&c, 0);
    const unsigned home_ms = HOME_DELAY_US / 1000U;
    while (ms < home_ms + HOME_TOTAL_US / 1000U + 600U)
    {
        if (ms == home_ms + 400U)
            command(ROS_ENABLE);
        tick();
    }
    CHECK(c.state == READY && c.preview_valid && ctl.owner == CONTROL_NONE);
}

static void test_single_start(void)
{
    ready();
    uint32_t baseline = in.received;
    RosCommand start = {.flags = ROS_ENABLE};
    Control_Receive(&in, &start, ms);
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_ROS2);
    float height = c.balance.height;
    for (unsigned i = 0; i < 30 * BALANCE_HZ; ++i)
    {
        tick();
        CHECK(c.state == STANDING && c.fault == NONE && !c.start_aborted);
        CHECK(c.balance.velocity_set == 0 && c.balance.height == height);
    }
    CHECK(!ctl.online && !ctl.inhibit && ctl.timeouts == 1);
    CHECK(diag[0] == STANDING && diag[10] == CONTROL_NONE && diag[12] == baseline + 1);

    xbox = (XboxFrame){.frames = 1, .stamp = ms * 1000U, .ly = 80};
    tick();
    CHECK(ctl.owner == CONTROL_NONE && c.balance.velocity_set == 0);
    xbox.ly = 0;
    xbox.buttons = 8;
    ++xbox.frames;
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_NONE);
    xbox.buttons = 0;
    ++xbox.frames;
    tick();
    CHECK(ctl.owner == CONTROL_XBOX && c.balance.velocity_set == 0);
    xbox.ly = 80;
    ++xbox.frames;
    tick();
    CHECK(c.balance.velocity_set > 0);
    command(ROS_ENABLE);
    tick();
    CHECK(ctl.owner == CONTROL_ROS2);
    command(ROS_STOP);
    tick();
    CHECK(c.state == SOFT_STOP);

    ready();
    Control_Receive(&in, &start, ms);
    tick();
    in.connected = in.valid = false;
    in.disconnected = true;
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_NONE && !ctl.timeouts);
    xbox.emergency = true;
    tick();
    CHECK(c.state == FAULT && c.fault == PAD_STOP);
    puts("PASS: single ENABLE holds 30 s, neutral Xbox handoff, disconnect during ramp and stop");
}

static void test_motion_stop(void)
{
    float speed[400], position[400];
    for (int remote = 0; remote <= 1; ++remote)
    {
        ready();
        RosCommand cmd = {.flags = ROS_ENABLE};
        if (remote)
            Control_Receive(&in, &cmd, ms);
        else
        {
            xbox = (XboxFrame){.frames = 1, .stamp = ms * 1000U};
            tick();
            ++xbox.frames;
            xbox.buttons = 8;
        }
        tick();
        CHECK(ctl.owner == (remote ? CONTROL_ROS2 : CONTROL_XBOX));
        /* 每 20 ms 发一帧，逐周期对比前进、回中和倒车。 */
        imu.MotionAccel_n[2] = 30;
        for (unsigned i = 0; i < 400; ++i)
        {
            if (i % 5 == 0)
            {
                int axis = i < 250 ? 50 : i < 320 ? 0 : i < 360 ? -25 : 0;
                if (remote)
                {
                    cmd.speed = axis * 0.01f;
                    Control_Receive(&in, &cmd, ms);
                }
                else
                    xbox = (XboxFrame){.frames = xbox.frames + 1, .stamp = ms * 1000U, .ly = axis};
            }
            if (i == 250)
            {
                c.balance.position = 0.45f;
                c.balance.velocity = 0.3f;
            }
            tick();
            CHECK(c.state == STANDING && !c.balance.airborne);
            if (!remote)
            {
                speed[i] = c.balance.velocity_set;
                position[i] = c.balance.position_set;
            }
            else
            {
                CHECK(c.balance.velocity_set == speed[i]);
                CHECK(c.balance.position_set == position[i]);
            }
            if (i >= 250 && i < 320)
                CHECK(speed[i] == 0 && fabsf(position[i] - 0.5f) < 1e-5f);
        }
    }

    for (int disconnect = 0; disconnect <= 1; ++disconnect)
    {
        RosCommand move = {.flags = ROS_ENABLE, .speed = 0.4f};
        Control_Receive(&in, &move, ms);
        tick();
        if (disconnect)
        {
            in.connected = in.valid = false;
            in.disconnected = true;
        }
        else
        {
            while (ms - in.stamp_ms < ROS_COMMAND_TIMEOUT_MS)
                tick();
        }
        CHECK(c.balance.velocity_set > 0);
        float target = c.balance.position_set;
        c.balance.position = target - 0.1f;
        for (unsigned i = 0; i < 150; ++i)
        {
            tick();
            CHECK(ctl.owner == CONTROL_NONE && c.state == STANDING);
            CHECK(c.balance.velocity_set == 0 && c.balance.position_set == target);
        }
    }
    puts("PASS: Xbox/ROS speed and position match, timeout and disconnect retain targets");
}

int main(void)
{
    protocol();
    test_single_start();
    test_motion_stop();
    ready();
    command(ROS_ENABLE);
    tick();
    command(ROS_STOP);
    tick();
    CHECK(diag[0] == 100 && c.start_aborted);
    for (int i = 0; i < 400; ++i)
    {
        command(ROS_ENABLE);
        tick();
        CHECK(c.state == FAULT || c.state == READY);
        for (unsigned j = 0; j < UT_COUNT; ++j)
            CHECK(c.torque[j] == 0);
    }
    CHECK(diag[0] == 3 && ctl.inhibit && ctl.owner == CONTROL_NONE);
    command(0);
    tick();
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == STANDING);
    command(ROS_ESTOP);
    tick();
    for (int i = 0; i < 400; ++i)
        tick();
    CHECK(c.state == FAULT && !c.start_aborted && diag[0] == 100);

    ready();
    xbox = (XboxFrame){.frames = 1, .stamp = ms * 1000U};
    tick();
    xbox.frames++;
    xbox.buttons = 8;
    tick();
    CHECK(c.state == STANDING);
    xbox.frames++;
    xbox.buttons = 0;
    xbox.stamp = ms * 1000U;
    xbox.ly = -80;
    xbox.lx = 50;
    for (int i = 0; i < 24; ++i)
        tick();
    CHECK(pad.online && c.balance.velocity_set < 0);
    float held_heading = c.balance.heading;
    tick();
    CHECK(!pad.online && diag[0] == STANDING && !c.start_aborted);
    CHECK(c.balance.velocity_set == 0 && c.balance.heading == held_heading);
    CHECK(!ctl.inhibit && ctl.owner == CONTROL_XBOX);
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_ROS2 && c.balance.velocity_set > 0);
    CHECK(c.balance.heading > held_heading && !pad.online);
    for (int i = 0; i < 150; ++i)
    {
        if (i % 5 == 0)
            command(ROS_ENABLE);
        tick();
        CHECK(!pad.online && c.state == STANDING && c.balance.velocity_set > 0);
    }
    CHECK(diag[1] == 0 && diag[10] == CONTROL_ROS2 && !ctl.timeouts);
    puts("PASS: Xbox timeout during ramp holds balance and allows immediate ROS takeover");

    ready();
    imu.Pitch = 0.55f;
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == READY && c.stand_block == 7);
    imu.Pitch = 0;
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_ROS2 && !pad.online);
    tick();
    CHECK(c.balance.position_set > 0 && c.balance.heading > 0);
    float start_height = c.balance.height;
    for (int i = 0; i < 150; ++i)
    {
        if (!(i % 5))
            command(ROS_ENABLE);
        tick();
    }
    CHECK(c.state == STANDING && c.balance.velocity_set > 0 && c.balance.velocity_set <= 2);
    CHECK(c.balance.heading > 0.5f);
    CHECK(c.balance.roll_set > 0.11f && c.balance.height != start_height);
    CHECK(diag[8] == 1 && diag[9] == 1 && diag[10] == 2 && diag[11] == 1);
    RosTelemetry t;
    Control_Telemetry(&t, &c, &imu, 1.5f);
    CHECK(t.running && t.timestamp == 1.5f && t.leg[0].length == c.balance.leg[0].length);
    CHECK(t.leg[0].wheel == c.torque[2] && t.leg[1].wheel == c.torque[5] && !t.jump && !t.battery);
    while (ms - in.stamp_ms < 500)
        tick();
    CHECK(c.state == STANDING);
    float hold_heading = c.balance.heading;
    tick();
    CHECK(c.state == STANDING && ctl.timeouts == 1 && !ctl.online && !ctl.inhibit);
    CHECK(ctl.owner == CONTROL_NONE && c.balance.velocity_set == 0);
    CHECK(c.balance.heading == hold_heading);
    float hold_position = c.balance.position_set;
    float hold_height = c.balance.height;
    for (int i = 0; i < 1400; ++i)
        tick();
    CHECK(c.state == STANDING && c.balance.position_set == hold_position);
    CHECK(c.balance.heading == hold_heading && c.balance.height == hold_height);
    CHECK(ctl.timeouts == 1);
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_ROS2 && c.balance.velocity_set > 0);
    in.connected = false;
    in.valid = false;
    in.disconnected = true;
    tick();
    CHECK(c.state == STANDING && !ctl.online && ctl.owner == CONTROL_NONE);
    CHECK(c.balance.velocity_set == 0 && !ctl.inhibit);
    in.connected = true;
    command(ROS_ENABLE);
    tick();
    CHECK(ctl.owner == CONTROL_ROS2 && c.balance.velocity_set > 0);
    for (unsigned i = 0; i < 130; ++i)
        tick();
    CHECK(ctl.owner == CONTROL_NONE && ctl.timeouts == 2);
    command(ROS_STOP);
    tick();
    CHECK(c.state == SOFT_STOP);
    puts("PASS: ROS motion timeout holds position, reconnect, resume and explicit stop");

    ready();
    xbox = (XboxFrame){.frames = 1, .stamp = ms * 1000U};
    tick();
    xbox.frames++;
    xbox.buttons = 8;
    tick();
    CHECK(c.state == STANDING && ctl.owner == CONTROL_XBOX);
    xbox.ly = -80;
    command(ROS_ENABLE);
    tick();
    CHECK(ctl.owner == CONTROL_ROS2 && c.balance.velocity_set > 0);
    for (int i = 0; i < 26; ++i)
        tick();
    CHECK(!pad.online && ctl.owner == CONTROL_ROS2 && c.balance.velocity_set > 0);
    xbox.emergency = true;
    command(ROS_ENABLE);
    tick();
    CHECK(c.fault == PAD_STOP);
    ready();
    command(ROS_ENABLE);
    tick();
    for (int i = 0; i < 130; ++i)
    {
        command(ROS_ENABLE);
        tick();
    }
    command(ROS_STOP | ROS_ENABLE);
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == SOFT_STOP);
    command(ROS_ESTOP);
    command(ROS_ENABLE);
    tick();
    CHECK(c.state == FAULT && c.fault == STOP_REQUEST);
    for (unsigned i = 0; i < 6; ++i)
        CHECK(c.torque[i] == 0);
    ready();
    command(ROS_ENABLE);
    tick();
    for (int i = 0; i < 130; ++i)
    {
        command(ROS_ENABLE);
        tick();
    }
    command(0);
    tick();
    CHECK(c.state == SOFT_STOP);
    puts("PASS: Xbox ownership, ROS takeover, Xbox emergency, sticky STOP, DISABLE and ESTOP");
}
