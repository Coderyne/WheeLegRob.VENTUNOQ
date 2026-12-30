#include "vofa_protocol.h"
#include "dm_imu.h"
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

static void near_value(float a, float b)
{
    assert(fabsf(a - b) < 0.001f);
}

int main(void)
{
    uint8_t f[24], packet[VOFA_IMU_BYTES];
    DM_Sample s = {0};
    DM_Request(f, DM_QUAT);
    const uint8_t expected[24] = {0xA5, 0x0D, 1, 3, [23] = 0x5A};
    assert(!memcmp(f, expected, sizeof f));
    assert(!DM_Parse(f, DM_QUAT, &s));
    float q[] = {1, 0, 0, 0};
    memcpy(f + 5, q, sizeof q);
    assert(DM_Parse(f, DM_QUAT, &s));
    const unsigned bad[] = {0, 1, 2, 3, 4, 21, 22, 23};
    for (unsigned i = 0; i < sizeof bad / sizeof bad[0]; ++i)
    {
        f[bad[i]] ^= 1;
        assert(!DM_Parse(f, DM_QUAT, &s));
        f[bad[i]] ^= 1;
    }
    q[1] = NAN;
    memcpy(f + 5, q, sizeof q);
    assert(!DM_Parse(f, DM_QUAT, &s));
    DM_Request(f, DM_GYRO);
    float gyro[] = {1, 2, 3};
    memcpy(f + 5, gyro, sizeof gyro);
    assert(DM_Parse(f, DM_GYRO, &s));
    gyro[0] = INFINITY;
    memcpy(f + 5, gyro, sizeof gyro);
    assert(!DM_Parse(f, DM_GYRO, &s));
    DM_Request(f, DM_ACCEL);
    float a[] = {0, 0, 9.81f};
    memcpy(f + 5, a, sizeof a);
    assert(DM_Parse(f, DM_ACCEL, &s));
    INS_t ins = {0};
    DM_Update(&ins, &s, UINT32_MAX - 999);
    assert(!memcmp(ins.Gyro, s.gyro, sizeof ins.Gyro));
    near_value(ins.MotionAccel_b[2], 0);
    near_value(ins.Roll, 0);
    near_value(ins.Pitch, 0);
    near_value(ins.Yaw, 0);
    /* 绕 X 轴正转对应正横滚角。 */
    s.quat[0] = 0.96592583f;
    s.quat[1] = 0.25881905f;
    s.accel[1] = 4.905f;
    s.accel[2] = 8.49571f;
    DM_Update(&ins, &s, 3000);
    assert(!memcmp(ins.q, s.quat, sizeof ins.q));
    assert(!memcmp(ins.Accel, s.accel, sizeof ins.Accel));
    near_value(ins.MotionAccel_b[1], 0);
    near_value(ins.MotionAccel_n[2], 0);
    Vofa_PackImu(&ins, 12, 19, packet);
    float angle[3];
    memcpy(angle, packet, sizeof angle);
    near_value(angle[0], 30);
    near_value(angle[1], 0);
    near_value(angle[2], 0);
    float diag[3];
    memcpy(diag, packet + 12, sizeof diag);
    assert(diag[0] == 1 && diag[1] == 12 && diag[2] == 19);
    assert(!memcmp(packet + 24, (uint8_t[]){0, 0, 0x80, 0x7F}, 4));
    s.quat[2] = s.quat[1];
    s.quat[1] = 0;
    s.accel[0] = -4.905f;
    s.accel[1] = 0;
    DM_Update(&ins, &s, 7000);
    near_value(ins.MotionAccel_b[0], 0);
    Vofa_PackImu(&ins, 13, 19, packet);
    memcpy(angle, packet, sizeof angle);
    near_value(angle[0], 0);
    near_value(angle[1], 30);
    s.quat[2] = 0;
    s.quat[0] = 0.008726535f;
    s.quat[3] = 0.99996192f;
    DM_Update(&ins, &s, 8000);
    s.quat[3] *= -1;
    DM_Update(&ins, &s, 11000);
    Vofa_PackImu(&ins, 12, 19, packet);
    memcpy(angle, packet, sizeof angle);
    near_value(angle[2], -179);
    near_value(ins.YawTotalAngle * 57.29578f, 181);
    ins.ins_flag = 0;
    Vofa_PackImu(&ins, 0, 20, packet);
    memcpy(angle, packet, sizeof angle);
    near_value(angle[2], -179);
    memcpy(diag, packet + 12, sizeof diag);
    assert(diag[0] == 0 && diag[1] == 0 && diag[2] == 0);
    INS_t startup = {0};
    Vofa_PackImu(&startup, 0, 1, packet);
    assert(!memcmp(packet, (uint8_t[20]){0}, 20));
    memcpy(diag, packet + 12, sizeof diag);
    assert(diag[2] == 1);
    assert(!memcmp(packet + 24, (uint8_t[]){0, 0, 0x80, 0x7F}, 4));
    puts("PASS: DM-IMU frames, validation, axes, gravity, wrap and JustFloat");
}
