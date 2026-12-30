#include "dm_imu.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4, "DM-IMU requires binary32");
#define PI_F 3.14159265358979323846f

void DM_Request(uint8_t *frame, uint8_t rid)
{
    memset(frame, 0, DM_FRAME_SIZE);
    frame[0] = 0xA5;
    frame[1] = 0x0D;
    frame[2] = DM_ID;
    frame[3] = rid;
    frame[23] = 0x5A;
}

bool DM_Parse(const uint8_t *f, uint8_t rid, DM_Sample *s)
{
    if (f[0] != 0xA5 || f[1] != 0x0D || f[2] != DM_ID || f[3] != rid || f[4] != 0 || f[21] != 0 ||
        f[22] != 0 || f[23] != 0x5A)
        return false;
    float v[4];
    /* H5 和 IMU 均使用小端 IEEE 754 浮点数。 */
    memcpy(v, f + 5, sizeof v);
    if (rid == DM_QUAT)
    {
        float n = 0;
        for (int i = 0; i < 4; ++i)
            n += v[i] * v[i];
        if (!(n > 0.81f && n < 1.21f))
            return false;
        float scale = 1.0f / sqrtf(n);
        for (int i = 0; i < 4; ++i)
            s->quat[i] = v[i] * scale;
        return true;
    }
    if (rid != DM_GYRO && rid != DM_ACCEL)
        return false;
    float limit = rid == DM_GYRO ? 35.0f : 236.0f;
    for (int i = 0; i < 3; ++i)
        if (!isfinite(v[i]) || fabsf(v[i]) > limit)
            return false;
    memcpy(rid == DM_GYRO ? s->gyro : s->accel, v, 3 * sizeof(float));
    return true;
}

void DM_Update(INS_t *ins, const DM_Sample *s, uint32_t now)
{
    /* 传感器与底盘同轴，四元数按 WXYZ 排列。 */
    memcpy(ins->q, s->quat, sizeof ins->q);
    memcpy(ins->Gyro, s->gyro, sizeof ins->Gyro);
    memcpy(ins->Accel, s->accel, sizeof ins->Accel);
    float w = ins->q[0], x = ins->q[1], y = ins->q[2], z = ins->q[3];
    float R[3][3] = {
        {1 - 2 * (y * y + z * z),     2 * (x * y - w * z),     2 * (x * z + w * y)},
        {    2 * (x * y + w * z), 1 - 2 * (x * x + z * z),     2 * (y * z - w * x)},
        {    2 * (x * z - w * y),     2 * (y * z + w * x), 1 - 2 * (x * x + y * y)}
    };
    float previous = ins->Yaw;
    ins->Roll = atan2f(R[2][1], R[2][2]);
    ins->Pitch = asinf(fminf(1, fmaxf(-1, -R[2][0])));
    ins->Yaw = atan2f(R[1][0], R[0][0]);
    float delta = ins->Yaw - previous;
    if (delta > PI_F)
        delta -= 2 * PI_F;
    if (delta < -PI_F)
        delta += 2 * PI_F;
    ins->YawTotalAngle = ins->ins_flag ? ins->YawTotalAngle + delta : ins->Yaw;

    float dt = (now - ins->timestamp_us) * 1e-6f;
    float alpha = ins->ins_flag ? dt / (0.0089f + dt) : 1.0f;
    for (int i = 0; i < 3; ++i)
    {
        float a = ins->Accel[i] - 9.81f * R[2][i];
        ins->MotionAccel_b[i] += alpha * (a - ins->MotionAccel_b[i]);
    }
    for (int i = 0; i < 3; ++i)
    {
        ins->MotionAccel_n[i] = 0;
        for (int j = 0; j < 3; ++j)
            ins->MotionAccel_n[i] += R[i][j] * ins->MotionAccel_b[j];
    }
    ins->timestamp_us = now;
    ins->ins_flag = 1;
}
