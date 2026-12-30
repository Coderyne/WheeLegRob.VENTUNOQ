#pragma once
#include "dm_imu.h"
#include "unitree.h"

#include "control_config.h"
#include "safety_config.h"

static inline bool Control_Overdue(uint32_t elapsed_us)
{
    return elapsed_us > CONTROL_TIMEOUT_US;
}
typedef struct
{
    float length, phi, theta, dtheta, dlength, dalpha, ddlength, ddtheta;
    float j11, j12, j21, j22;
    float error, integral, support[4], force, moment, wheel;
    bool lifted;
} Leg;

typedef struct
{
    Leg leg[2]; /* 左腿、右腿 */
    float velocity, accel, position, p00, p01, p11;
    float height, roll_set, heading, yaw_rate, split, velocity_set, position_set;
    unsigned samples;
    bool airborne;
} Balance;

static inline float Balance_SpeedLimit(float height)
{
    return height <= 0.23f ? 2 - (height - 0.14f) * (0.5f / 0.09f) : 1.5f - (height - 0.23f) * 10;
}

void Balance_SetSpeed(Balance *b, float speed, float dt);
void Balance_Reset(Balance *b, float yaw);
bool Balance_Step(Balance *b, const INS_t *imu, const float angles[4], float wl, float wr, float dt,
                  float target_height, bool check_theta, float torque[UT_COUNT]);
