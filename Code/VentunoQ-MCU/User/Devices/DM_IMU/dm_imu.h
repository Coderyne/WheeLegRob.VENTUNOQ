#pragma once
#include <stdint.h>
#include <stdbool.h>

#include "safety_config.h"
#define DM_ID 1U
#define DM_FRAME_SIZE 24U
enum
{
    DM_ACCEL = 0,
    DM_GYRO = 1,
    DM_QUAT = 3
};

typedef struct
{
    float quat[4], gyro[3], accel[3];
} DM_Sample;

typedef struct
{
    float q[4], Gyro[3], Accel[3], MotionAccel_b[3], MotionAccel_n[3];
    float Roll, Pitch, Yaw, YawTotalAngle;
    uint32_t timestamp_us;
    uint8_t ins_flag;
} INS_t;

void DM_Request(uint8_t *frame, uint8_t rid);
bool DM_Parse(const uint8_t *frame, uint8_t rid, DM_Sample *s);
void DM_Update(INS_t *ins, const DM_Sample *s, uint32_t now);
