#pragma once
#include "robot_config.h"
#include <stdint.h>
#include <stdbool.h>

enum
{
    UT_COUNT = 6,
    UT_TX = 17,
    UT_RX = 16
};
typedef struct
{
    int32_t encoder; /* 有符号转子计数，每圈 32768 */
    int16_t torque_q8, speed_q8;
    int8_t temperature;
    uint8_t error, mode, timeout;
    uint16_t force;
} UT_Feedback;

typedef enum
{
    UT_OK,
    UT_BAD_HEADER,
    UT_BAD_CRC,
    UT_BAD_ID
} UT_Result;
#define UT_RATIO 6.33f
#define UT_COUNT_RAD (6.28318530718f / (32768.0f * UT_RATIO))
#define UT_SPEED_RAD (6.28318530718f / (256.0f * UT_RATIO))
/* 按电机 ID 限制输出轴力矩（N·m）。 */
static inline float UT_TorqueLimit(uint8_t id)
{
    return id % 3 ? HIP_TORQUE_LIMIT_NM : WHEEL_TORQUE_LIMIT_NM;
}

bool UT_Torque(uint8_t id, float output_nm, uint8_t out[UT_TX]);
bool UT_ZeroTorque(uint8_t id, uint8_t out[UT_TX]);
UT_Result UT_Decode(uint8_t id, const uint8_t in[UT_RX], UT_Feedback *out);
