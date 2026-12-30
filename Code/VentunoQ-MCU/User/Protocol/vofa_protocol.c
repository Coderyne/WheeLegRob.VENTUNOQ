#include "vofa_protocol.h"
#include <math.h>
#include <string.h>

_Static_assert(sizeof(float) == 4 && UT_COUNT == 6 && DIAG_COUNT == 16, "JustFloat layout");

void Vofa_PackSix(const float channels[6], uint8_t frame[VOFA_IMU_BYTES])
{
    const uint8_t tail[4] = {0, 0, 0x80, 0x7F};
    memcpy(frame, channels, 6 * sizeof(float));
    memcpy(frame + 6 * sizeof(float), tail, sizeof tail);
}

void Vofa_PackImu(const INS_t *ins, uint32_t new_samples, uint32_t sequence,
                  uint8_t frame[VOFA_IMU_BYTES])
{
    const float deg = 180.0f / 3.14159265358979323846f;
    /* 丢帧时保留上次角度，用有效位标记过期数据。 */
    const float channels[6] = {ins->Roll * deg,    ins->Pitch * deg,
                               ins->Yaw * deg,     ins->ins_flag ? 1.0f : 0.0f,
                               (float)new_samples, (float)(sequence % 20U)};
    Vofa_PackSix(channels, frame);
}

void Vofa_AppendMotors(uint8_t *dst, const float positions[UT_COUNT], uint8_t valid,
                       const float diagnostics[DIAG_COUNT])
{
    float values[UT_COUNT + DIAG_COUNT];
    for (unsigned i = 0; i < UT_COUNT; ++i)
        values[i] = (valid & (1U << i)) ? positions[i] : NAN;
    unsigned count = UT_COUNT;
    if (diagnostics)
    {
        memcpy(values + count, diagnostics, DIAG_COUNT * sizeof(float));
        count += DIAG_COUNT;
    }
    memcpy(dst, values, count * sizeof(float));
    memcpy(dst + count * sizeof(float), (uint8_t[]){0, 0, 0x80, 0x7F}, 4);
}
