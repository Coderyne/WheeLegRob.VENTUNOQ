#include "unitree.h"
#include <string.h>
#include <math.h>

static uint16_t crc16(const uint8_t *p, unsigned len)
{
    uint16_t crc = 0;
    while (len--)
    {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0x8408U : 0U);
    }
    return crc;
}

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | ((uint16_t)p[1] << 8));
}

bool UT_ZeroTorque(uint8_t id, uint8_t out[UT_TX])
{
    return UT_Torque(id, 0.0f, out);
}

bool UT_Torque(uint8_t id, float output_nm, uint8_t out[UT_TX])
{
    if (!id || id > UT_COUNT)
        return false;
    float limit = UT_TorqueLimit(id);
    bool valid = isfinite(output_nm);
    if (!valid)
        output_nm = 0.0f;
    if (output_nm > limit)
        output_nm = limit;
    if (output_nm < -limit)
        output_nm = -limit;
    memset(out, 0, UT_TX);
    out[0] = 0xFE;
    out[1] = 0xEE;
    out[2] = 0x90U | id; /* 启用 FOC 与超时保护，速度、位置和增益置零。 */
    uint16_t raw = (uint16_t)(int16_t)(output_nm / UT_RATIO * 256.0f);
    out[3] = (uint8_t)raw;
    out[4] = (uint8_t)(raw >> 8);
    uint16_t crc = crc16(out, 15);
    out[15] = (uint8_t)crc;
    out[16] = (uint8_t)(crc >> 8);
    return valid;
}

UT_Result UT_Decode(uint8_t id, const uint8_t in[UT_RX], UT_Feedback *out)
{
    if (in[0] != 0xFD || in[1] != 0xEE)
        return UT_BAD_HEADER;
    if (crc16(in, 14) != le16(in + 14))
        return UT_BAD_CRC;
    if (!id || id > UT_COUNT || (in[2] & 15U) != id)
        return UT_BAD_ID;
    *out = (UT_Feedback){.encoder = (int32_t)(le16(in + 7) | ((uint32_t)le16(in + 9) << 16)),
                         .torque_q8 = (int16_t)le16(in + 3),
                         .speed_q8 = (int16_t)le16(in + 5),
                         .temperature = (int8_t)in[11],
                         .error = in[12] & 7U,
                         .mode = (in[2] >> 4) & 7U,
                         .timeout = in[2] >> 7,
                         .force = (le16(in + 12) >> 3) & 0xFFFU};
    return UT_OK;
}
