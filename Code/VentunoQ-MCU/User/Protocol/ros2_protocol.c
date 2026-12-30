#include "ros2_protocol.h"
#include <stddef.h>
#include <math.h>
#include <string.h>

#if __BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__
#error ROS2 CDC requires little-endian float32
#endif
_Static_assert(sizeof(float) == 4 && offsetof(RosCommand, flags) == 24, "command layout");
_Static_assert(sizeof(RosTelemetry) == 96 && offsetof(RosTelemetry, running) == 92,
               "telemetry layout");

static uint16_t crc16(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0xffff;
    while (n--)
    {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned i = 0; i < 8; ++i)
            crc = (uint16_t)((crc << 1) ^ ((crc & 0x8000) ? 0x1021 : 0));
    }
    return crc;
}

void Ros_Pack(const RosTelemetry *t, uint8_t frame[ROS_TLM_BYTES])
{
    frame[0] = 0xaa;
    frame[1] = 0x55;
    frame[2] = 1;
    frame[3] = sizeof *t;
    memcpy(frame + 4, t, sizeof *t);
    uint16_t crc = crc16(frame + 2, sizeof *t + 2);
    frame[100] = (uint8_t)crc;
    frame[101] = (uint8_t)(crc >> 8);
}

bool Ros_ParseByte(RosParser *p, uint8_t byte, RosCommand *out)
{
    static const uint8_t header[] = {0xaa, 0x55, 2, 25};
    uint8_t *f = p->data;
    f[p->used++] = byte;
    while (p->used)
    {
        unsigned prefix = p->used < sizeof header ? p->used : sizeof header;
        if (!memcmp(f, header, prefix))
        {
            if (p->used < ROS_CMD_BYTES)
                return false;
            if (crc16(f + 2, 27) == (uint16_t)(f[29] | (f[30] << 8)))
            {
                RosCommand cmd = {0};
                memcpy(&cmd, f + 4, 25);
                p->used = 0;
                /* 停止指令不受未使用的运动字段影响。 */
                if ((cmd.flags & (ROS_STOP | ROS_ESTOP)) || !(cmd.flags & ROS_ENABLE) ||
                    (isfinite(cmd.timestamp) && isfinite(cmd.speed) && isfinite(cmd.yaw_rate) &&
                     isfinite(cmd.roll) && isfinite(cmd.height) && isfinite(cmd.pitch)))
                {
                    *out = cmd;
                    return true;
                }
                ++p->bad;
                return false;
            }
        }
        if (p->used >= 3 && f[0] == 0xaa && f[1] == 0x55)
            ++p->bad;
        --p->used;
        memmove(f, f + 1, p->used);
    }
    return false;
}
