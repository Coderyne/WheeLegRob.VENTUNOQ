#include "xbox_receiver.h"
#include "communication_config.h"
#include <string.h>

static int8_t axis(uint8_t byte)
{
    int v = (int)byte - 128;
    if (v > -5 && v < 5)
        return 0;
    return v > 100 ? 100 : v < -100 ? -100 : v;
}

void Xbox_Push(XboxReceiver *r, uint8_t byte, uint32_t now)
{
    if (now - r->last_byte > XBOX_FRAME_GAP_US)
        r->used = 0;
    r->last_byte = now;
    uint8_t *p = r->data;
    p[r->used++] = byte;
    while (r->used)
    {
        if (p[0] == 7 && (r->used == 1 || p[1] == 0x21))
        {
            if (r->used < 11)
                return;
            uint8_t sum = 0;
            for (unsigned i = 0; i < 10; ++i)
                sum += p[i];
            if (sum == p[10])
            {
                XboxFrame *f = &r->latest;
                *f = (XboxFrame){axis(p[2]),
                                 axis(p[3]),
                                 axis(p[4]),
                                 axis(p[5]),
                                 p[6] > 100 ? 100 : p[6],
                                 p[7] > 100 ? 100 : p[7],
                                 p[8],
                                 p[9],
                                 now,
                                 f->frames + 1,
                                 f->emergency ||
                                     ((p[8] & XBOX_STOP_COMBO) == XBOX_STOP_COMBO &&
                                      (f->buttons & XBOX_STOP_COMBO) != XBOX_STOP_COMBO)};
                r->used = 0;
                return;
            }
            ++r->rejected;
        }
        /* 丢字节后保留可能重叠的帧头。 */
        --r->used;
        memmove(p, p + 1, r->used);
    }
}
