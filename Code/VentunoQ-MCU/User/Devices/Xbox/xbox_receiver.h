#pragma once
#include <stdbool.h>
#include <stdint.h>

typedef struct
{
    int8_t lx, ly, rx, ry;
    uint8_t lt, rt, buttons, buttons2;
    uint32_t stamp, frames;
    bool emergency;
} XboxFrame;

typedef struct
{
    uint8_t data[11], used;
    uint32_t last_byte, rejected, errors;
    XboxFrame latest;
} XboxReceiver;

enum
{
    XBOX_STOP_COMBO = 7
};
void Xbox_Push(XboxReceiver *r, uint8_t byte, uint32_t now);
