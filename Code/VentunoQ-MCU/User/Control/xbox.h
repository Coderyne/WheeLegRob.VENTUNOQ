#pragma once
#include "diagnostics.h"
#include "chassis.h"
#include "xbox_receiver.h"

typedef struct
{
    uint32_t seen;
    bool online, start_ready, unlock_ready, a_down;
    bool start_down, centered, pressed;
    unsigned key_block, last_rejection;
} XboxControl;

void Xbox_Diagnostics(XboxControl *pad, RobotState before, const Chassis *c, float out[DIAG_COUNT]);
RobotRequest Xbox_Update(XboxControl *pad, XboxFrame f, Chassis *c, uint32_t now, bool remote);
