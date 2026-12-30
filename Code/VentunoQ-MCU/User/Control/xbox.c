#include "xbox.h"
#include "safety_config.h"
#include <math.h>

enum
{
    A = 1,
    START = 8
};

/* 控制更新后锁存拒绝原因，避免 20 Hz 降采样漏报。 */
void Xbox_Diagnostics(XboxControl *pad, RobotState before, const Chassis *c, float out[DIAG_COUNT])
{
    if (pad->pressed && before != STANDING && before != SOFT_STOP)
    {
        if (before != READY || c->state == FAULT)
            pad->last_rejection = 1;
        else if (pad->key_block)
            pad->last_rejection = pad->key_block;
        else
            pad->last_rejection = c->state == STANDING ? 0 : c->stand_block;
    }
    bool ready = before == READY && c->state == READY;
    bool lengths = (ready && c->preview_valid) || Chassis_ClosedLoop(c->state);
    out[DIAG_STATE] = (float)Chassis_Status(c);
    out[DIAG_PAD_ONLINE] = pad->online;
    out[DIAG_START_DOWN] = pad->start_down;
    out[DIAG_CENTERED] = pad->centered;
    out[DIAG_CAN_START] =
        ready && pad->online && pad->start_ready && !pad->key_block && !c->stand_block;
    out[DIAG_REJECTION] = (float)pad->last_rejection;
    out[DIAG_LEFT_LENGTH] = lengths ? c->balance.leg[0].length : NAN;
    out[DIAG_RIGHT_LENGTH] = lengths ? c->balance.leg[1].length : NAN;
}

static float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

RobotRequest Xbox_Update(XboxControl *pad, XboxFrame f, Chassis *c, uint32_t now, bool remote)
{
    bool fresh = f.frames != pad->seen;
    pad->seen = f.frames;
    pad->online = (fresh || pad->online) && now - f.stamp < XBOX_TIMEOUT_US;
    bool start = pad->online && (f.buttons & START);
    pad->pressed = fresh && start && !pad->start_down;
    pad->start_down = start;
    pad->centered = pad->online && !(f.lx || f.ly || f.rx || f.ry);
    pad->key_block = start && !pad->start_ready      ? 2U
                     : !pad->centered                ? 3U
                     : (f.buttons & XBOX_STOP_COMBO) ? 4U
                                                     : 0U;
    bool locked = c->state == FAULT && c->fault == PAD_STOP;
    if (f.emergency)
    {
        bool release = locked && pad->unlock_ready && pad->online && fresh;
        pad->unlock_ready = pad->start_ready = false;
        return release ? UNLOCK_REQUEST : PAD_STOP_REQUEST;
    }
    if (!pad->online)
    {
        pad->unlock_ready = pad->start_ready = false;
        /* 手柄超时只清零本地速度，不覆盖 ROS2 的目标。 */
        if (!remote && c->state == STANDING)
            Balance_SetSpeed(&c->balance, 0, 0);
        return NO_REQUEST;
    }
    if (fresh && locked && !(f.buttons & XBOX_STOP_COMBO))
        pad->unlock_ready = true;
    bool edge = fresh && start && pad->start_ready;
    bool reset_roll = fresh && (f.buttons & A) && !pad->a_down;
    pad->a_down = f.buttons & A;
    if (fresh)
        pad->start_ready = !start && (c->state == READY || c->state == STANDING);
    if (remote)
        return NO_REQUEST;
    if (c->state == READY && edge && !pad->key_block)
        return STAND_REQUEST;
    if (c->state != STANDING)
        return NO_REQUEST;
    if (edge)
        return LOWER_REQUEST;

    Balance *b = &c->balance;
    float dt = (now - c->last) * 1e-6f;
    /* 原手柄增量按 10 ms 周期计算。 */
    b->height = clamp(b->height - 0.001f * f.ry * dt, HEIGHT_MIN_M, HEIGHT_MAX_M);
    Balance_SetSpeed(b, f.ly * 0.01f, dt);
    b->heading -= f.lx * 0.025f * dt;
    b->roll_set =
        reset_roll ? 0 : clamp(b->roll_set - f.rx * 0.01f * dt, -ROLL_LIMIT_RAD, ROLL_LIMIT_RAD);
    return NO_REQUEST;
}
