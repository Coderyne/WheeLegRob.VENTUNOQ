#include "control_source.h"
#include "safety_config.h"
#include <math.h>
#include <string.h>

void Control_Receive(RosInput *in, const RosCommand *cmd, uint32_t ms)
{
    in->cmd = *cmd;
    in->stamp_ms = ms;
    ++in->received;
    in->valid = in->fresh = true;
    /* 同批后续使能指令不能覆盖停止请求。 */
    in->emergency |= (cmd->flags & ROS_ESTOP) != 0;
    in->stop |= (cmd->flags & ROS_STOP) != 0 || !(cmd->flags & ROS_ENABLE);
}

static void targets(Balance *b, const RosCommand *cmd, bool fresh, float dt)
{
    if (fresh)
    {
        if (cmd->height >= HEIGHT_MIN_M && cmd->height <= HEIGHT_MAX_M)
            b->height += 0.3f * (cmd->height - b->height);
        float roll = fminf(ROLL_LIMIT_RAD, fmaxf(-ROLL_LIMIT_RAD, cmd->roll));
        b->roll_set += 0.5f * (roll - b->roll_set);
    }
    Balance_SetSpeed(b, cmd->speed, dt);
    b->heading += fminf(ROS_YAW_LIMIT_RAD_S, fmaxf(-ROS_YAW_LIMIT_RAD_S, cmd->yaw_rate)) * dt;
}

RobotRequest Control_Update(Control *ctl, const RosInput *in, XboxControl *pad, XboxFrame frame,
                            Chassis *c, uint32_t us, uint32_t ms)
{
    bool remote = ctl->owner == CONTROL_ROS2;
    bool running = c->state == STANDING;
    bool holding = running && ctl->owner == CONTROL_NONE;
    bool fresh_pad = frame.frames != pad->seen;
    ctl->starting = CONTROL_NONE;
    ctl->online = in->connected && in->valid && ms - in->stamp_ms <= ROS_COMMAND_TIMEOUT_MS;
    bool enable = ctl->online && in->fresh && (in->cmd.flags & ROS_ENABLE) &&
                  !(in->cmd.flags & (ROS_STOP | ROS_ESTOP));
    bool take = enable && !ctl->inhibit && (running || c->state == READY);
    RobotRequest local =
        Xbox_Update(pad, frame, c, us, remote || holding || take || in->stop || in->emergency);
    c->pad_online = pad->online;
    if (in->emergency)
        return ESTOP_REQUEST;
    if (local == PAD_STOP_REQUEST || local == UNLOCK_REQUEST)
        return local;
    if (c->state != READY && !running)
        return NO_REQUEST;
    if (in->stop)
    {
        /* 同批使能不能抵消停止请求。 */
        ctl->inhibit = enable;
        return running ? LOWER_REQUEST : NO_REQUEST;
    }
    if (remote)
    {
        uint32_t stamp = take ? in->stamp_ms : ms;
        if (stamp - ctl->last_command_ms > ROS_COMMAND_TIMEOUT_MS)
            ++ctl->timeouts;
        if (!take && (!ctl->online || in->disconnected))
        {
            ctl->owner = CONTROL_NONE;
            Balance_SetSpeed(&c->balance, 0, 0);
            return NO_REQUEST;
        }
    }
    if (take)
        ctl->last_command_ms = in->stamp_ms;
    if (take && !running)
    {
        ctl->starting = CONTROL_ROS2;
        return STAND_REQUEST;
    }
    if (running && (remote || take))
    {
        ctl->owner = CONTROL_ROS2;
        targets(&c->balance, &in->cmd, in->fresh, (us - c->last) * 1e-6f);
        return NO_REQUEST;
    }
    /* 断流后等一帧松键、回中的手柄数据，再接受手柄运动。 */
    if (holding && fresh_pad && pad->centered && !frame.buttons && !frame.buttons2)
        ctl->owner = CONTROL_XBOX;
    if (local == STAND_REQUEST)
        ctl->starting = CONTROL_XBOX;
    return local;
}

void Control_Finish(Control *ctl, const Chassis *c)
{
    if (c->state == STANDING)
    {
        if (ctl->starting != CONTROL_NONE)
            ctl->owner = ctl->starting;
    }
    else if (c->state != SOFT_STOP)
    {
        if (c->state == FAULT)
            ctl->inhibit = true;
        ctl->owner = CONTROL_NONE;
    }
}

void Control_Diagnostics(const Control *ctl, const RosInput *in, uint32_t ms, float diag[DIAG_COUNT])
{
    diag[DIAG_CONNECTED] = in->connected;
    diag[DIAG_ROS_ONLINE] = ctl->online;
    diag[DIAG_OWNER] = (float)ctl->owner;
    diag[DIAG_FLAGS] = in->cmd.flags;
    diag[DIAG_RECEIVED] = (float)in->received;
    diag[DIAG_REJECTED] = (float)in->rejected;
    diag[DIAG_AGE_MS] = in->valid ? (float)(ms - in->stamp_ms) : -1.0f;
    diag[DIAG_TIMEOUTS] = (float)ctl->timeouts;
}

void Control_Telemetry(RosTelemetry *t, const Chassis *c, const INS_t *imu, float seconds)
{
    const Balance *b = &c->balance;
    *t = (RosTelemetry){.timestamp = seconds,
                        .roll = imu->Roll,
                        .pitch = imu->Pitch,
                        .yaw = imu->Yaw,
                        .running = Chassis_ClosedLoop(c->state)};
    memcpy(t->gyro, imu->Gyro, sizeof t->gyro);
    memcpy(t->accel, imu->MotionAccel_n, sizeof t->accel);
    if (!t->running && !c->preview_valid)
        return;
    t->velocity = b->velocity;
    t->position = b->position;
    for (unsigned i = 0; i < 2; ++i)
    {
        const Leg *l = &b->leg[i];
        t->leg[i] = (RosLeg){l->theta, l->length, t->running ? c->torque[3 * i + 2] : 0,
                             t->running ? l->moment : 0, l->dtheta};
        t->lifted[i] = l->lifted;
    }
}
