#pragma once
#include "ros2_protocol.h"
#include "xbox.h"

typedef enum
{
    CONTROL_NONE,
    CONTROL_XBOX,
    CONTROL_ROS2
} ControlSource;
typedef struct
{
    RosCommand cmd;
    uint32_t stamp_ms, received, rejected;
    bool connected, valid, fresh, stop, emergency, disconnected;
} RosInput;
typedef struct
{
    ControlSource owner, starting;
    bool online, inhibit;
    uint32_t timeouts, last_command_ms;
} Control;

void Control_Receive(RosInput *in, const RosCommand *cmd, uint32_t ms);
RobotRequest Control_Update(Control *ctl, const RosInput *in, XboxControl *pad, XboxFrame frame,
                            Chassis *c, uint32_t us, uint32_t ms);
void Control_Finish(Control *ctl, const Chassis *c);
void Control_Diagnostics(const Control *ctl, const RosInput *in, uint32_t ms, float diag[DIAG_COUNT]);
void Control_Telemetry(RosTelemetry *t, const Chassis *c, const INS_t *imu, float seconds);
