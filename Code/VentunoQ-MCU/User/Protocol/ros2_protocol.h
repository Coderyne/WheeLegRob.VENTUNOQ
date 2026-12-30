#pragma once
#include <stdbool.h>
#include <stdint.h>

enum
{
    ROS_ENABLE = 1,
    ROS_STOP = 2,
    ROS_ESTOP = 4,
    ROS_CMD_BYTES = 31,
    ROS_TLM_BYTES = 102
};
typedef struct
{
    float timestamp, speed, yaw_rate, roll, height, pitch;
    uint8_t flags;
} RosCommand;
typedef struct
{
    float theta, length, wheel, moment, dtheta;
} RosLeg;
typedef struct
{
    float timestamp, roll, pitch, yaw, gyro[3], accel[3], velocity, position;
    RosLeg leg[2];
    float battery;
    uint8_t running, jump, lifted[2];
} RosTelemetry;
typedef struct
{
    uint8_t data[ROS_CMD_BYTES], used;
    uint32_t bad;
} RosParser;

bool Ros_ParseByte(RosParser *p, uint8_t byte, RosCommand *out);
void Ros_Pack(const RosTelemetry *t, uint8_t frame[ROS_TLM_BYTES]);
