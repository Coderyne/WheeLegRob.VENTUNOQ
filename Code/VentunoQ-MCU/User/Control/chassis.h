#pragma once
#include "balance.h"

typedef enum
{
    BOOT_WAIT,
    CAL_LOW,
    CAL_HIGH,
    READY,
    STANDING,
    SOFT_STOP,
    FAULT
} RobotState;
typedef enum
{
    NONE,
    STOP_REQUEST,
    START_TIMEOUT,
    MOTOR_LINK,
    IMU_LINK,
    TILT,
    DEADLINE,
    TRAVEL,
    RESERVED_8,
    JOINT_RANGE,
    GEOMETRY,
    RESERVED_11,
    RESERVED_12,
    PAD_STOP,
    NO_ENCODER
} RobotFault;
typedef enum
{
    NO_REQUEST,
    STAND_REQUEST,
    LOWER_REQUEST,
    ESTOP_REQUEST,
    PAD_STOP_REQUEST,
    UNLOCK_REQUEST
} RobotRequest;

typedef struct
{
    RobotState state;
    RobotFault fault;
    uint8_t fault_id, calibrated, last_block, limit_valid;
    uint8_t missed_rounds[UT_COUNT], recovery_rounds;
    uint8_t tilt_frames;
    uint32_t tilt_stamp;
    uint32_t boot, since, last, quiet, settled, observed[UT_COUNT];
    int32_t limit_encoder[4]; /* 机械限位处最后一次有效编码器计数 */
    float zero[4], angle[4], torque[UT_COUNT];
    /* 就绪时只试算，不输出力矩。 */
    float preview[UT_COUNT];
    bool preview_valid, pad_online;
    bool start_aborted;   /* 仅起立渐增阶段的软停允许自动恢复。 */
    unsigned stand_block; /* 本轮起立阻断原因，与锁存故障分开记录。 */
    Balance balance;
} Chassis;

static inline bool Chassis_Homing(RobotState state)
{
    return state == CAL_LOW || state == CAL_HIGH;
}

/* 仅在闭环控制时锁存周期和电机故障。 */
static inline bool Chassis_ClosedLoop(RobotState state)
{
    return state == STANDING || state == SOFT_STOP;
}

bool Chassis_HomeSoon(const Chassis *c, uint32_t now);
void Chassis_Init(Chassis *c, uint32_t now);
void Chassis_Fail(Chassis *c, RobotFault reason, uint8_t id);
uint8_t Chassis_MotorIssue(const UT_Feedback *m, bool received, uint8_t id);
void Chassis_MotorFail(Chassis *c, uint8_t issue);
int Chassis_Status(const Chassis *c);
void Chassis_VofaPositions(const Chassis *c, const UT_Feedback m[UT_COUNT],
                           float positions[UT_COUNT]);
void Chassis_Step(Chassis *c, const INS_t *imu, const UT_Feedback motors[UT_COUNT], uint8_t valid,
                  uint32_t now, RobotRequest request);

extern Chassis chassis;
extern volatile uint32_t chassis_request;
