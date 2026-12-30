#pragma once
#include "communication_config.h"
#include "diagnostics.h"
#include "tx_api.h"
#include "unitree.h"

typedef struct
{
    UT_Feedback motor[UT_COUNT]; /* 下标为电机 ID 减一 */
    uint8_t valid;
#if ENABLE_VOFA
    float positions[UT_COUNT];   /* 髋关节用角度，轮电机用原始计数 */
    uint32_t stamp_us[UT_COUNT];
    float diagnostics[DIAG_COUNT];
#endif
} MotorSnapshot;

extern volatile uint32_t motor_rounds, motor_missed, motor_round_us, motor_max_us;
UINT App_Chassis_Init(void);
#if ENABLE_VOFA
void Motor_GetSnapshot(MotorSnapshot *out);
#endif
