#pragma once
#include "unitree.h"

typedef struct
{
    uint32_t sent, received, timeouts, line_errors, bad_header, bad_crc, wrong_id;
    uint32_t last_us, max_us;
} MotorStats;

extern volatile MotorStats motor_stats[UT_COUNT];
extern volatile uint32_t motor_echo;

bool MotorBus_Init(void);
/* 仅限单线程调用，返回前不得修改指令缓冲区。 */
bool MotorBus_Exchange(uint8_t id, const uint8_t cmd[UT_TX], UT_Feedback *out);
void MotorBus_RxDoneIRQ(void);
void MotorBus_TxDoneIRQ(void);
void MotorBus_ErrorIRQ(void);
