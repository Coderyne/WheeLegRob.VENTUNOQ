#pragma once
#include "main.h"

extern UART_HandleTypeDef huart3, huart5, huart7;

#define CONTROL_PERIOD_US 3000U
#define DEBUG_PERIOD_US 50000U

void RobotIO_Start(void);
static inline uint32_t RobotIO_Us(void)
{
    return TIM2->CNT;
}
void RobotIO_SetDeadline(uint32_t deadline);
void RobotIO_CancelDeadline(void);
void RobotIO_ControlIRQ(void);
void RobotIO_DebugIRQ(void);
void RobotIO_TimeoutIRQ(void);
