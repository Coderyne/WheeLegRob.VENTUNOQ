#pragma once
#include "tx_api.h"
#include "chassis.h"

UINT App_Buzzer_Init(void);
/* 仅底盘线程在每轮结束时调用。 */
void App_Buzzer_Update(const Chassis *c, uint32_t now_us);
void App_Buzzer_LowBattery(void);
