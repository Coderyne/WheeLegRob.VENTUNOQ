#pragma once
#include "tx_api.h"
#include "control_source.h"

UINT App_RosInit(void);
void App_RosConnect(void *instance);
void App_RosTake(RosInput *out);
void App_RosPublish(const Chassis *c, const INS_t *imu, uint32_t ms);
