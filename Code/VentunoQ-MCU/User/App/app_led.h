#pragma once
#include "control_source.h"
#include "ws2812.h"

void Led_Publish(const Chassis *c, ControlSource owner);
void Led_Update(uint32_t ms);
