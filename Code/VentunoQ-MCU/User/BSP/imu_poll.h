#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    POLL_OK,
    POLL_TIMEOUT,
    POLL_LINE_ERROR
} PollResult;
void IMU_PollMode(bool enable);
PollResult IMU_PollFrame(const uint8_t *request, uint8_t *response, bool *echo, uint32_t budget_us);
