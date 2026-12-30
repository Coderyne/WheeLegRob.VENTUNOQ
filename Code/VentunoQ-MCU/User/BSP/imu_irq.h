#pragma once
#include <stdint.h>
#include <stdbool.h>

typedef enum
{
    IMU_IRQ_OK,
    IMU_IRQ_TIMEOUT,
    IMU_IRQ_ERROR
} ImuIrqResult;
bool IMU_IrqInit(void);
ImuIrqResult IMU_IrqFrame(const uint8_t *request, uint8_t *response, bool *echo, uint32_t deadline,
                          uint32_t *received_us);
void IMU_RxDoneIRQ(void);
void IMU_TxDoneIRQ(void);
void IMU_ErrorIRQ(void);
