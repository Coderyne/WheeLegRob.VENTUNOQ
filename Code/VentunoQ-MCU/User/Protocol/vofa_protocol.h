#pragma once
#include "dm_imu.h"
#include "unitree.h"
#include "diagnostics.h"

/* 前 6 通道为 IMU，可追加 6 个电机通道和 16 个诊断通道。 */
#define VOFA_IMU_BYTES 28U
#define VOFA_MOTOR_BYTES (VOFA_IMU_BYTES + UT_COUNT * sizeof(float))
#define VOFA_FULL_BYTES (VOFA_MOTOR_BYTES + DIAG_COUNT * sizeof(float))
void Vofa_PackSix(const float channels[6], uint8_t frame[VOFA_IMU_BYTES]);
void Vofa_PackImu(const INS_t *ins, uint32_t new_samples, uint32_t sequence,
                  uint8_t frame[VOFA_IMU_BYTES]);
void Vofa_AppendMotors(uint8_t *dst, const float positions[UT_COUNT], uint8_t valid,
                       const float diagnostics[DIAG_COUNT]);
