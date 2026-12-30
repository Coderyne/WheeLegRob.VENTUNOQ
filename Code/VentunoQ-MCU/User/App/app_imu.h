#pragma once
#include "tx_api.h"
#include "dm_imu.h"

typedef struct
{
    uint32_t missed_periods, budget_exhausted;
    uint32_t samples, timeouts, invalid, uart_errors, overruns;
    uint32_t last_us[4], max_us[4], cycle_us, max_cycle_us;
    uint32_t local_echo;
} IMU_Stats;

extern volatile IMU_Stats imu_stats;
UINT App_IMU_Init(void);
bool IMU_GetSnapshot(INS_t *out);
bool IMU_GetSnapshotWithCount(INS_t *out, uint32_t *count);
#ifdef IMU_PROBE
typedef struct
{
    uint32_t stage, good_groups, previous_run[4];
    bool needs_announcement;
} ImuProbeSnapshot;

void IMU_GetProbeSnapshot(ImuProbeSnapshot *out);
void IMU_ProbeAnnounce(uint32_t current);
#endif
