#pragma once

#define LEG_UPPER_M 0.12f
#define LEG_LOWER_M 0.24f
#define LEG_BASE_M 0.01f
#define HIP_TORQUE_LIMIT_NM 12.0f
#define WHEEL_TORQUE_LIMIT_NM 5.0f
#define MOTOR_POLL_ORDER {1, 4, 2, 5, 3, 6}

/* 顺序为左前、左后、右前、右后，下标为电机 ID 减一。 */
#define HIP_INDICES {0, 1, 3, 4}
#define HIP_SIGNS {-1, 1, -1, 1}
#define HIP_STOP_RAD {-0.5596f, 0.5596f, 0.5596f, -0.5596f}
#define HIP_HOME_PUSH {-1, -1, 1, 1}
