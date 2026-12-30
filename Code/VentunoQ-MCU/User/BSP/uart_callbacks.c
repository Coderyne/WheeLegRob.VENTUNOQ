#include "robot_io.h"

#ifdef UART5_LOOPBACK
#include "uart5_loopback.h"
#else
#include "imu_irq.h"
#ifdef MOTOR_POLL
#include "motor_bus.h"
#endif
#endif

/* 探测和回环模式使用各自的中断处理函数。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *h)
{
#ifdef UART5_LOOPBACK
    if (h == &huart5)
        Loopback_RxDoneIRQ();
#else
    if (h == &huart3)
        IMU_RxDoneIRQ();
#ifdef MOTOR_POLL
    if (h == &huart5)
        MotorBus_RxDoneIRQ();
#endif
#endif
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *h)
{
#ifdef UART5_LOOPBACK
    if (h == &huart5)
        Loopback_TxDoneIRQ();
#else
    if (h == &huart3)
        IMU_TxDoneIRQ();
#ifdef MOTOR_POLL
    if (h == &huart5)
        MotorBus_TxDoneIRQ();
#endif
#endif
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *h)
{
#ifdef UART5_LOOPBACK
    if (h == &huart5)
        Loopback_ErrorIRQ();
#else
    if (h == &huart3)
        IMU_ErrorIRQ();
#ifdef MOTOR_POLL
    if (h == &huart5)
        MotorBus_ErrorIRQ();
#endif
#endif
}
