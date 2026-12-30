#include "led_config.h"
#if ENABLE_WS2812
#include "app_led.h"
#endif
/* 仅诊断模式通过 CDC 发送文本。 */

#include "app_status.h"
#if defined(MOTOR_POLL) && !defined(MOTOR_ZERO_ONLY)
#include "chassis.h"
#include "app_ros2.h"
#endif
#include "fault_diag.h"
#include "main.h"
#include "ux_api.h"
#include "ux_device_class_cdc_acm.h"

#include <stdio.h>
#include <string.h>

#define APP_STATUS_THREAD_NAME "Board Status"
#define APP_STATUS_THREAD_STACK_SIZE 2048U
#define APP_STATUS_THREAD_PRIO 15U
#define APP_STATUS_THREAD_PREEMPTION_THRESHOLD APP_STATUS_THREAD_PRIO

#define APP_STATUS_TX_THREAD_NAME "Board Status TX"
#define APP_STATUS_TX_THREAD_STACK_SIZE 4096U
#define APP_STATUS_TX_THREAD_PRIO 21U /* 优先级低于 USBX 类线程 */
#define APP_STATUS_TX_THREAD_PREEMPTION_THRESHOLD APP_STATUS_TX_THREAD_PRIO

#if ENABLE_WS2812
_Static_assert(TX_TIMER_TICKS_PER_SECOND == 1000U, "LED animation uses milliseconds");
#define APP_STATUS_TICK_TICKS 20U
#else
#define APP_STATUS_TICK_TICKS (TX_TIMER_TICKS_PER_SECOND / 10U)
#endif
#define APP_STATUS_LED_STEP_TICKS (TX_TIMER_TICKS_PER_SECOND / 4U) /* 每步 250 ms */
#define APP_STATUS_HEARTBEAT_TICKS TX_TIMER_TICKS_PER_SECOND       /* 心跳周期 1 s */
#define APP_STATUS_LED_STEP_COUNT 4U                               /* 红、绿、蓝、灭 */

/* RGB 灯低电平点亮。 */
#define APP_STATUS_LED_ON GPIO_PIN_RESET
#define APP_STATUS_LED_OFF GPIO_PIN_SET

static TX_THREAD app_status_thread;
#ifndef ROS2_CDC
static TX_THREAD app_status_tx_thread;
static UX_SLAVE_CLASS_CDC_ACM *volatile app_status_cdc_instance = UX_NULL;
#endif
static volatile UINT app_status_led_state = 0U;

#if !defined(MOTOR_POLL) || defined(MOTOR_ZERO_ONLY)
static const char *const app_status_led_names[APP_STATUS_LED_STEP_COUNT] = {"R", "G", "B", "OFF"};
#endif

static VOID app_status_thread_entry(ULONG thread_input);
#ifndef ROS2_CDC
static VOID app_status_tx_thread_entry(ULONG thread_input);
#endif
static VOID app_status_led_show(UINT step);

UINT App_Status_Init(VOID *memory_ptr)
{
    TX_BYTE_POOL *byte_pool = (TX_BYTE_POOL *)memory_ptr;
    UCHAR *stack_pointer;

    if (tx_byte_allocate(byte_pool, (VOID **)&stack_pointer, APP_STATUS_THREAD_STACK_SIZE,
                         TX_NO_WAIT) != TX_SUCCESS)
    {
        return TX_POOL_ERROR;
    }

    if (tx_thread_create(&app_status_thread, APP_STATUS_THREAD_NAME, app_status_thread_entry, 0,
                         stack_pointer, APP_STATUS_THREAD_STACK_SIZE, APP_STATUS_THREAD_PRIO,
                         APP_STATUS_THREAD_PREEMPTION_THRESHOLD, TX_NO_TIME_SLICE,
                         TX_AUTO_START) != TX_SUCCESS)
    {
        return TX_THREAD_ERROR;
    }

#ifdef ROS2_CDC
    return App_RosInit();
#else

    if (tx_byte_allocate(byte_pool, (VOID **)&stack_pointer, APP_STATUS_TX_THREAD_STACK_SIZE,
                         TX_NO_WAIT) != TX_SUCCESS)
    {
        return TX_POOL_ERROR;
    }

    if (tx_thread_create(&app_status_tx_thread, APP_STATUS_TX_THREAD_NAME,
                         app_status_tx_thread_entry, 0, stack_pointer,
                         APP_STATUS_TX_THREAD_STACK_SIZE, APP_STATUS_TX_THREAD_PRIO,
                         APP_STATUS_TX_THREAD_PREEMPTION_THRESHOLD, TX_NO_TIME_SLICE,
                         TX_AUTO_START) != TX_SUCCESS)
    {
        return TX_THREAD_ERROR;
    }

    return TX_SUCCESS;
#endif
}

VOID App_Status_CDC_Activate(VOID *cdc_acm_instance)
{
#ifdef ROS2_CDC
    App_RosConnect(cdc_acm_instance);
#else
    app_status_cdc_instance = (UX_SLAVE_CLASS_CDC_ACM *)cdc_acm_instance;
#endif
}

VOID App_Status_CDC_Deactivate(VOID)
{
#ifdef ROS2_CDC
    App_RosConnect(UX_NULL);
#else
    app_status_cdc_instance = UX_NULL;
#endif
}

static VOID app_status_thread_entry(ULONG thread_input)
{
    ULONG tick;
    UINT step;

    (VOID) thread_input;

#if ENABLE_WS2812
    WS2812_Init();
#endif
    for (;;)
    {
        tick = tx_time_get();
#if ENABLE_WS2812
        Led_Update(tick);
#endif
        step = (UINT)((tick / APP_STATUS_LED_STEP_TICKS) % APP_STATUS_LED_STEP_COUNT);
#if defined(MOTOR_POLL) && !defined(MOTOR_ZERO_ONLY)
        switch (chassis.state)
        {
            case BOOT_WAIT:
                step = (step & 1U) ? 3U : 0U;
                break;
            case CAL_LOW:
            case CAL_HIGH:
                step = (step & 1U) ? 0U : 2U;
                break;
            case READY:
                step = 1U;
                break;
            case STANDING:
            case SOFT_STOP:
                step = 2U;
                break;
            case FAULT:
                step = 0U;
                break;
        }
#endif
        app_status_led_show(step);
        app_status_led_state = step;
        ++diag_led_beats;

        tx_thread_sleep(APP_STATUS_TICK_TICKS);
    }
}

#ifndef ROS2_CDC
/* 主机未读取时，阻塞仅限于心跳发送线程。 */
static VOID app_status_tx_thread_entry(ULONG thread_input)
{
    UX_SLAVE_CLASS_CDC_ACM *instance;
    ULONG actual_length = 0U;
    ULONG second = 0U;
    ULONG length;
    char message[144];

    (VOID) thread_input;

    for (;;)
    {
        instance = app_status_cdc_instance;

        if (instance != UX_NULL)
        {
            (VOID) snprintf(message, sizeof(message), "[VentunoQ] heartbeat %lu s | LED=%s\r\n",
                            (unsigned long)second, app_status_led_names[app_status_led_state]);

            length = (ULONG)strlen(message);

            (VOID)
                ux_device_class_cdc_acm_write(instance, (UCHAR *)message, length, &actual_length);
        }

        second++;
        tx_thread_sleep(APP_STATUS_HEARTBEAT_TICKS);
    }
}

#endif

static VOID app_status_led_show(UINT step)
{
    HAL_GPIO_WritePin(LED1_R_GPIO_Port, LED1_R_Pin,
                      (step == 0U) ? APP_STATUS_LED_ON : APP_STATUS_LED_OFF);
    HAL_GPIO_WritePin(LED1_G_GPIO_Port, LED1_G_Pin,
                      (step == 1U) ? APP_STATUS_LED_ON : APP_STATUS_LED_OFF);
    HAL_GPIO_WritePin(LED1_B_GPIO_Port, LED1_B_Pin,
                      (step == 2U) ? APP_STATUS_LED_ON : APP_STATUS_LED_OFF);
}
