#include "led_config.h"
#if ENABLE_WS2812
#include "app_led.h"
#include <string.h>

_Static_assert(LED_BRIGHTNESS <= 255 && LED_BREATH_MS >= 2 && LED_BLINK_MS >= 2 && LED_FAST_MS >= 2,
               "Invalid LED settings");

typedef enum
{
    LED_WAIT, LED_CAL, LED_READY, LED_XBOX, LED_ROS, LED_HOLD, LED_LOWER, LED_FAULT, LED_STOP, LED_TEST
} Display;

/* 底盘只发布一个状态值，状态线程独立渲染。 */
#ifdef ROS2_CDC
static volatile Display current = LED_WAIT;
#else
static volatile Display current = LED_TEST;
#endif

void Led_Publish(const Chassis *c, ControlSource owner)
{
    Display next = LED_FAULT;
    switch (c->state)
    {
        case BOOT_WAIT: next = LED_WAIT; break;
        case CAL_LOW:
        case CAL_HIGH: next = LED_CAL; break;
        case READY: next = LED_READY; break;
        case STANDING:
            next = owner == CONTROL_ROS2 ? LED_ROS
                   : owner == CONTROL_XBOX && c->pad_online ? LED_XBOX : LED_HOLD;
            break;
        case SOFT_STOP: next = LED_LOWER; break;
        case FAULT:
            if (c->fault == PAD_STOP || (c->fault == STOP_REQUEST && !c->start_aborted))
                next = LED_STOP;
            break;
    }
    current = next;
}

/* 平滑呼吸，低谷保留微光。 */
static unsigned breathe(uint32_t ms)
{
    unsigned t = ms % LED_BREATH_MS;
    if (t > LED_BREATH_MS / 2U)
        t = LED_BREATH_MS - t;
    unsigned x = t * 256U / (LED_BREATH_MS / 2U);
    return 16U + ((239U * ((x * x * (768U - 2U * x)) >> 16)) >> 8);
}

static LedRgb color(unsigned rgb, unsigned level)
{
    unsigned k = (LED_BRIGHTNESS * level + 127U) / 255U;
    return (LedRgb){((rgb >> 16) * k + 127U) / 255U,
                    (((rgb >> 8) & 255U) * k + 127U) / 255U,
                    ((rgb & 255U) * k + 127U) / 255U};
}

void Led_Update(uint32_t ms)
{
    static Display previous = LED_TEST;
    static uint32_t since, sent_ms;
    static LedRgb sent[WS2812_COUNT];
    static bool valid;
    const unsigned green = 0x00ff00, blue = 0x0000ff, red = 0xff0000;
    const unsigned yellow = 0xffd000, orange = 0xff4500, purple = 0xb000ff;
    Display mode = current;
    if (mode != previous)
    {
        previous = mode;
        since = ms;
    }
    uint32_t age = ms - since;
    bool on = age % LED_BLINK_MS < LED_BLINK_MS / 2U;
    LedRgb edge, middle;
    switch (mode)
    {
        case LED_WAIT: edge = middle = color(yellow, breathe(age)); break;
        case LED_CAL: edge = middle = color(orange, on ? 255 : 0); break;
        case LED_READY: edge = middle = color(green, breathe(age)); break;
        case LED_XBOX:
        case LED_ROS:
            edge = color(mode == LED_XBOX ? blue : purple, 255);
            middle = color(green, 255);
            break;
        case LED_HOLD:
            edge = color(yellow, on ? 255 : 0);
            middle = color(blue, 255);
            break;
        case LED_LOWER: edge = middle = color(orange, breathe(age)); break;
        case LED_STOP: edge = middle = color(red, 255); break;
        case LED_TEST: edge = middle = color(blue, breathe(age)); break;
        default: edge = middle = color(red, age % LED_FAST_MS < LED_FAST_MS / 2U ? 255 : 0); break;
    }
    LedRgb frame[WS2812_COUNT] = {edge, edge, middle, middle, middle, middle, edge, edge};
    /* 常亮时每秒补发一次，便于灯板单独掉电后恢复。 */
    if (!WS2812_NeedsRetry() && valid && ms - sent_ms < 1000U && !memcmp(sent, frame, sizeof frame))
        return;
    if (WS2812_Send(frame))
    {
        memcpy(sent, frame, sizeof frame);
        sent_ms = ms;
        valid = true;
    }
}
#endif
