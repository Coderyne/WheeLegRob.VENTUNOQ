#include "app_led.h"
#include "led_config.h"
#include "ws2812_encode.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define check(x) do { if (!(x)) { fprintf(stderr, "LED line %d: %s\n", __LINE__, #x); exit(1); } } while (0)

static LedRgb out[8];
static unsigned sends;
static bool busy, retry;

bool WS2812_NeedsRetry(void)
{
    return retry;
}

bool WS2812_Send(const LedRgb pixels[8])
{
    if (busy)
        return false;
    memcpy(out, pixels, sizeof out);
    ++sends;
    return true;
}

static void zones(unsigned edge, unsigned middle)
{
    for (unsigned i = 0; i < 8; ++i)
    {
        unsigned rgb = (out[i].r << 16) | (out[i].g << 8) | out[i].b;
        unsigned expected = i < 2 || i >= 6 ? edge : middle;
        for (unsigned shift = 0; shift < 24; shift += 8)
        {
            unsigned channel = (expected >> shift) & 255U;
            check(((rgb >> shift) & 255U) == (channel * LED_BRIGHTNESS + 127U) / 255U);
        }
    }
}

int main(void)
{
    LedRgb pixels[8] = {{0x80, 0x01, 0x40}, [7] = {0, 0, 1}};
    uint16_t pwm[WS2812_SLOTS];
    WS2812_Encode(pixels, pwm);
    for (unsigned i = 0; i < 192; ++i)
        check(pwm[i] == ((i == 7 || i == 8 || i == 17 || i == 191) ? 160 : 80));
    check(!pwm[192] && !pwm[193]);

    Chassis c = {.state = BOOT_WAIT};
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(UINT32_MAX - 999U);
    check(out[0].r && out[0].r < LED_BRIGHTNESS);
    Led_Update(0);
    zones(0xffd000, 0xffd000);
    c.state = CAL_LOW;
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(20);
    zones(0xff4500, 0xff4500);
    c.state = CAL_HIGH;
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(280);
    zones(0, 0);
    c.state = READY;
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(300);
    Led_Update(1300);
    zones(0x00ff00, 0x00ff00);
    c.state = STANDING;
    c.pad_online = true;
    Led_Publish(&c, CONTROL_XBOX);
    Led_Update(1320);
    zones(0x0000ff, 0x00ff00);
    unsigned before = sends;
    Led_Update(1340);
    check(sends == before);
    retry = true;
    Led_Update(1340);
    check(sends == before + 1);
    retry = false;
    Led_Update(2340);
    check(sends == before + 2);
    c.pad_online = false;
    Led_Publish(&c, CONTROL_XBOX);
    Led_Update(2340);
    zones(0xffd000, 0x0000ff);
    Led_Update(2600);
    zones(0, 0x0000ff);
    Led_Publish(&c, CONTROL_ROS2);
    busy = true;
    Led_Update(2620);
    zones(0, 0x0000ff);
    busy = false;
    Led_Update(2640);
    zones(0xb000ff, 0x00ff00);
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(2660);
    zones(0xffd000, 0x0000ff);
    c.state = SOFT_STOP;
    Led_Publish(&c, CONTROL_ROS2);
    Led_Update(2680);
    Led_Update(3680);
    zones(0xff4500, 0xff4500);
    c.state = FAULT;
    c.fault = MOTOR_LINK;
    Led_Publish(&c, CONTROL_ROS2);
    Led_Update(3700);
    zones(0xff0000, 0xff0000);
    Led_Update(3820);
    zones(0, 0);
    c.fault = PAD_STOP;
    Led_Publish(&c, CONTROL_XBOX);
    Led_Update(3840);
    Led_Update(3960);
    zones(0xff0000, 0xff0000);
    c.fault = STOP_REQUEST;
    Led_Publish(&c, CONTROL_NONE);
    Led_Update(4200);
    zones(0xff0000, 0xff0000);
    puts("PASS: WS2812 GRB pulses, zones, tick wrap, blink, breath, disconnect, retry and stops");
}
