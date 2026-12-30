#include "balance.h"
#include "balance_gains.h"
#include "robot_config.h"
#include <math.h>

#define HALF_PI 1.57079632679f
#define NOMINAL_DT 0.003f

static float limit(float x, float max)
{
    return x > max ? max : (x < -max ? -max : x);
}

void Balance_Reset(Balance *b, float yaw)
{
    *b = (Balance){.heading = yaw, .p00 = 1, .p11 = 1};
}

void Balance_SetSpeed(Balance *b, float speed, float dt)
{
    b->velocity_set = limit(speed, Balance_SpeedLimit(b->height));
    b->position_set += b->velocity_set * dt;
}

/* 五连杆输入顺序为左腿后、前，右腿前、后。 */
static bool geometry(Leg *l, float a, float d, float pitch, float gyro, float dt, bool first)
{
    const float upper = LEG_UPPER_M, lower = LEG_LOWER_M, base = LEG_BASE_M;
    a += HALF_PI;
    d += HALF_PI;
    float x = upper * cosf(a), y = upper * sinf(a);
    float dx = base + upper * cosf(d) - x, dy = upper * sinf(d) - y;
    float r2 = dx * dx + dy * dy;
    float disc = r2 * (4 * lower * lower - r2);
    if (!(disc > 1e-8f))
        return false;
    float p2 = 2 * atan2f(2 * lower * dy + sqrtf(disc), 2 * lower * dx + r2);
    float cx = lower * cosf(p2), cy = lower * sinf(p2);
    float p3 = atan2f(cy - dy, cx - dx);
    x += cx - base / 2;
    y += cy;
    float len = sqrtf(x * x + y * y), phi = atan2f(y, x);
    float det = sinf(p3 - p2);
    if (!(len > 0.10f && len < 0.365f && fabsf(det) > 0.025f && y > 0))
        return false;
    float u = upper * sinf(a - p2) / det, v = upper * sinf(p3 - d) / det;
    l->j11 = u * sinf(phi - p3);
    l->j12 = u * cosf(phi - p3) / len;
    l->j21 = v * sinf(phi - p2);
    l->j22 = v * cosf(phi - p2) / len;
    l->dalpha = first ? 0 : (l->phi - phi) / dt;
    float rate = l->dalpha - gyro, speed = first ? 0 : (len - l->length) / dt;
    l->ddlength = first ? 0 : (speed - l->dlength) / dt;
    l->ddtheta = first ? 0 : (rate - l->dtheta) / dt;
    l->dlength = speed;
    l->dtheta = rate;
    l->theta = HALF_PI - pitch - phi;
    l->phi = phi;
    l->length = len;
    return isfinite(l->theta);
}

static float body_speed(const Leg *l, float wheel, float gyro)
{
    return (-wheel - gyro + l->dalpha) * 0.077f + l->length * l->dtheta * cosf(l->theta) +
           l->dlength * sinf(l->theta);
}

/* 二状态卡尔曼滤波，F = [1 dt; 0 1]，H = Q = I，R = 200I。 */
static void observe(Balance *b, float vel, float acc, float dt)
{
    float a = b->p00 + dt * (2 * b->p01 + dt * b->p11) + 1;
    float c = b->p01 + dt * b->p11, d = b->p11 + 1;
    float det = (a + 200) * (d + 200) - c * c;
    float k00 = (a * (d + 200) - c * c) / det, k01 = 200 * c / det,
          k11 = (d * (a + 200) - c * c) / det;
    b->p00 = 200 * k00;
    b->p01 = 200 * k01;
    b->p11 = 200 * k11;
    float pred = b->velocity + dt * b->accel;
    float dv = vel - pred, da = acc - b->accel;
    b->velocity = pred + k00 * dv + k01 * da;
    b->accel += k01 * dv + k11 * da;
    b->position += dt * limit(b->velocity, 2);
}

static float lqr(unsigned row, float len, const float state[6])
{
    float torque = 0;
    for (unsigned i = 0; i < 6; ++i)
    {
        const float *k = gain[row + i];
        torque += (((k[0] * len + k[1]) * len + k[2]) * len + k[3]) * state[i];
    }
    return torque;
}

static bool lifted(Leg *l, float az, unsigned sample)
{
    float s = sinf(l->theta), c = cosf(l->theta);
    l->support[sample % 4] = l->force * c + l->moment * s / l->length +
                             0.6f * (az - l->ddlength * c + 2 * l->dlength * l->dtheta * s +
                                     l->length * (l->ddtheta * s + l->dtheta * l->dtheta * c));
    float sum = 0;
    for (unsigned i = 0; i < 4; ++i)
        sum += l->support[i];
    return sum < 3.0f * (sample < 3 ? sample + 1 : 4);
}

bool Balance_Step(Balance *b, const INS_t *imu, const float angles[4], float wl, float wr, float dt,
                  float target_height, bool check_theta, float torque[UT_COUNT])
{
    bool first = b->samples == 0;
    Leg *left = &b->leg[0], *right = &b->leg[1];
    float gyro = imu->Gyro[1], pitch = imu->Pitch;
    if (!(dt >= BALANCE_MIN_DT_S && dt <= CONTROL_TIMEOUT_US * 1e-6f) ||
        !geometry(left, angles[1], angles[0], pitch, gyro, dt, first) ||
        !geometry(right, angles[2], angles[3], -pitch, -gyro, dt, first))
        return false;
    if (check_theta && (fabsf(left->theta) >= 1.3f || fabsf(right->theta) >= 1.3f))
        return false;
    if (first)
    {
        b->height =
            fmaxf(STAND_INITIAL_MIN_M, fminf(HEIGHT_MAX_M, fmaxf(left->length, right->length)));
    }
    if (target_height > 0)
        b->height += limit(target_height - b->height, LOWER_RATE_M_S * dt);
    float v = (body_speed(right, wr, -gyro) - body_speed(left, wl, gyro)) * 0.5f;
    observe(b, v, -imu->MotionAccel_b[0], dt);
    float split = left->theta + right->theta;
    float coupling = limit(10 * split + (first ? 0 : (split - b->split) * NOMINAL_DT / dt), 15);
    b->split = split;
    b->yaw_rate += 0.2f * (imu->Gyro[2] - b->yaw_rate);
    float yaw = b->heading - imu->YawTotalAngle;
    float turn = (fabsf(yaw) < 0.015f && fabsf(b->yaw_rate) < 0.08f)
                     ? 0
                     : limit(2 * yaw - 0.45f * b->yaw_rate, 2);
    float roll = limit(30 * (b->roll_set + imu->Roll) - 1.2f * imu->Gyro[0], 200);
    float speed = limit(b->velocity, 2);
    bool both = true;
    for (unsigned i = 0; i < 2; ++i)
    {
        Leg *l = &b->leg[i];
        float side = i ? -1 : 1;
        float state[6] = {l->theta,
                          l->dtheta,
                          side * (b->position_set - b->position),
                          side * (0.7f * b->velocity_set - speed),
                          side * pitch,
                          side * gyro};
        float friction = 0.28f * limit(side * speed / 0.005f, 1) + 0.4f * side * speed;
        l->wheel = lqr(0, l->length, state) - turn + friction;
        l->moment = lqr(6, l->length, state) + coupling;
        float err = b->height - l->length;
        l->integral = limit(l->integral + err * dt / NOMINAL_DT, 25);
        float diff = first ? 0 : (err - l->error) * NOMINAL_DT / dt;
        l->error = err;
        l->force = 18 / cosf(l->theta) + limit(600 * err + l->integral + 8000 * diff, 800);
        l->lifted = lifted(l, imu->MotionAccel_n[2], b->samples);
        if (!l->lifted)
            both = false;
    }
    b->airborne = both && target_height == 0;
    if (b->airborne)
        b->position = b->position_set = 0;
    for (unsigned i = 0; i < 2; ++i)
    {
        Leg *l = &b->leg[i];
        if (b->airborne)
        {
            float state[6] = {l->theta, l->dtheta, 0, 0, 0, 0};
            l->wheel = 0;
            l->moment = lqr(6, l->length, state) + coupling;
        }
        else
            l->force += i ? roll : -roll;
        l->force = limit(l->force, 100);
        /* 用雅可比矩阵将腿部虚拟力和力矩映射到关节。 */
        float t1 = l->j11 * l->force + l->j12 * l->moment;
        float t4 = l->j21 * l->force + l->j22 * l->moment;
        torque[3 * i] = -(i ? t1 : t4);
        torque[3 * i + 1] = i ? t4 : t1;
        torque[3 * i + 2] = l->wheel;
    }
    ++b->samples;
    for (unsigned i = 0; i < UT_COUNT; ++i)
        if (!isfinite(torque[i]))
            return false;
    return isfinite(b->velocity) && isfinite(b->accel);
}
