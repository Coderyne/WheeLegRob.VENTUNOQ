#include "chassis.h"
#include "safety_config.h"
#include "robot_config.h"
#include <math.h>
#include <string.h>

/* 旧手柄标定表的右后关节排在右前之前。 */
static const unsigned hip[] = HIP_INDICES;
static const float sign[] = HIP_SIGNS;
static const float stop_angle[] = HIP_STOP_RAD;
static const float push[] = HIP_HOME_PUSH;

/* 两次提示音共 400 ms，另留调度余量。 */
bool Chassis_HomeSoon(const Chassis *c, uint32_t now)
{
    const uint32_t lead = HOME_WARNING_US;
    return c->state == BOOT_WAIT && now - c->boot >= HOME_DELAY_US - lead &&
           now - c->quiet >= HOME_QUIET_US - lead && now - c->boot < HOME_TIMEOUT_US - lead;
}

void Chassis_Init(Chassis *c, uint32_t now)
{
    *c = (Chassis){.boot = now, .last = now, .quiet = now};
    for (unsigned i = 0; i < UT_COUNT; ++i)
        c->observed[i] = now - SAMPLE_MAX_AGE_US;
}

static bool recoverable_link(const Chassis *c)
{
    /* 仅丢帧和看门狗超时可自动恢复，驱动器报错需保留。 */
    return c->fault == MOTOR_LINK && (c->last_block / 10 == 1 || c->last_block / 10 == 3);
}

static bool auto_recoverable(const Chassis *c)
{
    return c->fault == TILT || recoverable_link(c) || c->start_aborted;
}

static float body_tilt(const INS_t *imu)
{
    return fmaxf(fabsf(imu->Pitch), fabsf(imu->Roll));
}

void Chassis_Fail(Chassis *c, RobotFault reason, uint8_t id)
{
    if (c->state != FAULT ||
        (auto_recoverable(c) && (reason == STOP_REQUEST || reason == PAD_STOP)))
    {
        c->recovery_rounds = 0;
        c->start_aborted = false;
        c->fault = reason;
        c->fault_id = id;
    }
    c->state = FAULT;
    c->preview_valid = false;
    memset(c->torque, 0, sizeof c->torque);
}

/* CH12 明细的十位表示检查项，个位表示电机 ID。 */
uint8_t Chassis_MotorIssue(const UT_Feedback *m, bool received, uint8_t id)
{
    if (!received)
        return 10 + id;
    if (m->error)
        return 20 + id;
    if (m->timeout)
        return 30 + id;
    if (m->mode != 1)
        return 40 + id;
    if (m->temperature >= MOTOR_TEMP_LIMIT_C)
        return 50 + id;
    return 0;
}

void Chassis_MotorFail(Chassis *c, uint8_t issue)
{
    if (!issue || !Chassis_ClosedLoop(c->state))
        return;
    /* 接收和控制步骤检查同一轮，丢帧只在控制步骤中累计。 */
    if (issue >= 11 && issue <= 10 + UT_COUNT &&
        c->missed_rounds[issue - 11] + 1U < LINK_LOSS_ROUNDS)
        return;
    c->last_block = issue;
    Chassis_Fail(c, MOTOR_LINK, issue % 10);
}

int Chassis_Status(const Chassis *c)
{
    if (c->state == BOOT_WAIT)
        return -(int)c->last_block;
    if (c->state != FAULT)
        return c->state;
    unsigned detail =
        (c->fault == START_TIMEOUT || c->fault == MOTOR_LINK) ? c->last_block : c->fault_id;
    return 100 * c->fault + detail;
}

static float hip_angle(const Chassis *c, unsigned j, int32_t encoder)
{
    return sign[j] * (encoder * UT_COUNT_RAD - c->zero[j]);
}

/* 使用本轮反馈，避免显示上一轮的关节角。 */
void Chassis_VofaPositions(const Chassis *c, const UT_Feedback m[UT_COUNT],
                           float positions[UT_COUNT])
{
    for (unsigned i = 0; i < UT_COUNT; ++i)
        positions[i] = (float)m[i].encoder;
    const float degrees_per_rad = 180.0f / 3.14159265358979323846f;
    for (unsigned j = 0; j < 4; ++j)
    {
        unsigned i = hip[j];
        float rad = c->calibrated ? hip_angle(c, j, m[i].encoder) : m[i].encoder * UT_COUNT_RAD;
        positions[i] = rad * degrees_per_rad;
    }
}

static bool imu_ok(const INS_t *imu, uint32_t now)
{
    if (!imu->ins_flag || now - imu->timestamp_us > DM_IMU_MAX_AGE_US || !isfinite(imu->Pitch) ||
        !isfinite(imu->Roll) || !isfinite(imu->YawTotalAngle))
        return false;
    for (unsigned i = 0; i < 3; ++i)
        if (!isfinite(imu->Gyro[i]) || !isfinite(imu->MotionAccel_b[i]) ||
            !isfinite(imu->MotionAccel_n[i]))
            return false;
    return true;
}

static bool start_posture_ok(const INS_t *imu)
{
    return fabsf(imu->Pitch) <= START_PITCH_RAD && fabsf(imu->Roll) < START_ROLL_RAD;
}

static bool stop_recovered(Chassis *c, const INS_t *imu, const UT_Feedback *m, uint8_t valid,
                           uint32_t now, RobotRequest request)
{
    bool safe = request == NO_REQUEST && !Control_Overdue(now - c->last) && imu_ok(imu, now) &&
                start_posture_ok(imu);
    c->last = now;
    for (unsigned i = 0; safe && i < UT_COUNT; ++i)
        safe = !Chassis_MotorIssue(m + i, valid & (1U << i), i + 1) &&
               fabsf(m[i].speed_q8 * UT_SPEED_RAD) <= STATIONARY_LIMIT_RAD_S;
    for (unsigned j = 0; safe && j < 4; ++j)
        safe = fabsf(hip_angle(c, j, m[hip[j]].encoder)) <= HIP_LIMIT_RAD;

    /* 任一检查失败都要重新累计静止时间。 */
    if (!safe)
        c->quiet = now;
    return safe && now - c->quiet >= STOP_RECOVERY_US;
}

/* 取顶推末段反馈计算零偏，无需等待回落。 */
static void home(Chassis *c, const UT_Feedback *m, uint8_t valid, uint32_t now)
{
    uint32_t age = now - c->since;
    /* 当前反馈对应上一轮指令。 */
    bool high_reply = c->state == CAL_HIGH;
    c->state = age < HOME_LOW_US ? CAL_LOW : CAL_HIGH;
    float magnitude = age < HOME_LOW_US ? HOME_LOW_NM : HOME_HIGH_NM;
    /* 从一个控制周期起算，避免首帧力矩量化为零。 */
    if (age < HOME_RAMP_US)
        magnitude *= fmaxf(1000000.0f / BALANCE_HZ, (float)age) / HOME_RAMP_US;
    for (unsigned j = 0; j < 4; ++j)
    {
        unsigned i = hip[j];
        c->torque[i] = push[j] * magnitude;
        if (high_reply && (valid & (1U << i)))
        {
            c->limit_valid |= 1U << j;
            c->limit_encoder[j] = m[i].encoder;
        }
    }
    if (age < HOME_TOTAL_US)
        return;
    /* 各髋关节独立保留高力矩阶段的最后有效值。 */
    for (unsigned j = 0; j < 4; ++j)
    {
        unsigned i = hip[j];
        if (!(c->limit_valid & (1U << j)))
        {
            Chassis_Fail(c, NO_ENCODER, i + 1);
            return;
        }
    }
    for (unsigned j = 0; j < 4; ++j)
    {
        c->zero[j] = c->limit_encoder[j] * UT_COUNT_RAD - sign[j] * stop_angle[j];
        c->angle[j] = stop_angle[j];
    }
    memset(c->torque, 0, sizeof c->torque);
    c->calibrated = 1;
    c->since = now;
    c->state = READY;
}

void Chassis_Step(Chassis *c, const INS_t *imu, const UT_Feedback m[UT_COUNT], uint8_t valid,
                  uint32_t now, RobotRequest request)
{
    /* 每轮先清零，提前返回时不沿用上轮力矩。 */
    memset(c->torque, 0, sizeof c->torque);
    if (c->state == FAULT)
    {
        if (!c->calibrated)
            return;
        if (auto_recoverable(c) && (request == PAD_STOP_REQUEST || request == ESTOP_REQUEST))
        {
            Chassis_Fail(c, request == PAD_STOP_REQUEST ? PAD_STOP : STOP_REQUEST, 0);
            return;
        }
        if (c->start_aborted)
        {
            if (!stop_recovered(c, imu, m, valid, now, request))
                return;
            c->start_aborted = false;
            c->stand_block = 5;
        }
        else if (c->fault == TILT)
        {
            if (!imu_ok(imu, now) || imu->timestamp_us == c->tilt_stamp ||
                body_tilt(imu) > TILT_LIMIT_RAD)
                return;
        }
        else if (recoverable_link(c))
        {
            for (unsigned i = 0; i < UT_COUNT; ++i)
            {
                if (Chassis_MotorIssue(m + i, valid & (1U << i), i + 1))
                {
                    c->recovery_rounds = 0;
                    return;
                }
            }
            if (++c->recovery_rounds < LINK_RECOVERY_ROUNDS)
                return;
        }
        else if (request != UNLOCK_REQUEST || c->fault != PAD_STOP)
            return;
        /* 恢复时丢弃起立请求，保持零力矩。 */
        c->state = READY;
        c->fault = NONE;
        c->fault_id = c->last_block = c->recovery_rounds = 0;
        c->tilt_frames = 0;
        memset(c->missed_rounds, 0, sizeof c->missed_rounds);
        c->since = c->last = now;
        return;
    }
    if (request == PAD_STOP_REQUEST)
    {
        Chassis_Fail(c, PAD_STOP, 0);
        return;
    }
    if (request == ESTOP_REQUEST)
    {
        Chassis_Fail(c, STOP_REQUEST, 0);
        return;
    }
    uint32_t elapsed = now - c->last;
    c->last = now;
    if (c->state == BOOT_WAIT)
    {
        uint8_t block = 0;
        for (unsigned i = 0; i < UT_COUNT; ++i)
        {
            if (valid & (1U << i))
            {
                c->observed[i] = now;
                if (!block && fabsf(m[i].speed_q8 * UT_SPEED_RAD) > STATIONARY_LIMIT_RAD_S)
                    block = 61 + i;
            }
            if (!block && now - c->observed[i] >= SAMPLE_MAX_AGE_US)
                block = 11 + i;
        }
        if (block)
        {
            c->quiet = now;
            c->last_block = block;
        }
        if (now - c->boot >= HOME_TIMEOUT_US)
        {
            Chassis_Fail(c, START_TIMEOUT, c->last_block % 10);
            return;
        }
        if (now - c->quiet < HOME_QUIET_US)
            return;
        c->last_block = 0;
        if (now - c->boot < HOME_DELAY_US)
            return;
        c->state = CAL_LOW;
        c->limit_valid = 0;
        c->since = now;
    }
    if (Chassis_Homing(c->state))
    {
        if (request == LOWER_REQUEST)
        {
            Chassis_Fail(c, STOP_REQUEST, 0);
            return;
        }
        home(c, m, valid, now);
        return;
    }
    if (Chassis_ClosedLoop(c->state) && Control_Overdue(elapsed))
    {
        Chassis_Fail(c, DEADLINE, 0);
        return;
    }
    /* 限制最小时间步长，避免微分项放大。 */
    float dt = fmaxf(BALANCE_MIN_DT_S, elapsed * 1e-6f);
    for (unsigned i = 0; i < UT_COUNT; ++i)
    {
        uint8_t issue = Chassis_MotorIssue(m + i, valid & (1U << i), i + 1);
        if (issue)
        {
            if (!Chassis_ClosedLoop(c->state))
            {
                c->preview_valid = false;
                c->stand_block = 300U + issue;
                return;
            }
            Chassis_MotorFail(c, issue);
            if (c->state == FAULT)
                return;
            /* 丢帧时沿用最近一次校验通过的反馈。 */
            ++c->missed_rounds[i];
        }
        else
        {
            c->missed_rounds[i] = 0;
        }
    }
    if (!imu_ok(imu, now))
    {
        c->stand_block = 400;
        c->preview_valid = false;
        if (Chassis_ClosedLoop(c->state))
            Chassis_Fail(c, IMU_LINK, 0);
        return;
    }
    float tilt = body_tilt(imu);
    for (unsigned j = 0; j < 4; ++j)
    {
        unsigned i = hip[j];
        c->angle[j] = hip_angle(c, j, m[i].encoder);
        if (fabsf(c->angle[j]) > HIP_LIMIT_RAD)
        {
            c->stand_block = 901U + i;
            c->preview_valid = false;
            if (Chassis_ClosedLoop(c->state))
                Chassis_Fail(c, JOINT_RANGE, i + 1);
            return;
        }
    }
    float wl = m[2].speed_q8 * UT_SPEED_RAD, wr = m[5].speed_q8 * UT_SPEED_RAD;
    if (c->state == READY)
    {
        if (!c->preview_valid)
            Balance_Reset(&c->balance, imu->YawTotalAngle);
        c->preview_valid =
            Balance_Step(&c->balance, imu, c->angle, wl, wr, dt, 0, false, c->preview);
        /* 上报本轮实际阻止起立的原因。 */
        if (now - c->since < READY_DELAY_US)
            c->stand_block = 5;
        else if (!start_posture_ok(imu))
            c->stand_block = 7;
        else if (Control_Overdue(elapsed))
            c->stand_block = 600;
        else if (!c->preview_valid)
            c->stand_block = 1000;
        else
            c->stand_block = 0;
        if (request != STAND_REQUEST || c->stand_block)
            return;
        c->preview_valid = false;
        Balance_Reset(&c->balance, imu->YawTotalAngle);
        c->state = STANDING;
        c->since = now;
    }
    /* 同一份 IMU 数据只计一次倾斜。 */
    if (tilt <= TILT_LIMIT_RAD)
    {
        c->tilt_frames = 0;
    }
    else if (!c->tilt_frames || imu->timestamp_us != c->tilt_stamp)
    {
        c->tilt_stamp = imu->timestamp_us;
        if (++c->tilt_frames >= TILT_TRIP_FRAMES)
        {
            Chassis_Fail(c, TILT, 0);
            return;
        }
    }
    if (request == LOWER_REQUEST && c->state == STANDING)
    {
        if (now - c->since < STAND_RAMP_US)
        {
            Chassis_Fail(c, STOP_REQUEST, 0);
            c->start_aborted = true;
            c->quiet = now;
            return;
        }
        c->balance.velocity_set = c->balance.roll_set = 0;
        c->balance.position_set = c->balance.position;
        c->balance.heading = imu->YawTotalAngle;
        c->state = SOFT_STOP;
        c->since = c->settled = now;
    }
    Balance *b = &c->balance;
    bool stopping = c->state == SOFT_STOP;
    /* 起立渐增结束后恢复虚拟腿倾角保护，软停始终检查。 */
    bool check_theta = stopping || now - c->since >= STAND_RAMP_US;
    if (!Balance_Step(b, imu, c->angle, wl, wr, dt, stopping ? LOWER_HEIGHT_M : 0, check_theta,
                      c->torque))
    {
        Chassis_Fail(c, GEOMETRY, 0);
        return;
    }
    if (stopping)
    {
        if (fabsf(b->leg[0].length - LOWER_HEIGHT_M) > LOWER_LENGTH_TOLERANCE_M ||
            fabsf(b->leg[1].length - LOWER_HEIGHT_M) > LOWER_LENGTH_TOLERANCE_M ||
            b->height > LOWER_HEIGHT_M + 0.0001f)
            c->settled = now;
        /* 即使未降到目标高度，超时后也结束下降。 */
        if (now - c->settled >= LOWER_SETTLE_US || now - c->since >= LOWER_TIMEOUT_US)
        {
            c->state = READY;
            c->since = now;
            memset(c->torque, 0, sizeof c->torque);
            return;
        }
    }
    float ramp = stopping ? 1 : fminf(1, (now - c->since) / (float)STAND_RAMP_US);
    for (unsigned i = 0; i < UT_COUNT; ++i)
    {
        float cap = UT_TorqueLimit(i + 1) * ramp;
        c->torque[i] = fmaxf(-cap, fminf(cap, c->torque[i]));
    }
}
