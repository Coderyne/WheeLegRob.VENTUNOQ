/* 对照 H723 原版 VMC，兼容头文件由测试脚本生成。 */
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "VMC_calc.h"
#include "balance.c"
#include "legacy_gain.h"

int main(void)
{
    for (unsigned k = 0; k < 40; ++k)
    {
        INS_t imu = {
            .Pitch = 0.03f, .Gyro = {0, 0.15f, 0}
        };
        vmc_leg_t ref = {0};
        VMC_init(&ref);
        float a = 0.57f + 0.045f * k, d = -a + 0.08f;
        ref.phi1 = pi / 2 + a;
        ref.phi4 = pi / 2 + d;
        Leg l = {0};
        VMC_calc_1_right(&ref, &imu, 0.003f);
        assert(geometry(&l, a, d, -imu.Pitch, -imu.Gyro[1], 0.003f, true));
        assert(fabsf(ref.L0 - l.length) < 1e-5f && fabsf(ref.theta - l.theta) < 1e-5f);
        float state[] = {ref.theta, ref.d_theta, 0.03f, 0.2f, -imu.Pitch, -imu.Gyro[1]};
        float torque[2] = {0};
        for (unsigned j = 0; j < 12; ++j)
            torque[j / 6] += LQR_K_calc(Poly_Coefficient[j], ref.L0) * state[j % 6];
        assert(fabsf(lqr(0, l.length, state) - torque[0]) < 1e-4f);
        assert(fabsf(lqr(6, l.length, state) - torque[1]) < 1e-4f);
        ref.F0 = 18;
        ref.Tp = torque[1];
        VMC_calc_2(&ref);
        assert(fabsf(l.j11 * 18 + l.j12 * torque[1] - ref.torque_set[0]) < 1e-4f);
        assert(fabsf(l.j21 * 18 + l.j22 * torque[1] - ref.torque_set[1]) < 1e-4f);
    }
    puts("PASS: 40 H723 geometry, LQR and Jacobian comparisons (host libm)");
}
