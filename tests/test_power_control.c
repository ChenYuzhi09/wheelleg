#include <stdlib.h>
#include <assert.h>
#include <math.h>
#include <stdio.h>
#include "power_control.h"

int main(void)
{
    PowerCtrl_Follow drive = {0};
    PowerCtrl_FollowInput in = {.request_mps = 2, .load = 0.4f, .limit_mps = 2.5f};
    for (int i = 0; i < 160; ++i)
    {
        in.speed_mps = drive.vx_mps;
        const float next = PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(next >= in.speed_mps && next - in.speed_mps < 0.02401f);
    }
    assert(drive.vx_mps == 2.0f);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        /* Isolate turn anticipation below the outer-wheel speed ceiling. */
        drive = (PowerCtrl_Follow){.vx_mps = sign * 1.4f};
        in = (PowerCtrl_FollowInput){.request_mps = sign*2, .speed_mps = sign*1.4f,
            .limit_mps = 2.0f, .load = 0.72f, .yaw_request = sign*2};
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == sign*1.4f);
        in.yaw_request = 0;
        in.yaw_rate = -sign*2;
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == sign*1.4f);
        in.yaw_rate = 0.4f;
        assert(fabsf(PowerCtrl_ShapeVx(&drive, &in, 0.02f)) > 1.4f);

        drive = (PowerCtrl_Follow){.vx_mps = sign * 1.5f};
        in = (PowerCtrl_FollowInput){.request_mps = sign*2, .speed_mps = sign*1.6f,
            .load = 1.2f, .limit_mps = 1.6f, .pitch_rate = sign*0.3f, .cut_loss = 0.3f};
        for (int j = 0; j < 2; ++j)
            assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == sign*1.5f);
        assert(fabsf(PowerCtrl_ShapeVx(&drive, &in, 0.02f)) < 1.5f && drive.hold_s > 0);
        for (int j = 0; j < 150; ++j)
            PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(fabsf(drive.vx_mps - sign*1.2f) < 1e-5f);
        in.request_mps = sign*0.2f;
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == in.request_mps);
        in.request_mps = -sign;
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == 0);
        in.request_mps = 0;
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == 0);

        drive = (PowerCtrl_Follow){.vx_mps = sign * 1.5f};
        in = (PowerCtrl_FollowInput){.request_mps = sign*2, .speed_mps = sign*1.5f,
            .limit_mps = 1.62f, .load = 0.4f, .yaw_request = sign*2};
        PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(fabsf(drive.yaw_cmd_rad_s - sign*0.2f) < 1e-5f);
        for (int j = 1; j < 50; ++j)
            PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(fabsf(drive.vx_mps - sign*1.18f) < 1e-5f);
        assert(drive.yaw_cmd_rad_s == sign*2);
        in.yaw_request = 0;
        in.yaw_rate = -sign*2;
        PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(fabsf(drive.vx_mps - sign*1.18f) < 1e-5f);
        assert(drive.yaw_cmd_rad_s == 0);
        in.yaw_rate = 0;
        PowerCtrl_ShapeVx(&drive, &in, 0.02f);
        assert(fabsf(drive.vx_mps) > 1.18f && fabsf(drive.vx_mps) < 1.192f);
    }
    drive = (PowerCtrl_Follow){.vx_mps = 1.5f};
    in = (PowerCtrl_FollowInput){.request_mps = 2, .speed_mps = 1.5f, .load = 1, .limit_mps = 1.6f};
    for (int i = 0; i < 4; ++i)
        assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == 1.5f);
    assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) < 1.5f);
    in.yaw_rate = NAN;
    assert(PowerCtrl_ShapeVx(&drive, &in, 0.02f) == 0);
    for (int sign = -1; sign <= 1; sign += 2)
    {
        PowerCtrl_Spin spin = {0};
        const float target = sign * 9.0f;
        assert(PowerCtrl_ShapeSpin(&spin, target, 1, 0.5f, 0, 0.02f) == sign*3.5f);
        for (int j = 0; j < 170; ++j)
            PowerCtrl_ShapeSpin(&spin, target, 1, 0.5f, 0, 0.02f);
        assert(spin.yaw_rad_s == target && spin.translation_scale == 1);
        for (int j = 0; j < 2; ++j)
            assert(PowerCtrl_ShapeSpin(&spin, target, 0, 1.2f, 0.3f, 0.02f) == target);
        for (int j = 0; j < 120; ++j)
        {
            const float mag = sign * PowerCtrl_ShapeSpin(&spin, target, 1, 1.2f, 0.3f, 0.02f);
            assert(mag >= 3.5f && mag < 9.0f);
            assert(mag == 3.5f || spin.translation_scale == 1.0f);
        }
        assert(spin.translation_scale < 0.5f);
        for (int j = 0; j < 320; ++j)
            PowerCtrl_ShapeSpin(&spin, target, 1, 0.6f, 0, 0.02f);
        assert(spin.yaw_rad_s == target && spin.translation_scale == 1);
        for (int j = 0; j < 80; ++j)
            PowerCtrl_ShapeSpin(&spin, target, 1.5f, 0.9f, 0, 0.02f);
        assert(fabsf(spin.yaw_rad_s - sign*6.5f) < 1e-4f);
        assert(PowerCtrl_ShapeSpin(&spin, 0, 0, 0, 0, 0.02f) == 0);

        PowerCtrl_SpinExit exit_state = {.yaw_rad_s = target, .gyro_tail = true};
        for (int j = 0; j < 40; ++j)
        {
            const float old = sign * exit_state.yaw_rad_s;
            const bool was_spin = exit_state.gyro_tail;
            PowerCtrl_StepSpinExit(&exit_state, sign*10.0f, 0.02f);
            const float mag = sign * exit_state.yaw_rad_s;
            assert(mag >= 0 && mag <= old);
            assert(!exit_state.gyro_tail || (was_spin && mag >= 3.5f));
            if (!exit_state.gyro_tail) assert(mag <= 3.1416f);
        }
        assert(exit_state.yaw_rad_s == 0 && !exit_state.gyro_tail);
        exit_state = (PowerCtrl_SpinExit){.yaw_rad_s = target, .gyro_tail = true};
        PowerCtrl_StepSpinExit(&exit_state, -sign, 0.02f);
        assert(exit_state.yaw_rad_s == 0 && !exit_state.gyro_tail);
    }
    PowerCtrl_TypeDef c;
    PowerCtrl_Init(&c);
    assert(c.k1 == 0.30f && c.k2 == 2.80f && c.k3 == 1.5f);
    float t[] = {0, 0}, w[] = {0, 0};
    PowerCtrl_Limit(&c, t, w, 50, 60);
    const float cap = PowerCtrl_CruiseLimit(&c, 0.058f);
    assert(cap > 1.61f && cap < 1.64f);
    assert(c.torque_scale == 1 && c.limit_count == 0 && c.cycle_count == 1);
    PowerCtrl_UpdateRLS(&c, t, w, 9);
    PowerCtrl_UpdateRLS(&c, t, w, NAN);
    assert(c.rls_updates == 0);
    t[0] = 1; w[0] = 10;
    PowerCtrl_Observe(&c, t, w, 15, false);
    assert(c.observations == 1 && c.rls_updates == 0);
    assert(fabsf(c.feedback_power_w - 17.3f) < 0.0001f);
    PowerCtrl_Observe(&c, t, w, NAN, true);
    assert(c.observations == 1 && c.rls_updates == 0);
    PowerCtrl_Observe(&c, t, w, 2, true);
    assert(c.observations == 2 && c.rls_updates == 0);
    for (int i = 0; i < 4000; ++i)
    {
        t[0] = t[1] = (i % 2) ? 2 : 0.5f;
        w[0] = w[1] = (i % 2) ? 5 : 30;
        float measured = 2 * (t[0]*w[0] + 0.18f*w[0] + 1.6f*t[0]*t[0]) + c.k3;
        PowerCtrl_Observe(&c, t, w, measured, true);
    }
    printf("updates=%lu k1=%.5f k2=%.5f\n", (unsigned long)c.rls_updates, c.k1, c.k2);
    assert(c.rls_updates == 4000 && fabsf(c.k1 - 0.18f) < 0.002f && fabsf(c.k2 - 1.6f) < 0.01f);
    PowerCtrl_Init(&c);
    for (int a = -3; a <= 3; ++a)
    for (int b = -3; b <= 3; ++b)
    for (int x = -80; x <= 80; x += 5)
    for (int y = -80; y <= 80; y += 5)
    {
        t[0] = a; t[1] = b; w[0] = x; w[1] = y;
        PowerCtrl_Limit(&c, t, w, 15, -1);
        assert(t[0]*a >= 0 && t[1]*b >= 0 && fabsf(t[0]) <= abs(a) && fabsf(t[1]) <= abs(b));
        if (a*x < 0) assert(t[0] == a);
        if (b*y < 0) assert(t[1] == b);
        if (!c.budget_unreachable) assert(c.est_power_out_w <= 15.0001f);
        if (c.est_power_raw_w <= 15) assert(t[0] == a && t[1] == b);
        if (c.limited && !c.budget_unreachable) assert(fabsf(c.est_power_out_w - 15) < 0.0001f);
    }
    puts("power control OK");
}
