/**
 * @file    power_control.c
 * @brief   HKUST ENTERPRIZE RM2024 功率控制算法（轮腿机器人双轮专用精简版）
 */

#include "power_control.h"
#include <math.h>
#include <stddef.h>

static inline float pc_clamp(float x, float lo, float hi)
{
    if (x < lo)
    {
        return lo;
    }
    if (x > hi)
    {
        return hi;
    }
    return x;
}

static inline float pc_motor_power(const PowerCtrl_TypeDef *ctrl, float tau, float omega)
{
    return tau * omega
           + ctrl->k1 * fabsf(omega)
           + ctrl->k2 * tau * tau
           + 0.5f * ctrl->k3;
}

void PowerCtrl_Init(PowerCtrl_TypeDef *ctrl)
{
    if (ctrl == NULL)
    {
        return;
    }

    *ctrl = (PowerCtrl_TypeDef){.telemetry_tag = 0x50435706U};
    /* powerctrl_v2 前 150 s，固定 k3，按 |P| >= 5 W 的反馈样本
     * 对 P - sum(tau*omega) - k3 做 Huber 拟合，作为在线 RLS 先验。 */
    ctrl->k1 = 0.30f;
    ctrl->k2 = 2.80f;
    ctrl->k3 = 1.5f;
    ctrl->rls_lambda = 0.9999f;
    ctrl->default_limit_w = 80.0f;
    ctrl->min_limit_w = 15.0f;
    ctrl->buffer_target_j = 40.0f;
    ctrl->buffer_kp = 15.0f;
    ctrl->min_rls_power_w = 5.0f;

    ctrl->max_power_w = ctrl->default_limit_w;
    ctrl->torque_scale = 1.0f;
    ctrl->est_power_raw_w = 0.0f;
    ctrl->est_power_out_w = 0.0f;
    ctrl->limited = false;

    /* 协方差矩阵 P 初值：按 x0(|omega|~50) 与 x1(tau^2~2) 的量纲缩放。 */
    ctrl->rls_P[0] = 1.0e-5f;
    ctrl->rls_P[1] = 0.0f;
    ctrl->rls_P[2] = 0.0f;
    ctrl->rls_P[3] = 1.0e-3f;
}

void PowerCtrl_Observe(PowerCtrl_TypeDef *ctrl, const float tau[2], const float omega[2],
                       float measured_power_w, bool wheels_only)
{
    if (!ctrl || !tau || !omega || !isfinite(measured_power_w))
        return;
    const float estimate = pc_motor_power(ctrl, tau[0], omega[0])
                         + pc_motor_power(ctrl, tau[1], omega[1]);
    if (!isfinite(estimate))
        return;
    ctrl->feedback_power_w = estimate;
    ++ctrl->observations;
    if (wheels_only)
        PowerCtrl_UpdateRLS(ctrl, tau, omega, measured_power_w);
}

void PowerCtrl_UpdateRLS(PowerCtrl_TypeDef *ctrl,
                         const float wheel_torque_nm[POWER_CTRL_WHEEL_NUM],
                         const float wheel_omega_rad_s[POWER_CTRL_WHEEL_NUM],
                         float measured_power_w)
{
    if (ctrl == NULL || wheel_torque_nm == NULL || wheel_omega_rad_s == NULL)
    {
        return;
    }
    if (!isfinite(measured_power_w) || fabsf(measured_power_w) < ctrl->min_rls_power_w)
    {
        return;
    }
    for (uint32_t i = 0U; i < POWER_CTRL_WHEEL_NUM; ++i)
    {
        if (!isfinite(wheel_torque_nm[i]) || !isfinite(wheel_omega_rad_s[i]))
        {
            return;
        }
    }

    const float x0 = fabsf(wheel_omega_rad_s[0]) + fabsf(wheel_omega_rad_s[1]);
    const float x1 = wheel_torque_nm[0] * wheel_torque_nm[0]
                     + wheel_torque_nm[1] * wheel_torque_nm[1];
    const float p_mech = wheel_torque_nm[0] * wheel_omega_rad_s[0]
                         + wheel_torque_nm[1] * wheel_omega_rad_s[1];

    /* 仅在有足够激励时更新，避免静止阶段协方差膨胀。 */
    if (x0 < 0.5f && x1 < 0.05f)
    {
        return;
    }

    const float y = measured_power_w - p_mech - ctrl->k3;
    const float y_hat = ctrl->k1 * x0 + ctrl->k2 * x1;
    const float err = y - y_hat;

    const float p00 = ctrl->rls_P[0];
    const float p01 = ctrl->rls_P[1];
    const float p10 = ctrl->rls_P[2];
    const float p11 = ctrl->rls_P[3];

    /* g = P * x */
    const float g0 = p00 * x0 + p01 * x1;
    const float g1 = p10 * x0 + p11 * x1;

    const float lambda = pc_clamp(ctrl->rls_lambda, 0.90f, 1.0f);
    const float denom = lambda + x0 * g0 + x1 * g1;
    if (!isfinite(denom) || denom <= 1.0e-9f)
    {
        return;
    }

    /* K = g / (lambda + x^T P x) */
    const float k0 = g0 / denom;
    const float k1 = g1 / denom;

    /* 拒绝非有限数据，限制单帧离群值的影响。 */
    if (!isfinite(err) || !isfinite(k0) || !isfinite(k1))
        return;
    const float innovation = pc_clamp(err, -10.0f, 10.0f);
    /* w = w + K * err，保持物理参数非负且有界。 */
    ctrl->k1 = pc_clamp(ctrl->k1 + k0 * innovation, 1.0e-5f, 10.0f);
    ctrl->k2 = pc_clamp(ctrl->k2 + k1 * innovation, 1.0e-5f, 20.0f);

    /* P = (P - K * g^T) / lambda */
    const float inv_lam = 1.0f / lambda;
    ctrl->rls_P[0] = (p00 - k0 * g0) * inv_lam;
    ctrl->rls_P[1] = (p01 - k0 * g1) * inv_lam;
    ctrl->rls_P[2] = ctrl->rls_P[1];
    ctrl->rls_P[3] = (p11 - k1 * g1) * inv_lam;
    /* 长时间单一激励时限制未观测方向协方差，等比缩放保持对称性。 */
    const float ratio = fmaxf(ctrl->rls_P[0] / 1.0e-4f, ctrl->rls_P[3] / 0.01f);
    if (ratio > 1.0f)
    {
        for (uint32_t i = 0; i < 4; ++i)
            ctrl->rls_P[i] /= ratio;
    }
    ctrl->rls_error_w = err;
    ++ctrl->rls_updates;
}

float PowerCtrl_CruiseLimit(const PowerCtrl_TypeDef *ctrl, float radius_m)
{
    if (!ctrl || !isfinite(radius_m) || radius_m <= 0.0f)
        return 0.0f;

    /* v3 直行匀速单轮约 0.48 Nm，规划按 0.65 Nm 留出加速余量。
     * 两轮同速时 P = 2*(tau+k1)*v/R + 2*k2*tau^2 + k3。
     * 只给速度指令分配 80% 预算，其余留给策略纠姿和转向。 */
    const float tau = 0.65f;
    const float available = 0.80f * ctrl->max_power_w - ctrl->k3 - 2.0f * ctrl->k2 * tau * tau;
    const float slope = 2.0f * (tau + ctrl->k1);
    if (!isfinite(available) || !isfinite(slope) || available <= 0.0f || slope <= 0.0f)
        return 0.0f;
    return radius_m * available / slope;
}

float PowerCtrl_ShapeVx(PowerCtrl_Follow *state, const PowerCtrl_FollowInput *in, float dt)
{
    if (!state)
        return 0.0f;
    if (!in || !isfinite(in->request_mps) || !isfinite(in->speed_mps) ||
        !isfinite(in->gravity_x) || !isfinite(in->pitch_rate) ||
        !isfinite(in->yaw_request) || !isfinite(in->yaw_rate) ||
        !isfinite(in->load) || !isfinite(in->limit_mps) || in->limit_mps < 0.0f ||
        !isfinite(in->cut_loss) || !isfinite(dt) || dt <= 0.0f)
    {
        *state = (PowerCtrl_Follow){0};
        return 0.0f;
    }

    const float request = in->request_mps;
    const float speed = in->speed_mps;
    const float load = in->load;
    state->request_mps = request;
    state->yaw_request_rad_s = in->yaw_request;
    const float previous = state->vx_mps;

    const float fast = pc_clamp((fmaxf(fabsf(previous), fabsf(speed)) - 0.8f) / 0.6f, 0.0f, 1.0f);

    /* v5 的限幅集中在高速快速入弯。原始转向请求立即用于下方纵向规划，
     * 只放缓转向幅值的增长。低速、收杆和换向撤销原方向不延迟。 */
    const float yaw = in->yaw_request;
    const float old_yaw = state->yaw_cmd_rad_s * yaw > 0.0f ? fabsf(state->yaw_cmd_rad_s) : 0.0f;
    const float stress = pc_clamp((load - 0.65f) / 0.35f, 0.0f, 1.0f);
    const float yaw_accel = 10.0f - 3.0f * stress;
    const float yaw_step = fminf(fabsf(yaw), old_yaw + yaw_accel * dt);
    state->yaw_cmd_rad_s = copysignf(fabsf(yaw) - fast * (fabsf(yaw) - yaw_step), yaw);

    /* v4 轮速差 / 偏航角速度中位数约 0.45 m。用等效半轮距估算外轮
     * 增速。入弯取请求与反馈中较大者，出弯慢释放，换向过零时不抢加速。 */
    const float turn_rate = fmaxf(fabsf(in->yaw_request), fabsf(in->yaw_rate));
    const float reserve = 0.22f * turn_rate;
    state->turn_reserve_mps = fminf(0.45f * in->limit_mps,
        fmaxf(reserve, state->turn_reserve_mps - 0.55f * dt));
    state->plan_limit_mps = in->limit_mps - state->turn_reserve_mps;

    /* FLU 低头为正。姿态保护只禁止加速，持续过载时仍能平滑减负。 */
    const float direction = copysignf(1.0f, speed);
    const bool pitching = fabsf(speed) >= 1.0f && load >= 0.75f &&
        (direction * in->gravity_x > 0.0872f || direction * in->pitch_rate > 0.175f);
    state->hold_s = pitching ? 0.30f : fmaxf(0.0f, state->hold_s - dt);

    if (request == 0.0f || previous * request < 0.0f)
    {
        state->overload_s = 0.0f;
        state->vx_mps = 0.0f;
        return 0.0f;
    }

    /* 高速且外轮速度已超出直行预算时，提前停止提速。
     * 仅靠转向请求会漏掉摇杆回中后仍在偏航的情况。 */
    const float outer_speed = fabsf(speed) + 0.22f * fabsf(in->yaw_rate);
    const float excess = pc_clamp((outer_speed - in->limit_mps) / 0.30f, 0.0f, 1.0f);
    /* 高速入弯时，外轮尚未超速也要给转向留功率。小幅航向修正不触发；
     * 与外轮超速取较大值，避免叠加退让。 */
    const float turn = pc_clamp((turn_rate - 0.5f) / 1.5f, 0.0f, 1.0f);
    const float stop_load = 0.88f - fast * (0.10f + 0.10f * fmaxf(excess, turn));
    const bool hold = state->hold_s > 0.0f && request * speed > 0.0f;
    /* 仅对持续负载退让，偶发力矩尖峰不改变原目标。已经出现显著削减时
     * 缩短等待，退出后用独立的负载死区避免立即反复加减速。 */
    const bool clipped = in->cut_loss >= 0.10f;
    const bool overloaded = load > stop_load + 0.08f || clipped;
    state->overload_s = overloaded ? fminf(0.10f, state->overload_s + dt) : 0.0f;
    const bool retreat = state->overload_s >= (clipped ? 0.06f : 0.10f) - 1.0e-6f;
    float target = fabsf(previous);
    if (retreat)
    {
        const float decel = 0.6f + 0.3f * pc_clamp(in->cut_loss / 0.30f, 0.0f, 1.0f);
        /* 高速纠姿时轮速可能明显高于车身速度。持续饱和不能把同向
         * 速度指令一路推到零。只约束自动退让，绝不追着轮速抬高目标。
         * 实际轮速下降后退让下界随之下降，松杆和主动减速仍优先。 */
        const float along = copysignf(1.0f, request) * speed;
        const float floor_mps = fminf(0.75f * state->plan_limit_mps, fmaxf(0.0f, along - 0.35f));
        target = fmaxf(fminf(target, floor_mps), target - decel * dt);
    }
    else if (target > state->plan_limit_mps)
    {
        /* 要求的转速领先实测时，先给外轮让出加速余量。 */
        const float turn_in = pc_clamp(fabsf(in->yaw_request - in->yaw_rate) / 2.0f, 0.0f, 1.0f);
        target = fmaxf(state->plan_limit_mps, target - (0.6f + 0.3f * fast * turn_in) * dt);
    }
    else if (!hold && in->cut_loss < 0.03f)
    {
        const float accel = (1.2f - 0.8f * fast) *
                            pc_clamp((stop_load - load) / 0.20f, 0.0f, 1.0f);
        target = fminf(state->plan_limit_mps, target + accel * dt);
    }
    state->vx_mps = copysignf(fminf(fabsf(request), target), request);
    return state->vx_mps;
}

float PowerCtrl_ShapeSpin(PowerCtrl_Spin *state, float request_rad_s, float translation_mps,
                          float load, float cut_loss, float dt)
{
    if (!state)
        return 0.0f;
    if (!isfinite(request_rad_s) || !isfinite(translation_mps) || !isfinite(load) ||
        !isfinite(cut_loss) || !isfinite(dt) || dt <= 0.0f || request_rad_s == 0.0f)
    {
        *state = (PowerCtrl_Spin){0};
        return 0.0f;
    }

    /* 在训练的旋转区间内从低速进入。配置为负转速时同样按幅值调节。 */
    const float ceiling = fabsf(request_rad_s);
    const float floor_rate = fminf(3.5f, ceiling);
    if (state->yaw_rad_s * request_rad_s <= 0.0f)
    {
        *state = (PowerCtrl_Spin){.yaw_rad_s = copysignf(floor_rate, request_rad_s),
                                  .translation_scale = 1.0f};
    }
    float rate = pc_clamp(fabsf(state->yaw_rad_s), floor_rate, ceiling);
    const bool overloaded = load > 0.93f || cut_loss > 0.06f;
    const bool clear = load < 0.85f && cut_loss < 0.02f;
    state->overload_s = overloaded ? fminf(0.25f, state->overload_s + dt) : 0.0f;
    /* 小陀螺负载会随旋转周期起伏。短时进入死区只回退计时，过载立即清零。 */
    if (overloaded)
        state->clear_s = 0.0f;
    else
        state->clear_s = pc_clamp(state->clear_s + (clear ? dt : -dt), 0.0f, 0.20f);

    /* 满幅平移时先预留约 0.55 m/s 的外轮速度（按 0.22 m 等效半轮距
     * 折合 2.5 rad/s）。功率有余量时仍允许达到用户设置的上限。
     * 按斜率接近预算，避免拨杆时直接截断旋转指令。 */
    const float motion = pc_clamp(translation_mps / 1.5f, 0.0f, 1.0f);
    const float pressure = pc_clamp((load - 0.65f) / 0.20f, 0.0f, 1.0f);
    const float cruise_rate = fmaxf(floor_rate, ceiling - 2.5f * motion * pressure);

    /* 先降转速。持续受限且已经达到训练下限才缩减平移，不改变平移方向。 */
    if (state->overload_s >= 0.06f - 1e-6f)
    {
        if (rate > floor_rate)
        {
            const float decel = 2.0f + 3.0f * pc_clamp(cut_loss / 0.30f, 0.0f, 1.0f);
            rate = fmaxf(floor_rate, rate - decel * dt);
        }
        else if (translation_mps > 0.0f && state->overload_s >= 0.25f)
            state->translation_scale = fmaxf(0.0f, state->translation_scale - 0.6f * dt);
    }
    else if (rate > cruise_rate)
        rate = fmaxf(cruise_rate, rate - 2.0f * dt);
    else if (state->clear_s >= 0.20f - 1e-6f)
    {
        if (state->translation_scale < 1.0f)
            state->translation_scale = fminf(1.0f, state->translation_scale + 0.4f * dt);
        else
            rate = fminf(cruise_rate, rate + 2.0f * dt);
    }
    state->yaw_rad_s = copysignf(rate, request_rad_s);
    return state->yaw_rad_s;
}

void PowerCtrl_StepSpinExit(PowerCtrl_SpinExit *exit_state, float measured_rad_s, float dt)
{
    if (!exit_state)
        return;

    /* 只在原旋转方向上退让，绝不重新加速或反转。 */
    const float prev = exit_state->yaw_rad_s;
    if (!isfinite(prev) || !isfinite(measured_rad_s) || !isfinite(dt) || dt <= 0.0f ||
        prev * measured_rad_s <= 0.0f || fabsf(measured_rad_s) <= 0.25f ||
        exit_state->elapsed_s + dt >= 0.80f)
    {
        *exit_state = (PowerCtrl_SpinExit){0};
        return;
    }

    exit_state->elapsed_s += dt;
    const float measured = fabsf(measured_rad_s);
    const float next = fminf(fabsf(prev) - 14.0f * dt, measured - 0.25f);
    /* 旋转训练区间下限为 3.5 rad/s。转速降到交接区，或 0.5 s
     * 仍未跟上时，单向切入普通策略，继续平滑撤掉剩余转向请求。 */
    if (exit_state->gyro_tail && measured > 3.8f && exit_state->elapsed_s < 0.50f)
        exit_state->yaw_rad_s = copysignf(fmaxf(3.5f, next), prev);
    else
    {
        exit_state->gyro_tail = false;
        exit_state->yaw_rad_s = copysignf(pc_clamp(next, 0.0f, 3.14f), prev);
        if (exit_state->yaw_rad_s == 0.0f)
            *exit_state = (PowerCtrl_SpinExit){0};
    }
}

void PowerCtrl_Limit(PowerCtrl_TypeDef *ctrl,
                     float wheel_torque_nm[POWER_CTRL_WHEEL_NUM],
                     const float wheel_omega_rad_s[POWER_CTRL_WHEEL_NUM],
                     float referee_limit_w,
                     float buffer_energy_j)
{
    if (ctrl == NULL || wheel_torque_nm == NULL || wheel_omega_rad_s == NULL)
    {
        return;
    }

    for (uint32_t i = 0U; i < POWER_CTRL_WHEEL_NUM; ++i)
    {
        if (!isfinite(wheel_torque_nm[i]) || !isfinite(wheel_omega_rad_s[i]))
        {
            wheel_torque_nm[0] = 0.0f;
            wheel_torque_nm[1] = 0.0f;
            ctrl->torque_scale = 0.0f;
            ctrl->est_power_raw_w = NAN;
            ctrl->est_power_out_w = NAN;
            ctrl->budget_unreachable = true;
            ctrl->limited = true;
            return;
        }
    }

    /* 1. 缓冲能量开方误差环动态计算当前允许最大功率。 */
    float max_power = (referee_limit_w > 0.0f && isfinite(referee_limit_w))
                          ? referee_limit_w
                          : ctrl->default_limit_w;
    if (isfinite(buffer_energy_j) && buffer_energy_j >= 0.0f)
    {
        const float err_sqrt = sqrtf(buffer_energy_j) - sqrtf(ctrl->buffer_target_j);
        max_power += ctrl->buffer_kp * err_sqrt;
    }
    if (max_power < ctrl->min_limit_w)
    {
        max_power = ctrl->min_limit_w;
    }
    ctrl->max_power_w = max_power;

    /* 对正做功轮统一缩放，保留制动轮。速度损耗和待机损耗不随力矩缩放。
     * P(s) = fixed + linear*s + quadratic*s^2, 0 <= s <= 1. */
    float fixed = ctrl->k3;
    float linear = 0.0f;
    float quadratic = 0.0f;
    bool drive[POWER_CTRL_WHEEL_NUM];
    for (uint32_t i = 0; i < POWER_CTRL_WHEEL_NUM; ++i)
    {
        const float tau = wheel_torque_nm[i];
        ctrl->requested_nm[i] = tau;
        const float mech = tau * wheel_omega_rad_s[i];
        const float copper = ctrl->k2 * tau * tau;
        fixed += ctrl->k1 * fabsf(wheel_omega_rad_s[i]);
        drive[i] = mech >= 0.0f;
        if (drive[i])
        {
            linear += mech;
            quadratic += copper;
        }
        else
        {
            fixed += mech + copper;
        }
    }
    ctrl->est_power_raw_w = fixed + linear + quadratic;
    ctrl->limited = ctrl->est_power_raw_w > max_power && linear + quadratic > 0.0f;
    ctrl->budget_unreachable = fixed > max_power;
    ctrl->torque_scale = 1.0f;
    ++ctrl->cycle_count;
    if (!ctrl->limited)
    {
        ctrl->est_power_out_w = ctrl->est_power_raw_w;
        return;
    }

    ++ctrl->limit_count;
    const float budget = max_power - fixed;
    /* 有理化正根，避免小铜损系数下两近似数相减。 */
    ctrl->torque_scale = budget <= 0.0f ? 0.0f :
        pc_clamp(2.0f * budget / (linear + sqrtf(linear * linear + 4.0f * quadratic * budget)),
                 0.0f, 1.0f);
    for (uint32_t i = 0; i < POWER_CTRL_WHEEL_NUM; ++i)
    {
        if (drive[i])
            wheel_torque_nm[i] *= ctrl->torque_scale;
    }
    ctrl->est_power_out_w = pc_motor_power(ctrl, wheel_torque_nm[0], wheel_omega_rad_s[0])
                          + pc_motor_power(ctrl, wheel_torque_nm[1], wheel_omega_rad_s[1]);
}
