
/**
 * @file  Components/Controller/Src/Trajectory_Limiter.c
 * @brief 轨迹限制器
 */

#include "trajectory_limiter.h"
#include "Config.h"
#include <math.h>

// 速度 加速度限幅
static float Clamp(float value, float min_value, float max_value)
{
    if (value < min_value)
    {
        return min_value;
    }

    if (value > max_value)
    {
        return max_value;
    }
    return value;
}

// 无效时设置为极小的正数，防止除零。
static float ValidateLimit(float value)
{
    return isfinite(value) && value > 0.0f ? value : 1e-6f;
}

void TrajectoryLimiter_Init(TrajectoryLimiter_Typedef* limiter, float max_vel, float max_accel)
{
    limiter->max_vel = ValidateLimit(max_vel);
    limiter->max_accel = ValidateLimit(max_accel);
    limiter->current_pos = 0.0f;
    limiter->target_pos = 0.0f;
    limiter->current_vel = 0.0f;
}

// 检查目标值是否有效
bool TrajectoryLimiter_SetTarget(TrajectoryLimiter_Typedef* limiter, float target)
{
    if (!isfinite(target))
    {
        return false;
    }
    limiter->target_pos = target;
    return true;
}

// 检查位置值是否有效
bool TrajectoryLimiter_ResetAt(TrajectoryLimiter_Typedef* limiter, float position)
{
    if (!isfinite(position))
    {
        return false;
    }
    limiter->current_pos = position;
    limiter->target_pos = position;
    limiter->current_vel = 0.0f;
    return true;
}

// 安全检查 dt 必须为正数且不能太小
float TrajectoryLimiter_Update(TrajectoryLimiter_Typedef* limiter, float dt)
{
    if (dt < 1e-6f || !isfinite(dt))
    {
        return limiter->current_pos;  // dt 无效，保持当前位置不变。
    }

    const float position_error = limiter->target_pos - limiter->current_pos;
    // 死区处理：如果位置误差很小且速度也很小，直接到达目标。
    if (fabsf(position_error) < 1e-4f && fabsf(limiter->current_vel) < 1e-4f)
    {
        limiter->current_pos = limiter->target_pos;
        limiter->current_vel = 0.0f;
        return limiter->current_pos;
    }

    // 计算为了在 dt 时间内到达目标位置所需的参考速度
    float reference_vel = SafeDiv(position_error, dt);
    // 计算达到参考速度所需的加速度
    float reference_accel = SafeDiv(reference_vel - limiter->current_vel, dt);

    // 检查参考速度和参考加速度是否超出限制
    if (fabsf(reference_vel) > limiter->max_vel || fabsf(reference_accel) > limiter->max_accel)
    {
        // 先限制速度
        reference_vel = Clamp(reference_vel, -limiter->max_vel, limiter->max_vel);
        // 重新计算加速度
        reference_accel = SafeDiv(reference_vel - limiter->current_vel, dt);
        // 再限制加速度
        const float limited_accel = Clamp(reference_accel, -limiter->max_accel, limiter->max_accel);
        // 计算实际能达到的速度
        float next_vel = limiter->current_vel + limited_accel * dt;

        // 计算按当前速度刹车需要的距离
        const float braking_distance = SafeDiv(next_vel * next_vel, 2.0f * limiter->max_accel);
        const bool moving_towards_target = (next_vel * position_error) > 0.0f;
        if (moving_towards_target && fabsf(braking_distance) > fabsf(position_error))
        {
            // 需要减速以避免冲过目标
            const float sign = position_error > 0.0f ? 1.0f : -1.0f;
            // 安全地计算刹车速度，确保平方根内的值非负
            const float sqrt_arg = 2.0f * limiter->max_accel * fabsf(position_error);
            next_vel = sign * sqrtf(fmaxf(0.0f, sqrt_arg));
        }

        // 更新位置
        const float position_delta = next_vel * dt;
        // 使用容差进行浮点数比较
        if (fabsf(position_delta) > fabsf(position_error) + 1e-6f)
        {
            limiter->current_pos = limiter->target_pos;
            limiter->current_vel = 0.0f;
        }
        else
        {
            limiter->current_pos += position_delta;
            limiter->current_vel = next_vel;
        }
    }
    else
    {
        // 参考轨迹在限制范围内 直接跟随
        limiter->current_pos = limiter->target_pos;
        limiter->current_vel = reference_vel;
    }

    // 最终安全检查 确保输出值有效
    if (!isfinite(limiter->current_pos))
    {
        limiter->current_pos = limiter->target_pos;  // 如果计算结果无效，直接使用目标位置。
        limiter->current_vel = 0.0f;
    }
    return limiter->current_pos;
}

//判断当前位置是否足够接近目标位置
bool TrajectoryLimiter_IsAtTarget(const TrajectoryLimiter_Typedef* limiter, float tolerance)
{
    return isfinite(tolerance) && tolerance > 0.0f &&
        fabsf(limiter->target_pos - limiter->current_pos) < tolerance;
}

// 设置最大速度，单位为位置单位/秒；非正数或 NaN/Inf 替换为 1e-6f
void TrajectoryLimiter_SetMaxVel(TrajectoryLimiter_Typedef* limiter, float max_vel)
{
    limiter->max_vel = ValidateLimit(max_vel);
}

// 设置最大加速度，单位为位置单位/秒²；非正数或 NaN/Inf 替换为 1e-6f
void TrajectoryLimiter_SetMaxAccel(TrajectoryLimiter_Typedef* limiter, float max_accel)
{
    limiter->max_accel = ValidateLimit(max_accel);
}

// 获取轨迹计算的当前位置，不是传感器测得的实际位置；只读取状态。
float TrajectoryLimiter_CurrentPosition(const TrajectoryLimiter_Typedef* limiter)
{
    return limiter->current_pos;
}

// 获取轨迹计算的当前速度，单位为位置单位/秒；只读取状态。
float TrajectoryLimiter_CurrentVelocity(const TrajectoryLimiter_Typedef* limiter)
{
    return limiter->current_vel;
}

// 获取当前设定的目标位置，单位与当前位置相同；只读取状态。
float TrajectoryLimiter_TargetPosition(const TrajectoryLimiter_Typedef* limiter)
{
    return limiter->target_pos;
}

// 获取配置的最大速度限制（正数），单位为位置单位/秒；只读取状态。
float TrajectoryLimiter_MaxVel(const TrajectoryLimiter_Typedef* limiter)
{
    return limiter->max_vel;
}

// 获取配置的最大加速度限制（正数），单位为位置单位/秒²；只读取状态。
float TrajectoryLimiter_MaxAccel(const TrajectoryLimiter_Typedef* limiter)
{
    return limiter->max_accel;
}
