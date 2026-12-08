
/** @file Components/Controller/Inc/Trajectory_Limiter.h
 *  @brief 轨迹限制器的纯 C 接口，无动态内存和平台依赖。
 */
#ifndef CONTROLLER_TRAJECTORY_LIMITER_H
#define CONTROLLER_TRAJECTORY_LIMITER_H

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {


#endif

#define TRAJECTORY_LIMITER_DEFAULT_TOLERANCE 1e-6f

/** 先调用 Init；每个实例独立保存状态。所有接口要求 limiter 非空。
 *  通过 SetTarget/ResetAt/SetMaxVel/SetMaxAccel 修改配置，勿直接修改状态。
 */
typedef struct
{
    float max_vel;
    float max_accel;
    float current_pos;
    float target_pos;
    float current_vel;
} TrajectoryLimiter_Typedef;

/** 初始化到位置 0、速度 0。非正数或非有限的限制值替换为 1e-6f。
 *  max_vel 单位为位置/秒，max_accel 单位为位置/秒²。
 */
void TrajectoryLimiter_Init(TrajectoryLimiter_Typedef* limiter, float max_vel, float max_accel);

/** 设置目标；NaN/Inf 返回 false，保留原状态。 */
bool TrajectoryLimiter_SetTarget(TrajectoryLimiter_Typedef* limiter, float target);

/** 重置当前位置和目标到 position，速度归零；NaN/Inf 返回 false，保留原状态。 */
bool TrajectoryLimiter_ResetAt(TrajectoryLimiter_Typedef* limiter, float position);

/** 更新并返回当前位置；dt 单位为秒，非有限值或小于 1e-6f 时保留原状态。
 *  沿用原 C++ 算法：临近目标时优先刹车/吸附到目标，可能超过加速度限制。
 */
float TrajectoryLimiter_Update(TrajectoryLimiter_Typedef* limiter, float dt);

/** 只比较位置误差（严格小于 tolerance），不判断速度。无效容差返回 false。
 *  C 无默认参数，可传 TRAJECTORY_LIMITER_DEFAULT_TOLERANCE。
 */
bool TrajectoryLimiter_IsAtTarget(const TrajectoryLimiter_Typedef* limiter, float tolerance);

void TrajectoryLimiter_SetMaxVel(TrajectoryLimiter_Typedef* limiter, float max_vel);
void TrajectoryLimiter_SetMaxAccel(TrajectoryLimiter_Typedef* limiter, float max_accel);
float TrajectoryLimiter_CurrentPosition(const TrajectoryLimiter_Typedef* limiter);
float TrajectoryLimiter_CurrentVelocity(const TrajectoryLimiter_Typedef* limiter);
float TrajectoryLimiter_TargetPosition(const TrajectoryLimiter_Typedef* limiter);
float TrajectoryLimiter_MaxVel(const TrajectoryLimiter_Typedef* limiter);
float TrajectoryLimiter_MaxAccel(const TrajectoryLimiter_Typedef* limiter);

#ifdef __cplusplus
}
#endif

#endif  // CONTROLLER_TRAJECTORY_LIMITER_H
