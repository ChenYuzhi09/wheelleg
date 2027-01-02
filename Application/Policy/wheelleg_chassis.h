#ifndef WHEELLEG_CHASSIS_H
#define WHEELLEG_CHASSIS_H

#include <math.h>
#include <stdbool.h>
#include "model_constants.h"

/* Nominal model contract; aliases keep the firmware-facing names unchanged. */
#define ACTION_DIM RM_ACTION_DIM
#define WHEEL_RADIUS_M RM_WHEEL_RADIUS_M
#define HIP_POSITION_SCALE RM_HIP_POSITION_SCALE
#define HIP_KP RM_HIP_KP
#define HIP_KD RM_HIP_KD
#define WHEEL_VELOCITY_SCALE RM_WHEEL_VELOCITY_SCALE
#define WHEEL_VELOCITY_GAIN RM_WHEEL_VELOCITY_GAIN
#define WHEEL_VELOCITY_LIMIT RM_WHEEL_VELOCITY_LIMIT
#define HIP_CONTINUOUS_TORQUE_NM RM_HIP_CONTINUOUS_TORQUE_NM
#define HIP_PEAK_TORQUE_NM RM_HIP_PEAK_TORQUE_NM
#define HIP_RATED_SPEED_RAD_S RM_HIP_RATED_SPEED_RAD_S
#define HIP_NO_LOAD_SPEED_RAD_S RM_HIP_NO_LOAD_SPEED_RAD_S
#define WHEEL_CONTINUOUS_TORQUE_NM RM_WHEEL_CONTINUOUS_TORQUE_NM
#define WHEEL_PEAK_TORQUE_NM RM_WHEEL_PEAK_TORQUE_NM
#define WHEEL_RATED_SPEED_RAD_S RM_WHEEL_RATED_SPEED_RAD_S
#define WHEEL_NO_LOAD_SPEED_RAD_S RM_WHEEL_NO_LOAD_SPEED_RAD_S

/* Deployment soft-PD profile is not part of the nominal model constants. */
#define HIP_SOFT_KP 25.0f
#define HIP_SOFT_KD 2.0f
#define HIP_SOFT_PEAK_TORQUE_NM 35.0f

static inline float wheelleg_clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

void Wheelleg_MotorTorque(float torque[ACTION_DIM], const float action[ACTION_DIM],
                         const float position[ACTION_DIM], const float velocity[ACTION_DIM]);
void Wheelleg_MotorTorqueMode(float torque[ACTION_DIM], const float action[ACTION_DIM],
                              const float position[ACTION_DIM], const float velocity[ACTION_DIM],
                              bool soft_pd);
#endif
