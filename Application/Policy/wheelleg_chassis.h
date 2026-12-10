#ifndef WHEELLEG_CHASSIS_H
#define WHEELLEG_CHASSIS_H

#include <math.h>

#define ACTION_DIM 6
#define WHEEL_RADIUS_M 0.058000005782f
/* Joint order: left front, left rear, right rear, right front, then wheels. */
extern const float motor_direction[ACTION_DIM];
extern const float hip_default_position_rad[4];

static inline float wheelleg_clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

void Wheelleg_MotorTorque(float torque[ACTION_DIM], const float action[ACTION_DIM],
                         const float position[ACTION_DIM], const float velocity[ACTION_DIM]);
#endif
