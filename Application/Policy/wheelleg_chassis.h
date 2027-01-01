#ifndef WHEELLEG_CHASSIS_H
#define WHEELLEG_CHASSIS_H

#include <math.h>
#include <stdbool.h>

#define ACTION_DIM 6
#define WHEEL_RADIUS_M 0.058000005782f

/* Nominal joint PD / velocity envelope parameters shared by observation and torque code. */
#define HIP_POSITION_SCALE 0.5f
#define HIP_KP 40.0f
#define HIP_KD 1.0f
#define HIP_SOFT_KP 25.0f
#define HIP_SOFT_KD 2.0f
#define HIP_SOFT_PEAK_TORQUE_NM 35.0f
#define WHEEL_VELOCITY_SCALE 10.0f
#define WHEEL_VELOCITY_GAIN 0.2f
#define WHEEL_VELOCITY_LIMIT 150.0f
#define HIP_CONTINUOUS_TORQUE_NM 20.0f
#define HIP_PEAK_TORQUE_NM 40.0f
#define HIP_RATED_SPEED_RAD_S 10.471975511965978f
#define HIP_NO_LOAD_SPEED_RAD_S 17.59291886010284f
#define WHEEL_CONTINUOUS_TORQUE_NM 2.093400167084378f
#define WHEEL_PEAK_TORQUE_NM 3.1401002506265665f
#define WHEEL_RATED_SPEED_RAD_S 59.82592010097471f
#define WHEEL_NO_LOAD_SPEED_RAD_S 61.484207864967615f
/* Joint order: left front, left rear, right rear, right front, then wheels. */
extern const float motor_direction[ACTION_DIM];
extern const float hip_default_position_rad[4];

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
