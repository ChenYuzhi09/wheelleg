#include "wheelleg_chassis.h"
#include <stdbool.h>

const float motor_direction[6] = {1, 1, -1, -1, 1, -1};
const float hip_default_position_rad[4] = {-1.8286236052265958f, -0.9851976729059208f, -0.9851976729059342f, -1.8286236052200457f};
static const float hip_target_min_rad[4] = {-3.141592653589793f, -3.141592653589793f, -3.141592653589793f, -3.141592653589793f};
static const float hip_target_max_rad[4] = {3.141592653589793f, 3.141592653589793f, 3.141592653589793f, 3.141592653589793f};

/* Nominal controller, evaluated at the motor-loop rate with fresh measurements. */
void Wheelleg_MotorTorqueMode(
    float torque[6], const float action[6], const float position[6], const float velocity[6],
    bool soft_pd)
{
    for (int i = 0; i < 6; ++i) {
        bool wheel = i >= 4;
        float command = action[i] * motor_direction[i];
        float continuous = wheel ? WHEEL_CONTINUOUS_TORQUE_NM : HIP_CONTINUOUS_TORQUE_NM;
        float peak = wheel ? WHEEL_PEAK_TORQUE_NM : (soft_pd ? HIP_SOFT_PEAK_TORQUE_NM : HIP_PEAK_TORQUE_NM);
        float rated = wheel ? WHEEL_RATED_SPEED_RAD_S : HIP_RATED_SPEED_RAD_S;
        float free = wheel ? WHEEL_NO_LOAD_SPEED_RAD_S : HIP_NO_LOAD_SPEED_RAD_S;
        float request;
        if (wheel) {
            float speed_cap = fminf(free, WHEEL_VELOCITY_LIMIT);
            float speed_target = wheelleg_clamp(command * WHEEL_VELOCITY_SCALE, -speed_cap, speed_cap);
            request = WHEEL_VELOCITY_GAIN * (speed_target - velocity[i]);
        } else {
            float hip_kp = soft_pd ? HIP_SOFT_KP : HIP_KP;
            float hip_kd = soft_pd ? HIP_SOFT_KD : HIP_KD;
            float target = wheelleg_clamp(
                hip_default_position_rad[i] + command * HIP_POSITION_SCALE,
                hip_target_min_rad[i], hip_target_max_rad[i]);
            request = hip_kp * (target - position[i]) - hip_kd * velocity[i];
        }
        float speed = fabsf(velocity[i]);
        float envelope = speed <= rated
            ? peak - (peak - continuous) * speed / rated
            : continuous * (free - speed) / (free - rated);
        float limit = fmaxf(0.0f, envelope);
        if (wheel) {
            limit = fminf(limit, continuous);
        }
        if (request * velocity[i] < 0.0f) {
            limit = wheel ? continuous : peak;
        }
        torque[i] = wheelleg_clamp(request, -limit, limit);
    }
}

void Wheelleg_MotorTorque(
    float torque[6], const float action[6], const float position[6], const float velocity[6])
{
    Wheelleg_MotorTorqueMode(torque, action, position, velocity, false);
}
