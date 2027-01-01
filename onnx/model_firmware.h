#ifndef RM_POLICY_FIRMWARE_H
#define RM_POLICY_FIRMWARE_H

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "model_constants.h"

static inline float rm_clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static inline void rm_normal_tail(float tail[7])
{
    memset(tail, 0, 7 * sizeof(float));
    tail[0] = 1.0f;
}

/* Use world command heading and body yaw as in the command path. */
static inline void rm_gyro_tail(float tail[7], float speed, float heading, float yaw)
{
    float joint = -yaw;
    if (RM_GYRO_FRAME_COMMAND) {
        if (speed > 0.0f) {
            joint += heading;
        }
        heading = 0.0f;
    }
    tail[0] = 0.0f;
    tail[1] = 1.0f;
    tail[2] = speed;
    tail[3] = sinf(heading);
    tail[4] = cosf(heading);
    tail[5] = sinf(joint);
    tail[6] = cosf(joint);
}

static inline void rm_jump_tail(float tail[7], float scaled_target, float state_time)
{
    memset(tail, 0, 7 * sizeof(float));
    tail[4] = 1.0f;
    tail[5] = scaled_target;
    tail[6] = state_time;
}

typedef struct {
    bool active;
    float stable_seconds;
} rm_recovery_state;

static inline void rm_recovery_begin(rm_recovery_state *state)
{
    state->active = true;
    state->stable_seconds = 0.0f;
}

/* Supply measured contact forces, height error and speed norms each policy tick. */
static inline void rm_recovery_tail(
    rm_recovery_state *state, float tail[7], float dt, float gravity_z,
    const float wheel_force[2], float height_error, float speed, float angular_speed)
{
    if (state->active) {
        float tilt = RM_RECOVER_STABLE_TILT_DEG * 0.017453292519943295f;
        bool stable =
            -gravity_z >= cosf(tilt)
            && wheel_force[0] > RM_WHEEL_CONTACT_THRESHOLD
            && wheel_force[1] > RM_WHEEL_CONTACT_THRESHOLD
            && fabsf(height_error) <= RM_RECOVER_STABLE_HEIGHT_ERROR
            && speed <= RM_RECOVER_STABLE_SPEED
            && angular_speed <= RM_RECOVER_STABLE_ANGULAR_SPEED;
        state->stable_seconds = stable ? state->stable_seconds + dt : 0.0f;
        state->active = state->stable_seconds < RM_RECOVER_STABLE_SECONDS - 1.0e-5f;
    }
    rm_normal_tail(tail);
    if (state->active) {
        tail[0] = 0.0f;
        tail[RM_RECOVER_FLAG_IDX - RM_NORMAL_FLAG_IDX] = 1.0f;
    }
}

#ifdef RM_HAS_ROBOT_CALIBRATION
/* Joint arrays use left front, left rear, right rear, right front, left wheel, right wheel.
   Position and velocity use the sensor signs before applying rm_motor_direction. */
static inline void rm_policy_observation(
    float obs[RM_ACTOR_DIM], const float command[3], float height,
    const float angular_velocity[3], const float gravity[3],
    const float position[6], const float velocity[6], const float previous_action[6],
    const float parking_error[2], const float tail[7])
{
    for (int i = 0; i < 3; ++i) {
        float target = command[i];
        if (i < 2 && tail[1] > 0.5f && !RM_GYRO_BODY_VELOCITY_OBSERVATION) {
            target = 0.0f;
        }
        obs[i] = rm_clamp(target, -RM_CMD_LIMIT, RM_CMD_LIMIT);
        obs[4 + i] = RM_ANG_VEL_SCALE * rm_clamp(
            angular_velocity[i], -RM_SENSOR_POS_LIMIT, RM_SENSOR_POS_LIMIT);
        obs[7 + i] = rm_clamp(gravity[i], -RM_SENSOR_POS_LIMIT, RM_SENSOR_POS_LIMIT);
    }
    obs[3] = RM_HEIGHT_SCALE * rm_clamp(height, 0.0f, RM_HEIGHT_LIMIT);
    for (int i = 0; i < 6; ++i) {
        obs[16 + i] = RM_JOINT_VEL_SCALE * rm_clamp(
            velocity[i] * rm_motor_direction[i], -RM_SENSOR_VEL_LIMIT, RM_SENSOR_VEL_LIMIT);
        obs[22 + i] = rm_clamp(previous_action[i], -RM_PREVIOUS_ACTION_LIMIT, RM_PREVIOUS_ACTION_LIMIT);
    }
    for (int i = 0; i < 4; ++i) {
        obs[10 + i] = rm_clamp(
            (position[i] - rm_hip_default_position_rad[i]) * rm_motor_direction[i],
            -RM_SENSOR_POS_LIMIT, RM_SENSOR_POS_LIMIT);
    }
    for (int i = 0; i < 2; ++i) {
        obs[14 + i] = RM_PARKING_FEEDBACK && parking_error
            ? rm_clamp(parking_error[i] / RM_PARKING_ERR_SCALE, -RM_PARKING_ERR_LIMIT, RM_PARKING_ERR_LIMIT)
            : 0.0f;
    }
    memcpy(obs + RM_NORMAL_FLAG_IDX, tail, 7 * sizeof(float));
#if defined(RM_JUMP_ROUTE_COMMAND_VX) && RM_JUMP_ROUTE_COMMAND_VX
    if (tail[4] > 0.5f && fabsf(tail[0]) + fabsf(tail[1]) + fabsf(tail[2]) + fabsf(tail[3]) < 0.5f) {
        obs[RM_JUMP_ROUTE_VX_IDX] = rm_clamp(command[0], -RM_CMD_LIMIT, RM_CMD_LIMIT);
    }
#endif
}

/* Nominal controller, evaluated at the motor-loop rate with fresh measurements. */
static inline void rm_policy_motor_torque(
    float torque[6], const float action[6], const float position[6], const float velocity[6])
{
    for (int i = 0; i < 6; ++i) {
        bool wheel = i >= 4;
        float command = action[i] * rm_motor_direction[i];
        float continuous = wheel ? RM_WHEEL_CONTINUOUS_TORQUE_NM : RM_HIP_CONTINUOUS_TORQUE_NM;
        float peak = wheel ? RM_WHEEL_PEAK_TORQUE_NM : RM_HIP_PEAK_TORQUE_NM;
        float rated = wheel ? RM_WHEEL_RATED_SPEED_RAD_S : RM_HIP_RATED_SPEED_RAD_S;
        float free = wheel ? RM_WHEEL_NO_LOAD_SPEED_RAD_S : RM_HIP_NO_LOAD_SPEED_RAD_S;
        float request;
        if (wheel) {
            float speed_cap = fminf(free, RM_WHEEL_VELOCITY_LIMIT);
            float speed_target = rm_clamp(command * RM_WHEEL_VELOCITY_SCALE, -speed_cap, speed_cap);
            request = RM_WHEEL_VELOCITY_GAIN * (speed_target - velocity[i]);
        } else {
            float target = rm_clamp(
                rm_hip_default_position_rad[i] + command * RM_HIP_POSITION_SCALE,
                rm_hip_target_min_rad[i], rm_hip_target_max_rad[i]);
            request = RM_HIP_KP * (target - position[i]) - RM_HIP_KD * velocity[i];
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
        torque[i] = rm_clamp(request, -limit, limit);
    }
}
#endif

#endif
