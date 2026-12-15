#ifndef POLICY_FIRMWARE_H
#define POLICY_FIRMWARE_H

#include <math.h>
#include <stdbool.h>
#include <string.h>
#include "policy_constants.h"

static inline float clamp(float x, float lo, float hi)
{
    return fminf(hi, fmaxf(lo, x));
}

static inline void normal_tail(float tail[7])
{
    memset(tail, 0, 7 * sizeof(float));
    tail[0] = 1.0f;
}

/* Use world command heading and body yaw as in the command path. */
static inline void gyro_tail(float tail[7], float speed, float heading, float yaw)
{
    float joint = -yaw;
    if (GYRO_FRAME_COMMAND) {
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

static inline void jump_tail(float tail[7], float scaled_target, float state_time)
{
    memset(tail, 0, 7 * sizeof(float));
    tail[4] = 1.0f;
    tail[5] = scaled_target;
    tail[6] = state_time;
}

typedef struct {
    bool active;
    float stable_seconds;
} recovery_state;

static inline void recovery_begin(recovery_state *state)
{
    state->active = true;
    state->stable_seconds = 0.0f;
}

/* Supply measured contact forces, height error and speed norms each policy tick. */
static inline void recovery_tail(
    recovery_state *state, float tail[7], float dt, float gravity_z,
    const float wheel_force[2], float height_error, float speed, float angular_speed)
{
    if (state->active) {
        float tilt = RECOVER_STABLE_TILT_DEG * 0.017453292519943295f;
        bool stable =
            -gravity_z >= cosf(tilt)
            && wheel_force[0] > WHEEL_CONTACT_THRESHOLD
            && wheel_force[1] > WHEEL_CONTACT_THRESHOLD
            && fabsf(height_error) <= RECOVER_STABLE_HEIGHT_ERROR
            && speed <= RECOVER_STABLE_SPEED
            && angular_speed <= RECOVER_STABLE_ANGULAR_SPEED;
        state->stable_seconds = stable ? state->stable_seconds + dt : 0.0f;
        state->active = state->stable_seconds < RECOVER_STABLE_SECONDS - 1.0e-5f;
    }
    normal_tail(tail);
    if (state->active) {
        tail[0] = 0.0f;
        tail[RECOVER_FLAG_IDX - NORMAL_FLAG_IDX] = 1.0f;
    }
}

#ifdef HAS_ROBOT_CALIBRATION
/* Joint arrays use left front, left rear, right rear, right front, left wheel, right wheel.
   Position and velocity use the sensor signs before applying motor_direction. */
static inline void policy_observation(
    float obs[ACTOR_DIM], const float command[3], float height,
    const float angular_velocity[3], const float gravity[3],
    const float position[6], const float velocity[6], const float previous_action[6],
    const float parking_error[2], const float tail[7])
{
    for (int i = 0; i < 3; ++i) {
        float target = command[i];
        if (i < 2 && tail[1] > 0.5f && !GYRO_BODY_VELOCITY_OBSERVATION) {
            target = 0.0f;
        }
        obs[i] = clamp(target, -CMD_LIMIT, CMD_LIMIT);
        obs[4 + i] = ANG_VEL_SCALE * clamp(
            angular_velocity[i], -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT);
        obs[7 + i] = clamp(gravity[i], -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT);
    }
    obs[3] = HEIGHT_SCALE * clamp(height, 0.0f, HEIGHT_LIMIT);
    for (int i = 0; i < 6; ++i) {
        obs[16 + i] = JOINT_VEL_SCALE * clamp(
            velocity[i] * motor_direction[i], -SENSOR_VEL_LIMIT, SENSOR_VEL_LIMIT);
        obs[22 + i] = clamp(previous_action[i], -PREVIOUS_ACTION_LIMIT, PREVIOUS_ACTION_LIMIT);
    }
    for (int i = 0; i < 4; ++i) {
        obs[10 + i] = clamp(
            (position[i] - hip_default_position_rad[i]) * motor_direction[i],
            -SENSOR_POS_LIMIT, SENSOR_POS_LIMIT);
    }
    for (int i = 0; i < 2; ++i) {
        obs[14 + i] = PARKING_FEEDBACK && parking_error
            ? clamp(parking_error[i] / PARKING_ERR_SCALE, -PARKING_ERR_LIMIT, PARKING_ERR_LIMIT)
            : 0.0f;
    }
    memcpy(obs + NORMAL_FLAG_IDX, tail, 7 * sizeof(float));
#if JUMP_ROUTE_COMMAND_VX
    if (tail[4] > 0.5f && fabsf(tail[0])+fabsf(tail[1])+fabsf(tail[2])+fabsf(tail[3]) < .5f)
        obs[JUMP_ROUTE_VX_IDX] = clamp(command[0], -CMD_LIMIT, CMD_LIMIT);
#endif
}

/* Nominal controller, evaluated at the motor-loop rate with fresh measurements. */
static inline void policy_motor_torque(
    float torque[6], const float action[6], const float position[6], const float velocity[6])
{
    for (int i = 0; i < 6; ++i) {
        bool wheel = i >= 4;
        float command = action[i] * motor_direction[i];
        float continuous = wheel ? WHEEL_CONTINUOUS_TORQUE_NM : HIP_CONTINUOUS_TORQUE_NM;
        float peak = wheel ? WHEEL_PEAK_TORQUE_NM : HIP_PEAK_TORQUE_NM;
        float rated = wheel ? WHEEL_RATED_SPEED_RAD_S : HIP_RATED_SPEED_RAD_S;
        float free = wheel ? WHEEL_NO_LOAD_SPEED_RAD_S : HIP_NO_LOAD_SPEED_RAD_S;
        float request;
        if (wheel) {
            float speed_cap = fminf(free, WHEEL_VELOCITY_LIMIT);
            float speed_target = clamp(command * WHEEL_VELOCITY_SCALE, -speed_cap, speed_cap);
            request = WHEEL_VELOCITY_GAIN * (speed_target - velocity[i]);
        } else {
            float target = clamp(
                hip_default_position_rad[i] + command * HIP_POSITION_SCALE,
                hip_target_min_rad[i], hip_target_max_rad[i]);
            request = HIP_KP * (target - position[i]) - HIP_KD * velocity[i];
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
        torque[i] = clamp(request, -limit, limit);
    }
}
#endif

#endif
