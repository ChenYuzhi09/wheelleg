#ifndef POLICY_TASK_H
#define POLICY_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "Config.h"
#include "Task_Config.h"
#include "wheelleg_policy_io.h"
#include "wheelleg_chassis.h"

typedef enum
{
    Jump_Idle = 0U,
    Jump_Crouch = 1U,
    Jump_Thrust = 2U,
    Jump_Flight = 3U,
    Jump_Land = 4U,
} Policy_JumpPhase_e;

typedef struct
{
    float speed;
    float heading;
    float yaw;
} Policy_GyroCmd_t;

typedef struct
{
    Policy_JumpPhase_e phase;
    float age;
    float cooldown_s;
    bool launched;
    bool extension_reached;
    float extension_elapsed;
    float extension_span;
    float extension_velocity;
    float flight_start_elapsed;
    float air_time;
    float touch_time;
    float root_at_thrust;
    float root_at_touch;
    float push_speed_xy;
    float stable_time;
    float est_vz;
    bool trigger_latched;
} Policy_JumpState_t;

typedef struct
{
    float command[3];
    float height_target_m;
    float body_gyro[3];
    float body_gravity[3];
    float joint_pos[6];
    float joint_vel[6];
    float previous_action[6];
    float action[6];
    float tail[7];
    float torque[6];
    uint8_t jump_phase;
} Policy_Info_Typedef;

typedef struct
{
    bool initialized;
    float quiet_s;
    float blend;
    float reference_yaw;
    float previous_wheel_angle[2];
    float displacement_m;
    float wheel_speed_mps;
} Policy_ParkingState_t;

extern Policy_Info_Typedef Policy_Info;

void Policy_Task(void const *argument);
bool Policy_ReadLatestAction(float action[ACTION_DIM]);
/* Atomically read an action and the flags belonging to the same policy tick. */
bool Policy_ReadLatestControl(float action[ACTION_DIM], bool *jump_active, bool *recovering, bool *waiting);
bool Policy_IsJumpActive(void);
bool Policy_RequestSwitch(const PolicyDefinition *policy);
const PolicyDefinition *Policy_GetActive(void);
void Policy_EmergencyStop(void);
bool Policy_ResetEmergency(void);
PolicyState Policy_GetState(void);
uint32_t Policy_GetGeneration(void);

typedef struct
{
    float upright_s, crouch_s;
} RecoveryGuard;

static inline bool RecoveryGuard_Update(RecoveryGuard *g, bool supported, float gravity_z,
                                        float left, float right, float rate, float dt)
{
    const float speed = fmaxf(fabsf(left), fabsf(right));
    const bool quiet = supported && rate <= RECOVER_STABLE_ANGULAR_SPEED;
    const bool upright = quiet && speed <= RECOVER_STABLE_SPEED &&
                         -gravity_z >= cosf(RECOVER_STABLE_TILT_DEG * DegreesToRadians);
    const bool crouch = quiet && speed <= POLICY_RECOVER_CROUCH_SPEED_MPS &&
                        -gravity_z >= cosf(POLICY_RECOVER_CROUCH_TILT_DEG * DegreesToRadians);
    g->upright_s = upright ? g->upright_s + dt : 0;
    g->crouch_s = crouch ? g->crouch_s + dt : 0;
    return g->upright_s + 1e-5f >= POLICY_RECOVER_UPRIGHT_S ||
           g->crouch_s + 1e-5f >= POLICY_RECOVER_CROUCH_CONFIRM_S;
}

static inline float Recovery_CommandGain(float *remaining, float dt)
{
    *remaining = fmaxf(0, *remaining - dt);
    return 1 - *remaining / POLICY_RECOVER_RAMP_S;
}

typedef struct
{
    bool straight;
    float heading, trim_s;
} JumpCourse;

static inline float JumpCourse_Error(const JumpCourse *course, float yaw)
{
    float e = yaw - course->heading;
    return atan2f(sinf(e), cosf(e));
}

static inline void JumpCourse_Begin(JumpCourse *course, float yaw, float turn)
{
    *course = (JumpCourse){.straight = fabsf(turn) < 0.05f, .heading = yaw};
}

static inline void JumpCourse_Command(JumpCourse *course, Policy_JumpPhase_e phase,
                                      float yaw, float command[3])
{
    if (!course->straight) return;
    if (phase == Jump_Idle || phase == Jump_Land) {
        if (fabsf(command[2]) >= 0.05f) {
            course->straight = false;
            return;
        }
    }
    if (phase != Jump_Idle) {
        command[2] = 0;
        course->trim_s = phase == Jump_Land ? 0.8f : 0;
    } else if (course->trim_s > 0) {
        float correction = -4.0f * JumpCourse_Error(course, yaw);
        command[2] = fminf(.8f, fmaxf(-.8f, correction));
        course->trim_s = fmaxf(0, course->trim_s - CONTROL_PERIOD_S);
    }
}

static inline void JumpCourse_Action(const JumpCourse *course, Policy_JumpPhase_e phase,
                                     float yaw, float yaw_rate, float vx, float action[6])
{
    if (!course->straight || phase == Jump_Idle) return;
    const float wheel = .5f * (action[4] - action[5]);
    float turn = 0;
    if (phase != Jump_Flight) {
        float feedback = 2.5f * JumpCourse_Error(course, yaw) + .5f * yaw_rate;
        turn = fminf(.4f, fmaxf(-.4f, feedback));
        if (phase == Jump_Crouch) turn += vx * POLICY_JUMP_CROUCH_TRIM;
        if (phase == Jump_Thrust) turn += vx * POLICY_JUMP_THRUST_TRIM;
    }
    action[4] = wheel + turn;
    action[5] = -wheel + turn;
}

#endif
