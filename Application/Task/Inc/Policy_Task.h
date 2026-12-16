#ifndef POLICY_TASK_H
#define POLICY_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "policy_constants.h"
#include "Config.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Detect_Task.h"
#include "cmsis_os.h"
#include "Task_Config.h"
#include "policy_firmware.h"
#include "cube_ai.h"
#include "remote_control.h"
#include "INS_Task.h"
#include "motor.h"
#include <string.h>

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
    float speed;   /* 小陀螺平移合速度幅值 [m/s] */
    float heading; /* 小陀螺参考系下平移方向角 [rad] */
    float yaw;     /* 底盘相对进入小陀螺时刻的偏航角 [rad] */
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
    uint8_t jump_phase; /* 跳跃状态机当前阶段：0=Idle, 1=Crouch, 2=Thrust, 3=Flight, 4=Land */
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

/* Action, jump and recovery flags belong to the same policy tick. */
bool Policy_ReadLatestAction(float action[ACTION_DIM], bool *jump_active, bool *recovering, bool *waiting);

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

/* A jump started with steering remains a turning jump. For a straight takeoff
 * don't switch routes mid-flight. A new turn takes priority at touchdown. */
static inline void JumpCourse_Command(JumpCourse *course, Policy_JumpPhase_e phase,
                                      float yaw, float command[3])
{
    if (!course->straight)
        return;
    if (phase == Jump_Idle || phase == Jump_Land)
    {
        if (fabsf(command[2]) >= 0.05f)
        {
            course->straight = false;
            return;
        }
    }
    if (phase != Jump_Idle)
    {
        command[2] = 0;
        course->trim_s = phase == Jump_Land ? 0.8f : 0;
    }
    else if (course->trim_s > 0)
    {
        float correction = -4.0f * JumpCourse_Error(course, yaw);
        command[2] = fminf(.8f, fmaxf(-.8f, correction));
        course->trim_s = fmaxf(0, course->trim_s - CONTROL_PERIOD_S);
    }
}

/* Network coordinates are mirrored: LF/LR/RR/RF/LW/RW, right motors negative.
 * Keep the mean along each physical axis, add differential drive on support. */
static inline void JumpCourse_Action(const JumpCourse *course, Policy_JumpPhase_e phase,
                                     float yaw, float yaw_rate, float vx, float action[6])
{
    if (!course->straight || phase == Jump_Idle)
        return;
    const float front = .5f * (action[0] - action[3]);
    const float rear = .5f * (action[1] - action[2]);
    const float wheel = .5f * (action[4] - action[5]);
    float turn = 0;
    if (phase != Jump_Flight)
    {
        float feedback = 2.5f * JumpCourse_Error(course, yaw) + .5f * yaw_rate;
        turn = fminf(.4f, fmaxf(-.4f, feedback));
        if (phase == Jump_Crouch)
            turn += vx * POLICY_JUMP_CROUCH_TRIM;
        if (phase == Jump_Thrust)
            turn += vx * POLICY_JUMP_THRUST_TRIM;
    }
    action[0] = front;
    action[3] = -front;
    action[1] = rear;
    action[2] = -rear;
    action[4] = wheel + turn;
    action[5] = -wheel + turn;
}
#endif /* POLICY_TASK_H */