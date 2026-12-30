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

//跳跃状态机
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
    float touch_time; /* 连续有效触地证据 [s] */
    float root_at_thrust;
    float root_at_touch;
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
#endif /* POLICY_TASK_H */