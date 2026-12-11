#ifndef POLICY_TASK_H
#define POLICY_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "policy_constants.h"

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

extern Policy_Info_Typedef Policy_Info;

/* Both outputs describe the same valid inference result when true is returned. */
bool Policy_ReadLatestAction(float action[ACTION_DIM], bool *jump_active);
#endif /* POLICY_TASK_H */