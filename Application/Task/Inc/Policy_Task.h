#ifndef POLICY_TASK_H
#define POLICY_TASK_H

#include <stdbool.h>
#include <stdint.h>
#include "policy_constants.h"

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

bool Policy_ReadLatestAction(float action[ACTION_DIM]);
/* 返回当前是否处于激活的跳跃执行阶段（CROUCH/THRUST/FLIGHT/LAND），供 Comm_Task 切换本地 MIT 阻尼。 */
bool Policy_IsJumpActive(void);
#endif /* POLICY_TASK_H */