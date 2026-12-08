#ifndef POLICY_TASK_H
#define POLICY_TASK_H

#include <stdbool.h>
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
} Policy_Info_Typedef;

extern Policy_Info_Typedef Policy_Info;

bool Policy_ReadLatestAction(float action[ACTION_DIM]);
#endif /* POLICY_TASK_H */