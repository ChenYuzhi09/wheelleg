#ifndef CAN_TASK_H
#define CAN_TASK_H

#include <stdbool.h>

typedef enum
{
    Chassis_Off = 0,
    Chassis_Follow = 1,
    Chassis_Spin = 2,
    Chassis_Jump = 3,
    Chassis_Recover = 4,
} Chassis_Mode_e;

typedef enum
{
    COMM_MOTORS_OFF,
    COMM_MOTORS_STARTING,
    COMM_MOTORS_ACTIVE
} Comm_MotorState;

typedef struct
{
    Chassis_Mode_e Chassis_Mode;
    Chassis_Mode_e Last_Chassis_Mode;
    Comm_MotorState Motor_State;
} Comm_Info_Typedef;

extern Comm_Info_Typedef Comm_Info;

/* Read the armed status and active mode together. Mode may be NULL. */
bool Comm_ReadPolicyState(Chassis_Mode_e *mode);

#endif
