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

/* Returns true while Comm_Task has armed the chassis (starting or active),
 * telling Policy_Task and Control_Task when to run closed-loop inference. */
bool Comm_IsPolicyArmed(void);
bool Comm_CanResetPolicy(void);
/* 返回当前已武装的底盘模式（包含启动中与已激活，用于策略在首个周期即无缝对齐模式）。 */
Chassis_Mode_e Comm_GetActiveMode(void);

#endif
