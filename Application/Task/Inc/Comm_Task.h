#ifndef CAN_TASK_H
#define CAN_TASK_H

#include <stdbool.h>
#include <stdint.h>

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

typedef enum
{
    SR_HIP_NORMAL = 0,   /* 正常向髋电机发 MIT 力矩 */
    SR_HIP_DISABLED = 1, /* 自救待静止：髋电机失能中 */
    SR_HIP_ENABLING = 2  /* 离开待静止：重新使能确认中 */
} SrHipState;

typedef struct
{
    Chassis_Mode_e Chassis_Mode;
    Chassis_Mode_e Last_Chassis_Mode;
    Comm_MotorState Motor_State;
    Chassis_Mode_e Requested_Mode;
    bool Rearm_Required;
    uint8_t CAN_Blocked_Mask; /* bit 0 hips, bit 1 wheels */
    uint32_t Start_Attempts;
    uint32_t Start_Timeouts;
    /* Last startup timeout, retained through OFF. Bits 0..3 hips, 4..5 wheels. */
    uint8_t Last_Start_Stale_Mask;
    uint8_t Last_Start_Hip_Fault_Mask;
    uint32_t Last_Start_Hip_Rx;
    uint32_t Last_Start_Wheel_Rx;
} Comm_Info_Typedef;

/* 跨模块共享的底盘模式与状态信息，由 Comm_Task 写入，其它模块/调试器只读。 */
extern Comm_Info_Typedef Comm_Info;

/* Read the armed status and active mode together. Mode may be NULL. */
bool Comm_ReadPolicyState(Chassis_Mode_e *mode);
bool Comm_CanResetPolicy(void);

#endif
