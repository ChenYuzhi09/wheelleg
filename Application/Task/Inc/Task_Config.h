#ifndef TASK_CONFIG_H
#define TASK_CONFIG_H

#define INS_PERIOD_MS 1U
#define CONTROL_PERIOD_MS 1U
#define COMM_PERIOD_MS 2U
#define DETECT_PERIOD_MS 2U
#define POLICY_PERIOD_MS 20U
#define CONTROL_PERIOD_S (POLICY_PERIOD_MS / 1000.0f)

/* Freshness watchdogs and motor startup timing. */
#define MOTOR_FEEDBACK_TIMEOUT_MS 40U
#define MOTOR_START_TIMEOUT_MS 120U   /* Allows hip enable + CAN reply + first 20 ms policy tick */
#define POLICY_ACTION_TIMEOUT_MS 60U  /* 3x policy period to absorb minor RTOS jitter */
#define CONTROL_TORQUE_TIMEOUT_MS 10U /* 5x comm period to catch stalled Control_Task */
#define DT7_ARM_FRAMES 4U
#define DT7_ARM_STABLE_MS 24U
#define FOLLOW_START_HIP_NM_S 600.0f
#define HIP_ENABLE_SPACING_MS 2U      /* Short inter-motor enable spacing on FDCAN2 */

#endif