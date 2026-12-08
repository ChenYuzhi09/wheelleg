/**
 ******************************************************************************
 * @file           : Control_Task.c
 * @brief          : Control task
 * @author         : Yan Yuanbin
 * @date           : 2023/04/27
 * @version        : v1.0
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROL_TASK_H
#define CONTROL_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "policy_constants.h"

/* Signed C620 current commands, left wheel then right wheel. */
extern int16_t Control_C620Current[2];

/* Hardware-to-MuJoCo (+Y left axis, URDF q=0) sign and hip zero-offset tables
 * in policy joint order: [0]=L_f, [1]=L_r, [2]=R_r, [3]=R_f, [4]=L_w, [5]=R_w. */
extern const float Control_MotorSign[ACTION_DIM];
extern const float Control_HipZeroOffsetRad[4];

/* ===================== 轮端法向支持力估计与离地检测 ===================== */
/* 移植自 CHASSMIS/Chassis_Support_force.c + Virtual_Leg.c + Chassis_Output.c，
 * 几何零位与气弹簧参数已按 robot_v2.xml 与实车数据标定对齐：
 *   - 主动杆 L1 = L4 = 0.215 m，被动杆 L2 = L3 = 0.254 m，同轴髋距 L5 = 0 m；
 *   - 关节映射（MuJoCo +Y -> Virtual_Leg +x 前 / +y 下）：
 *       alpha1 (B 小腿 / 前髋) = q_front + 2.4110 rad
 *       alpha2 (A 大腿 / 后髋) = q_rear  + 3.5880 rad
 *   - 气弹簧采用 real2sim 标定的仿射推力模型 F(s) = 389.94 + 6164.5 * max(0, s_ext - s)；
 *     若需退回 CHASSMIS 恒推力 450 N 模型，将 PRELOAD 改为 450.0f、K 改为 0.0f 即可。 */
#define SUPPORT_GRAVITY_M_S2 9.80665f
#define SUPPORT_LINK_ACTIVE_M 0.215f
#define SUPPORT_LINK_PASSIVE_M 0.254f
#define SUPPORT_FRONT_ANGLE_OFFSET_RAD 2.4110f
#define SUPPORT_REAR_ANGLE_OFFSET_RAD 3.5880f
#define SUPPORT_GEOMETRY_EPS 1.0e-5f
#define SUPPORT_RATE_FILTER_ALPHA 0.15f
#define SUPPORT_DIFF_MIN_MS 2U  /* 匹配 Comm_Task 500 Hz DM8009 反馈节拍 */
#define SUPPORT_DIFF_MAX_MS 10U /* 超过 10 ms 重建差分历史 */

#define SUPPORT_GAS_SPRING_PRELOAD_N 389.94f
#define SUPPORT_GAS_SPRING_K_N_M 6164.5f
#define SUPPORT_GAS_SPRING_EXT_LEN_M 0.22371f
#define SUPPORT_GAS_SPRING_S2_M 0.0500f
#define SUPPORT_GAS_SPRING_S3_M 0.2038f
#define SUPPORT_GAS_SPRING_OFFSET_RAD (11.1f * PI / 180.0f)

#define SUPPORT_LEFT_WHEEL_MASS_KG 0.307377234f
#define SUPPORT_RIGHT_WHEEL_MASS_KG 0.230265802f
#define SUPPORT_CONTACT_THRESHOLD_N 20.0f /* 与 CHASSIS_CONTACT_THRESHOLD_N 一致 */

typedef struct
{
  float Alpha1_B_Calf;
  float Alpha2_A_Thigh;
  float Alpha3_B_Passive;
  float Alpha4_A_Passive;
  float Psi;
  float Psi_Dot;
  float L0;
  float L0_dot;
  float J[2][2];
  uint8_t valid;
} SupportVirtualLeg_t;

typedef struct
{
  SupportVirtualLeg_t leg[2];
  float previous_length_rate[2];
  float previous_swing_rate[2];
  uint32_t previous_tick[2];
  uint8_t history_valid[2];
} SupportForceHistory_t;

/* 轮端法向支持力与离地检测状态（移植自 CHASSMIS/Chassis_Support_force.c，
 * 按 robot_v2 五连杆参数与实时 DM8009 反馈力矩计算，[0]=左轮、[1]=右轮）。 */
typedef struct
{
  float normal_force[2];    /* 轮端竖直法向支持力估计 [N]，向上为正（可直接传给 recovery_tail） */
  float leg_length[2];      /* 五连杆正运动学解算的虚拟腿长 L0 [m] */
  float leg_length_rate[2]; /* 滤波后虚拟腿伸缩速度 L0_dot [m/s]，伸长为正 */
  float swing_angle[2];     /* 相对世界竖直方向的虚拟腿摆角 [rad] */
  float swing_rate[2];      /* 相对世界竖直方向的虚拟腿摆角速度 [rad/s] */
  float axial_F[2];         /* 由关节反馈力矩反解并扣除气弹簧补偿后的有效轴向力 [N] */
  float swing_Tp[2];        /* 由关节反馈力矩反解得到的虚拟腿摆力矩 [N·m] */
  float body_accel_z;       /* 机体世界系竖直加速度 [m/s^2]，已扣重力，向上为正 */
  float wheel_accel_z[2];   /* 轮端世界系竖直加速度估计 [m/s^2]，已扣重力，向上为正 */
  float length_accel[2];    /* 差分得到的虚拟腿伸缩加速度 [m/s^2] */
  float swing_accel[2];     /* 差分得到的虚拟腿摆角加速度 [rad/s^2] */
  uint8_t valid[2];         /* 本侧估计是否有效：1=有效，0=无效 */
  uint8_t airborne[2];      /* 离地标志：valid==1 且 normal_force < 阈值时为 1，否则为 0 */
} Control_SupportForce_Typedef;

extern Control_SupportForce_Typedef Control_SupportForce;

bool Control_ReadJointFeedback(float position[ACTION_DIM], float velocity[ACTION_DIM]);
bool Control_ReadLatestTorque(float torque[ACTION_DIM]);
/* 原子读取双轮法向支持力估计 [N] 与离地标志；双侧均有效时返回 true（airborne 可传 NULL）。 */
bool Control_ReadSupportForce(float wheel_force[2], uint8_t airborne[2]);
/* 原子读取恢复模式所需的双轮法向支持力 [N] 与估计机体质心高度 [m]；双侧均有效时返回 true。 */
bool Control_ReadRecoveryFeedback(float wheel_force[2], float *base_height_m);

#endif // CONTROL_TASK_H
