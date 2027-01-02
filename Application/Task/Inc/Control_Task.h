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
#include "string.h"
#include "wheelleg_chassis.h"
#include "Config.h"
#include "Task_Config.h"

/* Signed C620 current commands, left wheel then right wheel. */
extern int16_t Control_C620Current[2];

/* Hardware-to-MuJoCo (+Y left axis, URDF q=0) sign and hip zero-offset tables
 * in policy joint order: [0]=L_f, [1]=L_r, [2]=R_r, [3]=R_f, [4]=L_w, [5]=R_w. */
extern const float Control_MotorSign[ACTION_DIM];
extern const float Control_HipZeroOffsetRad[4];

/* ===================== 轮端法向支持力估计与离地检测 ===================== */
/* 移植自 CHASSMIS/Chassis_Support_force.c + Virtual_Leg.c + Chassis_Output.c，
 * 几何零位与气弹簧参数已按 robot_v2.1.xml 与实车数据标定对齐：
 *   - 主动杆 L1 = L4 = 0.215 m，被动杆 L2 = L3 = 0.254 m，同轴髋距 L5 = 0 m；
 *   - 关节映射（MuJoCo +Y -> Virtual_Leg +x 前 / +y 下）：
 *       alpha1 (B 小腿 / 前髋) = q_front + 2.4110 rad
 *       alpha2 (A 大腿 / 后髋) = q_rear  + 3.5880 rad
 *   - 气弹簧采用实车标定的仿射推力模型 F(s) = 445.0 + 2850.0 * max(0, s_ext - s)（与 robot_v2.1.xml 一致）；
 *     若需退回 CHASSMIS 恒推力 450 N 模型，将 PRELOAD 改为 450.0f、K 改为 0.0f 即可。 */
#define SUPPORT_GRAVITY_M_S2 9.8035f
#define SUPPORT_LINK_ACTIVE_M 0.215f
#define SUPPORT_LINK_PASSIVE_M 0.254f
#define SUPPORT_FRONT_ANGLE_OFFSET_RAD 2.4110f
#define SUPPORT_REAR_ANGLE_OFFSET_RAD 3.5880f
#define SUPPORT_GEOMETRY_EPS 1.0e-5f
#define SUPPORT_RATE_FILTER_ALPHA 0.15f
#define SUPPORT_DIFF_MIN_MS 2U  /* 匹配 Comm_Task 500 Hz DM8009 反馈节拍 */
#define SUPPORT_DIFF_MAX_MS 10U /* 超过 10 ms 重建差分历史 */

#define SUPPORT_GAS_SPRING_PRELOAD_N 445.0f
#define SUPPORT_GAS_SPRING_K_N_M 2850.0f
#define SUPPORT_GAS_SPRING_EXT_LEN_M 0.22371f
#define SUPPORT_GAS_SPRING_S2_M 0.0500f
#define SUPPORT_GAS_SPRING_S3_M 0.2038f
#define SUPPORT_GAS_SPRING_OFFSET_RAD (11.1f * PI / 180.0f)

#define SUPPORT_LEFT_WHEEL_MASS_KG 0.60f  /* 对齐 robot_v2.1.xml left_wheel_link mass=0.6 */
#define SUPPORT_RIGHT_WHEEL_MASS_KG 0.60f /* 对齐 robot_v2.1.xml right_wheel_link mass=0.60 */
#define SUPPORT_CONTACT_THRESHOLD_N 20.0f /* 与 CHASSIS_CONTACT_THRESHOLD_N 一致 */

typedef struct
{
    float Buffer_Energy; /* 缓冲能量 [J] */
    float Power;         /* 功率 [W] */
    uint32_t sequence;
    uint32_t received_ms;
    int16_t current_raw[2];
    float wheel_rpm[2];
    bool wheels_fresh;
    int16_t power_limit;
} SupperCap_Info_Typedef;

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
    float leg_downward[2];    /* 机体系下虚拟腿竖直向下分量 L0*sin(Psi) [m]（跳跃全伸展判定用） */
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

/* 跳跃状态机所需的原子反馈快照（由 Control_Task 500 Hz 估计并提供给 Policy_Task）。 */
typedef struct
{
    float wheel_force[2];  /* 双轮法向支持力估计 [N]，向上为正 */
    float leg_length[2];   /* 双腿虚拟腿长 L0 [m] */
    float leg_downward[2]; /* 双腿机体系竖直向下分量 [m] */
    float base_height_m;   /* 虚拟腿几何估计的 base_link 高度 / 支撑跨距 [m] */
    float leg_vz_mps;      /* 虚拟腿伸缩速度投影估计的竖直速度 [m/s] */
    float body_accel_z;    /* 机体世界系竖直加速度（已扣重力，向上为正） [m/s^2] */
} Control_JumpFeedback_t;

extern Control_SupportForce_Typedef Control_SupportForce;
extern volatile SupperCap_Info_Typedef SupperCap_Info;

/* 同一个控制周期发布的负载比例和策略目标速度上限。 */
void Control_ReadDrivePlan(float *load, float *limit_mps, float *cut_loss);
bool Control_ReadJointFeedback(float position[ACTION_DIM], float velocity[ACTION_DIM]);
/* Both outputs describe the same valid control result when true is returned. */
bool Control_ReadLatestTorque(float torque[ACTION_DIM], float *hip_kd);
/* 原子读取双轮法向支持力估计 [N] 与离地标志；双侧均有效时返回 true（airborne 可传 NULL）。 */
bool Control_ReadSupportForce(float wheel_force[2], uint8_t airborne[2]);
/* 原子读取恢复模式所需的双轮法向支持力 [N] 与估计机体质心高度 [m]；双侧均有效时返回 true。 */
bool Control_ReadRecoveryFeedback(float wheel_force[2], float *base_height_m);
/* 原子读取跳跃状态机所需的支持力、虚拟腿几何与竖直加速度；双侧均有效时返回 true。 */
bool Control_ReadJumpFeedback(Control_JumpFeedback_t *feedback);

/* Integrate path length at the motor rate. A discontinuity is a fault, never
 * a new 2*pi position error. Comm_Task re-arms only after returning to OFF. */
typedef struct
{
    float rotation, age, elapsed, last_q[4], travel[4];
    bool started, stopped;
} RecoveryMotion;

static inline bool RecoveryMotion_Update(RecoveryMotion *s, const float q[6],
                                         const float v[6], const float gyro[3], float dt)
{
    const float rate = sqrtf(gyro[0] * gyro[0] + gyro[1] * gyro[1] + gyro[2] * gyro[2]);
    s->rotation += rate * dt;
    s->age += dt;
    s->elapsed += dt;
    if (!isfinite(s->rotation) || s->rotation + rate * CONTROL_PERIOD_S >= 1.8f * PI ||
        s->elapsed >= RECOVER_TIMEOUT_S)
        s->stopped = true;
    for (int i = 0; i < 4; ++i)
    {
        const float delta = s->started ? fabsf(q[i] - s->last_q[i]) : 0;
        s->last_q[i] = q[i];
        s->travel[i] += delta;
        if (!isfinite(q[i]) || !isfinite(v[i]) || delta > PI ||
            s->travel[i] >= 2 * PI || fabsf(v[i]) >= RECOVER_SPEED_RAD_S)
            s->stopped = true;
    }
    s->started = true;
    return !s->stopped;
}

typedef struct
{
    float torque[4], kd, blend;
    bool initialized, recovering;
} HipHandover;

static inline float HipHandover_Update(HipHandover *s, float tau[6], const float v[6],
                                       bool valid, bool jump, bool recover, float dt)
{
    if (!valid)
    {
        *s = (HipHandover){0};
        memset(tau, 0, 6 * sizeof(float));
        return 0;
    }
    const float desired = (jump || recover) ? HIP_MIT_JUMP_LOCAL_KD : HIP_MIT_LOCAL_KD;
    if (s->initialized && s->recovering != recover)
        s->blend = HIP_RECOVER_BLEND_S;
    if (!s->initialized)
        s->kd = desired;
    s->initialized = true;
    s->recovering = recover;
    const float step = fabsf(HIP_MIT_LOCAL_KD - HIP_MIT_JUMP_LOCAL_KD) * dt / HIP_RECOVER_BLEND_S;
    s->kd = s->blend > 0 ? s->kd + fminf(step, fmaxf(-step, desired - s->kd)) : desired;
    for (int i = 0; i < 4; ++i)
    {
        if (s->blend > 0)
        {
            const float slew = HIP_RECOVER_SLEW_NM_S * dt;
            tau[i] = s->torque[i] + fminf(slew, fmaxf(-slew, tau[i] - s->torque[i]));
        }
        if (fabsf(v[i]) >= HIP_NO_LOAD_SPEED_RAD_S && tau[i] * v[i] > 0)
            tau[i] = 0;
        s->torque[i] = tau[i];
    }
    s->blend = fmaxf(0, s->blend - dt);
    return s->kd;
}

static inline void Recovery_LimitTorque(HipHandover *s, float tau[6], const float v[6], float age)
{
    const float ramp = fminf(1, age / RECOVER_RAMP_S);
    const float cap = RECOVER_HIP_TORQUE;
    for (int i = 0; i < 4; ++i)
    {
        const float hi = RECOVER_SPEED_GAIN * (RECOVER_BRAKE_RAD_S - v[i]);
        const float lo = -RECOVER_SPEED_GAIN * (RECOVER_BRAKE_RAD_S + v[i]);
        /* Waiting: viscous damping only. Account for the KD already sent over CAN. */
        const float brake = -fmaxf(0, RECOVER_SPEED_GAIN - s->kd) * v[i];
        const float request = ramp * fmaxf(lo, fminf(hi, tau[i])) + (1 - ramp) * brake;
        /* Bound both feedforward and the estimate including local MIT damping. */
        const float damping = s->kd * v[i];
        tau[i] = fmaxf(-cap + fmaxf(0, damping), fminf(cap + fminf(0, damping), request));
        s->torque[i] = tau[i];
    }
    tau[4] *= ramp;
    tau[5] *= ramp;
}

/* Scripted pre-retract self-righting (VMC state machine lives in Control_Task.c).
 * Triggered solely by Detect_IsFallen() from Policy_Task; SR_HANDOFF hands over to
 * the Normal policy in place of reference READY_RETRACT. */
typedef enum
{
    SR_OFF = 0,
    SR_WAIT_STILL,
    SR_CONFIRM,
    SR_IDLE,
    SR_WAIT_GRAVITY,
    SR_SYNC,
    SR_TURN_OVER,
    SR_SWING,
    SR_RETRY,
    SR_HANDOFF
} SelfRightStage_e;

void Control_SelfRightRequest(void);
void Control_SelfRightStop(void);
bool Control_SelfRightActive(void);
SelfRightStage_e Control_SelfRightStage(void);
#endif // CONTROL_TASK_H
