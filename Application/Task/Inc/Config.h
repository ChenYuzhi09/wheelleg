/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : Config.c
 * @brief          : Configuare the Robot Functions
 * @author         : Yan Yuanbin
 * @date           : 2023/05/21
 * @version        : v1.0
 ******************************************************************************
 * @attention      : To be perfected
 ******************************************************************************
 */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef ROBOT_CONFIG_H
#define ROBOT_CONFIG_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "stdlib.h"
#include "string.h"
#include "math.h"

/* General physics and mathematics constants ---------------------------------*/
#define GravityAccel 9.8035f

#define Angle_to_rad 0.01745329f

#define Rad_to_angle 57.2957732f

#define PI 3.14159265358979323846f

#define RPM_TO_RAD 0.104719755f

#define RAD_TO_RPM 9.54929659f

/**
 * @brief Euler's Number
 */
#define Euler_Number 2.718281828459045f

/**
 * @brief radian system rotation degrees system , 180.f/PI
 */
#define RadiansToDegrees 57.295779513f

/**
 * @brief degrees system rotation radian system , PI/180.f
 */
#define DegreesToRadians 0.01745329251f

/* Vision reslove constants -------------------------------------------------*/

/**
 * @brief  Decision Marking mode
 *         0: select the minimum yaw armor
 *         1: select the minimum distance armor
 */
#define Yaw_Distance_Decision 0

/**
 * @brief ballistic coefficient
 * @note  17mm: 0.038
 *        42mm: 0.019
 */
#define Bullet_Coefficient 0.019f

/**
 * @brief the half width of little armor
 */
#define LittleArmor_HalfWidth 0.07f

/**
 * @brief the half width of Large armor
 */
#define LargeArmor_HalfWidth 0.1175f

/* IMU reslove constants ---------------------------------------------------*/
/**
 * @brief the flag of bmi088 Calibration
 *        0: DISABLE
 *        1: ENABLE
 */
#define IMU_Calibration_ENABLE 0U

/**
 * @brief the index of pitch angle update
 */
#define IMU_ANGLE_INDEX_PITCH 2U
/**
 * @brief the index of yaw angle update
 */
#define IMU_ANGLE_INDEX_YAW 0U
/**
 * @brief the index of roll angle update
 */
#define IMU_ANGLE_INDEX_ROLL 1U

/**
 * @brief the index of pitch gyro update
 */
#define IMU_GYRO_INDEX_PITCH 0U
/**
 * @brief the index of yaw gyro update
 */
#define IMU_GYRO_INDEX_YAW 2U
/**
 * @brief the index of roll gyro update
 */
#define IMU_GYRO_INDEX_ROLL 1U

/**
 * @brief the index of pitch accel update
 */
#define IMU_ACCEL_INDEX_PITCH 0U
/**
 * @brief the index of yaw accel update
 */
#define IMU_ACCEL_INDEX_YAW 2U
/**
 * @brief the index of roll accel update
 */
#define IMU_ACCEL_INDEX_ROLL 1U

/**
 * @brief the flag of remote control receive frame data
 * @note  0: CAN
 *        1: USART
 */
#define REMOTE_FRAME_USART_CAN 0U

/* Remote reslove constants -----------------------------------------------*/
/**
 * @brief Remote-control protocol selection.
 * @note  0: DJI DBUS
 *        1: RadioLink AT9S SBUS
 */
#define REMOTE_CONTROL_AT9S_SBUS_ENABLE 0U

/* Wheel actuator conversion (M3508 + 268/17 wheel gearbox, eta = 0.85):
 * Kt_wheel = (0.3 * 187 / 3591) * (268 / 17) * 0.85 = 0.20934 N*m/A,
 * matching WHEEL_CONTINUOUS_TORQUE_NM = 2.0934 N*m at 10 A and robot_v2.xml. */
#define M3508_OUTPUT_TORQUE_PER_AMP 0.20934f

#define C620_COMMANDS_PER_AMP (16384.0f / 20.0f)

/* RL deployment alignment and safety constants ---------------------------*/

/* INS_Task stores Gyro/Gravity in the chassis-mounted INS frame where
 * [0]=pitch axis, [1]=roll axis, [2]=yaw axis.
 * The RL policy expects right-handed FLU:
 *   [0]=roll (+X forward), [1]=pitch (+Y left), [2]=yaw (+Z up).
 * Standard MC-02 RFU (+X right, +Y forward, +Z up) -> FLU uses +1.0f:
 *   FLU_X = +sign * INS_Y,  FLU_Y = -sign * INS_X,  FLU_Z = INS_Z.
 * Bench check: tilt nose down => body_gravity[0] > 0 and body_gyro[1] > 0.
 * If both are inverted on your chassis, flip POLICY_IMU_RFU_TO_FLU_SIGN to -1.0f. */
#define POLICY_IMU_RFU_TO_FLU_SIGN 1.0f

/* IMU 安装偏角补偿（单位：度，右手 FLU 坐标系下对 body_gyro 与 body_gravity 同步旋转）。
 * 台架水平校验：将整机放平在水平面上，读取 Policy_Info.body_gravity[0..2]：
 *   - 理想水平值应为 [0.0, 0.0, -1.0]；
 *   - 若水平时 body_gravity[0] > 0（偏低头，如 +0.087 对应 +5°），增大 POLICY_IMU_PITCH_OFFSET_DEG；
 *   - 若水平时 body_gravity[1] > 0（偏左倾），减小 POLICY_IMU_ROLL_OFFSET_DEG（负值）。 */
#define POLICY_IMU_PITCH_OFFSET_DEG 3.5f
#define POLICY_IMU_ROLL_OFFSET_DEG -2.8f

/* Hardware-to-MuJoCo (+Y left axis, URDF q=0 zero) sign and offset mapping
 * in policy joint order: [0]=L_f, [1]=L_r, [2]=R_r, [3]=R_f, [4]=L_w, [5]=R_w.
 *   q_mj    = HW_MOTOR_SIGN[i] * (q_can - HW_HIP_ZERO_OFFSET_RAD[i])
 *   dq_mj   = HW_MOTOR_SIGN[i] * dq_can
 *   tau_can = HW_MOTOR_SIGN[i] * tau_mj
 * Hips: left motors align with +Y (+1) and mirrored right motors oppose +Y (-1).
 * Wheels: verified from real-vehicle obs_data.csv, left wheel forward (+X) is -1.0f
 *   and right wheel forward (+X) is +1.0f. Keep RX (Control_Task) and TX (Comm_Task)
 *   using this same sign table so wheel velocity control stays negative feedback.
 * Zero offsets default to 0.0f because the DM8009 zero matches the URDF
 * initial (q=0) leg posture (standing reads hip_default_position_rad).
 * Bench check (motors disabled):
 *   - Spin both wheels forward => joint_vel[4] > 0 and joint_vel[5] > 0.
 *   - Hold nominal standing => joint_pos[0..3] ~= {-1.8286, -0.9852, -0.9852, -1.8286}. */
#define HW_MOTOR_SIGN_INIT {1.0f, 1.0f, -1.0f, -1.0f, -1.0f, 1.0f}
#define HW_HIP_ZERO_OFFSET_RAD_INIT {-0.050f, -0.050f, 0.0f, 0.0f}

/* DM8009 电机端 MIT 模式本地阻尼系数（范围 [0, 5] N*m*s/rad，零 CAN 延迟）。
 * 在电机驱动器内部直接施加 -KD * dq 阻尼，抑制伸腿/变高度时的 14~15 Hz 横滚抖动。 */
#define HIP_MIT_LOCAL_KD 1.0f

/* DT7 stick deadzone and Normal-mode command limits (matched to training). */
#define RC_STICK_DEADZONE 15
#define POLICY_MAX_VX_MPS 1.0f
#define POLICY_MAX_YAW_RATE_RAD_S PI
#define POLICY_YAW_STICK_SIGN (-1.0f) /* Right-stick right => CW (-yaw in FLU) */
/* 小陀螺模式（Chassis_Spin）训练范围：平移速度 [0, 0.75] m/s，旋转角速度 [3.5, 6.28] rad/s。
 * 设正值为逆时针（+Z FLU），如需顺时针旋转将 POLICY_GYRO_YAW_RATE_RAD_S 改为负值（如 -5.0f）。 */
#define POLICY_GYRO_MAX_SPEED_MPS 0.75f
#define POLICY_GYRO_YAW_RATE_RAD_S 5.0f
#define POLICY_HEIGHT_MIN_M 0.20f     /* Matches BaseTaskCfg.height_range min */
#define POLICY_HEIGHT_MAX_M 0.35f     /* Matches BaseTaskCfg.height_range max */
#define POLICY_HEIGHT_DEFAULT_M 0.26f /* Matches robot_v2 profile.json rest_height */
#define POLICY_HEIGHT_STEP_M 0.005f   /* Max height delta per 20 ms tick (0.25 m/s) */

/* 自动跌倒检测与恢复自动交接阈值（在 Normal 模式武装态自动运行，无需手动切模式）：
 *   - 倾角超过 POLICY_FALL_DETECT_TILT_DEG（45°）并持续 POLICY_FALL_CONFIRM_S（0.16 s），
 *     或刚上电武装时已倾倒超过该角度，即无缝切入 Recover；
 *   - 恢复过程中先按 recovery_tail() 的标准 5 s 稳定条件（含双轮支持力判据）交回 Normal；
 *   - 若前趴/翻倒翻正后稳定在低蹲姿（倾角 <= 35°、双轮着地、速度平稳持续 2.0 s），
 *     也自动无缝交回 Normal 完成最终站起。 */
#define POLICY_FALL_DETECT_TILT_DEG 45.0f
#define POLICY_FALL_CONFIRM_S 0.16f
#define POLICY_RECOVER_CROUCH_TILT_DEG 35.0f
#define POLICY_RECOVER_CROUCH_SPEED_MPS 0.20f
#define POLICY_RECOVER_CROUCH_CONFIRM_S 2.0f

/* Common function definitions ------------------------------------------*/
/**
 * @brief Clamp a variable to the range [min, max].
 */
#define VAL_LIMIT(x, min, max) \
  do                           \
  {                            \
    if ((x) > (max))           \
    {                          \
      (x) = (max);             \
    }                          \
    else if ((x) < (min))      \
    {                          \
      (x) = (min);             \
    }                          \
  } while (0U)

/**
 * @brief Avoid division by zero by replacing a zero divisor with 1e-6f.
 */
static inline float SafeDiv(float dividend, float divisor)
{
  return dividend / (divisor == 0.0f ? 1e-6f : divisor);
}

/**
 * @brief  transform the bit8 to int16
 */
static inline int16_t bit8TObit16(uint8_t change_info[2])
{
  union
  {
    int16_t bit16;
    uint8_t byte[2];
  } u16val;

  u16val.byte[0] = change_info[0];
  u16val.byte[1] = change_info[1];

  return u16val.bit16;
}

/**
 * @brief  transform the bit16 to bit8
 */
static inline uint8_t bit16TObit8(uint8_t Index_need, uint16_t bit16)
{
  union
  {
    uint16_t bit16;
    uint8_t byte[2];
  } u16val;

  u16val.bit16 = bit16;
  return u16val.byte[Index_need];
}

/**
 * @brief  transform the bit8 to bit32
 */
static inline uint32_t bit8TObit32(uint8_t change_info[4])
{
  union
  {
    uint32_t bit32;
    uint8_t byte[4];
  } u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

  return u32val.bit32;
}

/**
 * @brief  transform the bit32 to bit8
 */
static inline uint8_t bit32TObit8(uint8_t Index_need, uint32_t bit32)
{
  union
  {
    uint32_t bit32;
    uint8_t byte[4];
  } u32val;

  u32val.bit32 = bit32;

  return u32val.byte[Index_need];
}

static inline uint64_t bit8TObit64(uint8_t change_info[8])
{
  union
  {
    uint64_t bit64;
    uint8_t byte[8];
  } u64val;

  u64val.byte[0] = change_info[0];
  u64val.byte[1] = change_info[1];
  u64val.byte[2] = change_info[2];
  u64val.byte[3] = change_info[3];
  u64val.byte[4] = change_info[4];
  u64val.byte[5] = change_info[5];
  u64val.byte[6] = change_info[6];
  u64val.byte[7] = change_info[7];
  return u64val.bit64;
}

/**
 * @brief  transform the bit8 to float32
 */
static inline float bit8TOfloat32(uint8_t change_info[4])
{
  union
  {
    float float32;
    uint8_t byte[4];
  } u32val;

  u32val.byte[0] = change_info[0];
  u32val.byte[1] = change_info[1];
  u32val.byte[2] = change_info[2];
  u32val.byte[3] = change_info[3];

  return u32val.float32;
}

#endif
