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
#define GravityAccel 9.804f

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
 * @brief the flag of bmi088 offline bench calibration mode
 *        0: DISABLE (normal competition mode: zero startup delay, uses offline constants below)
 *        1: ENABLE  (bench calibration mode inside INS_Task with 45 degC heater active:
 *                    fits warm-up temp slope + samples steady-state bias into BMI088_Info)
 */
#define IMU_Calibration_ENABLE 0U

/* BMI088 恒温控制目标温度 [°C]（高于夏季/封闭车体环境温度，确保全工况有闭环调节余量）。 */
#define IMU_TEMP_TARGET_C 40.0f

/* 离线标定得到的恒温点陀螺仪零偏 [rad/s]（在 IMU_TEMP_TARGET_C 下静止采集均值）。
 * 切换为 ±1000 dps 量程与 45 °C 恒温后，请在台架临时置 IMU_Calibration_ENABLE=1U
 * 完成一次冷启->恒温标定，将 BMI088_Info.Offsets_Gyro_X/Y/Z 抄回此处并恢复 0U。 */
#define IMU_GYRO_OFFSET_X_RAD_S -0.00158f
#define IMU_GYRO_OFFSET_Y_RAD_S -0.00299f
#define IMU_GYRO_OFFSET_Z_RAD_S -0.0018f

/* 离线标定得到的陀螺仪一阶温度-零偏斜率 [rad/s/°C]：
 *   bias(T) = Offsets_Gyro + Temp_Slope_Gyro * (T - IMU_TEMP_TARGET_C)
 * 设 0.0f 退化为纯恒温点零偏；完成冷启升温标定后可将 BMI088_Info.Temp_Slope_Gyro_X/Y/Z 填回此处。 */
#define IMU_GYRO_TEMP_SLOPE_X_RAD_S_PER_C -0.00014f
#define IMU_GYRO_TEMP_SLOPE_Y_RAD_S_PER_C -6.7528e-5f
#define IMU_GYRO_TEMP_SLOPE_Z_RAD_S_PER_C -2.3750e-5f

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
 * matching WHEEL_CONTINUOUS_TORQUE_NM = 2.0934 N*m at 10 A and robot_v2.1.xml. */
#define M3508_OUTPUT_TORQUE_PER_AMP 0.20934f

#define C620_COMMANDS_PER_AMP (16384.0f / 20.0f)

/* FDCAN3 0x211：仅在确认测量范围为双轮支路时用于在线辨识。 */
#define POWER_METER_WHEELS_ONLY 1U
#define POWER_METER_MAX_AGE_MS 5U

/* RL deployment alignment and safety constants ---------------------------*/

/* INS_Task 将 Gyro/Gravity 存储在底盘安装的 INS 坐标系中，其中
 * [0]=俯仰轴，[1]=横滚轴，[2]=偏航轴。
 * RL 策略期望右手 FLU 坐标系：
 *   [0]=横滚（+X 前），[1]=俯仰（+Y 左），[2]=偏航（+Z 上）。
 * 标准 MC-02 RFU（+X 右、+Y 前、+Z 上）-> FLU 使用 +1.0f：
 *   FLU_X = +sign * INS_Y,  FLU_Y = -sign * INS_X,  FLU_Z = INS_Z。
 * 台架检查：机头下俯时 => body_gravity[0] > 0 且 body_gyro[1] > 0。
 * 如果你的底盘上两者都反了，将 POLICY_IMU_RFU_TO_FLU_SIGN 翻转为 -1.0f。 */
#define POLICY_IMU_RFU_TO_FLU_SIGN 1.0f

/* IMU 安装偏角补偿（单位：度，右手 FLU 坐标系下对 body_gyro 与 body_gravity 同步旋转）。
 * 台架水平校验：将整机放平在水平面上，读取 Policy_Info.body_gravity[0..2]：
 *   - 理想水平值应为 [0.0, 0.0, -1.0]；
 *   - 若水平时 body_gravity[0] > 0（偏低头，如 +0.087 对应 +5°），增大 POLICY_IMU_PITCH_OFFSET_DEG；
 *   - 若水平时 body_gravity[1] > 0（偏左倾），减小 POLICY_IMU_ROLL_OFFSET_DEG（负值）。 */
#define POLICY_IMU_PITCH_OFFSET_DEG 6.0f
#define POLICY_IMU_ROLL_OFFSET_DEG 1.0f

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
 *   - 平时站立/行走/小陀螺/恢复使用 HIP_MIT_LOCAL_KD（1.0），抑制伸腿/变高度时的 14~15 Hz 横滚抖动；
 *   - 跳跃/恢复执行期间切为 HIP_MIT_JUMP_LOCAL_KD（0.0），
 *     关闭电机端附加本地阻尼（软件端切为软 PD：HIP_SOFT_KP=25.0, HIP_SOFT_KD=2.0, HIP_SOFT_PEAK_TORQUE_NM=35.0），
 *     避免双重阻尼叠加。 */
/* Recover only. Match the actuator and history envelope in the Recover recipe. */
#define RECOVER_STABLE_SECONDS 5.0f
#define RECOVER_STABLE_TILT_DEG 12.0f
#define RECOVER_STABLE_HEIGHT_ERROR 0.04f
#define RECOVER_STABLE_SPEED 0.15f
#define RECOVER_STABLE_ANGULAR_SPEED 0.4f
#define RECOVER_HIP_ACTION 8.0f
#define RECOVER_WHEEL_ACTION 6.0f
#define RECOVER_HIP_TORQUE 35.0f
#define RECOVER_BRAKE_RAD_S PI
#define RECOVER_SPEED_GAIN 10.0f
#define RECOVER_SPEED_RAD_S (3.0f * PI)
#define RECOVER_RAMP_S 0.12f
#define RECOVER_UNLOAD_QUIET_S 1.0f
#define RECOVER_TIMEOUT_S 7.0f
#define HIP_RECOVER_BLEND_S 0.10f
#define HIP_RECOVER_SLEW_NM_S 600.0f
#define HIP_MIT_LOCAL_KD 1.0f
#define HIP_MIT_JUMP_LOCAL_KD 0.0f

/* DT7 stick deadzone and Normal-mode command limits (matched to rb21_damped_hold / jump_v4 training). */
#define RC_STICK_DEADZONE 15          // 遥控器摇杆死区
#define POLICY_MAX_VX_MPS 2.0f        // 最大线速度（匹配仿真 vx_range=[-2.5, 2.5] m/s；室内调试可按需下调）
#define POLICY_MAX_YAW_RATE_RAD_S PI  // 最大角速度（位于仿真 yaw_range=[-10, 10] rad/s 内）
#define POLICY_YAW_STICK_SIGN (-1.0f) // YAW的旋转方向

/* 小陀螺模式（Chassis_Spin）训练范围：平移速度 [0, 1.5] m/s，旋转角速度 [3.5, 10.0] rad/s（rb21_damped_hold）。
 * 设正值为逆时针（+Z FLU），如需顺时针旋转将 POLICY_GYRO_YAW_RATE_RAD_S 改为负值（如 -5.0f）。 */
#define POLICY_GYRO_MAX_SPEED_MPS 1.5f
#define POLICY_GYRO_YAW_RATE_RAD_S 9.0f
#define POLICY_GYRO_VIRTUAL_YAW_RATE_RAD_S PI /* 小陀螺虚拟视角（ch0）最大转向角速度 [rad/s] */
#define POLICY_HEIGHT_MIN_M 0.15f             /* Matches BaseTaskCfg.height_range min */
#define POLICY_HEIGHT_MAX_M 0.38f             /* Matches BaseTaskCfg.height_range max */
#define POLICY_HEIGHT_DEFAULT_M 0.20f         /* Matches BaseTaskCfg.default_height (0.20 m) */
#define POLICY_HEIGHT_STEP_M 0.01f            /* Max height delta per 20 ms tick (0.50 m/s) */

/* 前后跨障允许瞬态大倾角。严重倾倒、侧倒独立计时，不受运动模式影响。 */
#define POLICY_FALL_DETECT_TILT_DEG 45.0f
#define POLICY_FALL_CONFIRM_S 0.42f
#define POLICY_FALL_SEVERE_DEG 62.0f
#define POLICY_FALL_SEVERE_S 0.08f
#define POLICY_FALL_LATERAL_S 0.16f
#define POLICY_FALL_CLEAR_DEG 35.0f
#define POLICY_RECOVER_UPRIGHT_S 0.20f
#define POLICY_RECOVER_RAMP_S 0.10f
#define POLICY_RECOVER_CROUCH_TILT_DEG 35.0f
#define POLICY_RECOVER_CROUCH_SPEED_MPS 0.20f
#define POLICY_RECOVER_CROUCH_CONFIRM_S 2.0f

/* 跳跃模式（Chassis_Jump）参数，对齐仿真 robot_v2.1（extend_then_tuck / rb21_sim2real_500mm），传感器接触确认使用实车估计：
 *   - 空闲行走阶段以固定起跳高度 0.22 m 运行 normal_tail；
 *   - 拨动遥控器拨轮 ch[4]（|Policy_NormalizeStick(ch4)| >= 0.50 上升沿）触发单次跳跃，
 *     释放回 < 0.20 后重新武装，防止长按连续起跳；
 *   - 离地与着陆融合轮端支持力估计（5 N）与 IMU 竖直加速度（自由落体约 -9.8 m/s^2），
 *     屏蔽空中收腿及机械限位撞击产生的瞬态支持力尖峰。 */
/* Wheel differential in network units per m/s, straight forward jumps only. */
#define POLICY_JUMP_CROUCH_TRIM 0.0f
#define POLICY_JUMP_THRUST_TRIM 0.0f
/* Straight forward jump only. 0 restores unmodified wheel actions (rb21_sim2real_500mm 已原生对齐实车延迟，默认关闭外部俯仰前馈以免叠加低头). */
#define POLICY_JUMP_PITCH_TRIM_GAIN 0.0f
#define POLICY_JUMP_STAND_HEIGHT_M 0.22f  /* 空闲行走、起跳准备和落地回站的机身高度目标 [m]（对齐 jump.stand_height=0.22）。 */
#define POLICY_JUMP_CROUCH_HEIGHT_M 0.13f /* 蹲底机身高度目标 [m]（对齐 50 Hz jump.crouch_height=0.13）。 */
/* Build-time only. Low jump (0) limits push-off and releases retraction earlier.
 * These are reference lengths in metres, not measured wheel clearance.
 * High profile (1) matches 50 Hz rb21_sim2real_500mm / rb21_p42_sim2real_v15 contract. */
#ifndef POLICY_JUMP_HIGH
#define POLICY_JUMP_HIGH 1
#endif
#if POLICY_JUMP_HIGH
/* Experimental high jump. Keep the existing deployment profile by default. */
#ifndef POLICY_JUMP_HIGH_50CM
#define POLICY_JUMP_HIGH_50CM 0
#endif
#if POLICY_JUMP_HIGH_50CM
#define POLICY_JUMP_EXTENSION_HEIGHT_M 0.505f
#else
#define POLICY_JUMP_EXTENSION_HEIGHT_M 0.46f /* 蹬伸期的机身高度目标，也是后续高度指令和记录值的上限 [m]（对齐 50 Hz jump.extension_height=0.46）。 */
#endif
#define POLICY_JUMP_EXT_LEG_LEN_M 0.377f      /* 伸展到位判定要求两腿长度均达到此值 [m]（0.382 - 0.005），同时检查投影、起跳状态及倾角。 */
#define POLICY_JUMP_EXT_MIN_DEPTH_M 0.374872f /* 伸展到位判定要求两腿在机体坐标系的向下投影均达到此值 [m]（sqrt(0.377^2 - 0.04^2)）。 */
#else
#define POLICY_JUMP_EXTENSION_HEIGHT_M 0.350f
#define POLICY_JUMP_EXT_LEG_LEN_M 0.340f
#define POLICY_JUMP_EXT_MIN_DEPTH_M 0.335f
#endif
#define POLICY_JUMP_CROUCH_S 0.14f                        /* 机身高度目标从站立平滑降至蹲底的斜坡时长 [s]（对齐 50 Hz jump_reference.crouch_ramp_seconds=0.14）。 */
#define POLICY_JUMP_CROUCH_TOTAL_S 0.38f                  /* 下蹲斜坡和蹲底保持的总时长 [s]，到时进入 THRUST（对齐 50 Hz jump.crouch_seconds=0.38，并用于 tail[6] 相位时长表）。 */
#define POLICY_JUMP_THRUST_TIMEOUT_S 1.0f                 /* 蹬伸阶段等待确认离地的超时 [s]，到时退出本次跳跃。 */
#define POLICY_JUMP_FLIGHT_TIMEOUT_S 1.0f                 /* 进入 FLIGHT 后等待确认触地的超时 [s]。 */
#define POLICY_JUMP_LANDING_TIMEOUT_S 1.5f                /* 进入 LAND 后等待站稳的最长时长 [s]。 */
#define POLICY_JUMP_AIRBORNE_CONFIRM_S 0.04f              /* 双轮无接触且竖直加速度低于阈值须连续满足的时长 [s]（50 Hz 对齐）。 */
#define POLICY_JUMP_COOLDOWN_S 0.6f                       /* 跳跃完成或超时重置后，重新允许触发前的等待时长 [s]。 */
#define POLICY_JUMP_TRIGGER_THRESHOLD 0.50f               /* 归一化拨轮 ch[4] 的绝对值达到此值时尝试起跳 [无量纲]。 */
#define POLICY_JUMP_TRIGGER_RELEASE 0.20f                 /* 归一化拨轮 ch[4] 的绝对值低于此值时解除触发锁存 [无量纲]。 */
#define POLICY_JUMP_TRIGGER_MAX_TILT_DEG 20.0f            /* 允许触发跳跃的最大底盘倾角 [deg]。 */
#define POLICY_JUMP_STABLE_TILT_DEG 10.02676f             /* 落地站稳判定使用的最大单轴倾角 max(|pitch|,|roll|) [deg]（50 Hz 对齐）。 */
#define POLICY_JUMP_EXT_MAX_TILT_DEG 15.0f                /* 蹬伸全伸展解锁允许的最大单轴倾角 max(|pitch|,|roll|) [deg]，避免行进前倾卡死触发。 */
#define POLICY_JUMP_CONTACT_FORCE_N 5.0f                  /* 起跳预检与离地/站稳判定使用的单轮支持力阈值 [N]。 */
#define POLICY_JUMP_AIRBORNE_AZ_MAX_M_S2 (-4.0f)          /* 双轮无接触时，竖直加速度低于此值才累计离地时间 [m/s^2]。 */
/* 收腿反转也会产生正向加速度和虚假支持力。普通接触须经过收腿窗口并连续确认。 */
#define POLICY_JUMP_TOUCHDOWN_GUARD_S 0.26f   /* 从进入 FLIGHT 开始计时 [s]（50 Hz 对齐），仅强冲击可提前触发。 */
#define POLICY_JUMP_TOUCHDOWN_CONFIRM_S 0.04f /* 50 Hz 下普通触地连续 2 个周期。 */
#define POLICY_JUMP_IMPACT_AZ_M_S2 8.0f
#define POLICY_JUMP_SEVERE_AZ_M_S2 20.0f
#define POLICY_JUMP_LANDING_STABLE_S 0.06f                 /* 落地连续稳定时长 [s]（对齐 50 Hz jump.landing_stable_seconds=0.06）。 */
#define POLICY_JUMP_TOUCHDOWN_FORCE_N 25.0f                /* 普通接触所需的单轮最小支持力 [N]。 */
#define POLICY_JUMP_TOUCHDOWN_AZ_MIN_M_S2 1.0f             /* 常规着陆判定所需的竖直加速度下限 [m/s^2]（屏蔽最高点内力反冲假触地）。 */
#define POLICY_JUMP_TOUCHDOWN_FORCE_OVERRIDE_N 120.0f      /* 强冲击着陆判定所需的单轮支持力阈值 [N]。 */
#define POLICY_JUMP_TOUCHDOWN_OVERRIDE_AZ_MIN_M_S2 (-2.0f) /* 强冲击着陆判定时的竖直加速度下限 [m/s^2]（屏蔽自由落体限位尖峰）。 */
#define POLICY_JUMP_RETRACTION_DIST_M 0.12f                /* 训练配置中的最小收腿距离 [m]。 */
#define POLICY_JUMP_RETRACTION_MARGIN_M 0.10f              /* sequence_only 生成轨迹时还要叠加的收腿余量 [m]。 */
#define POLICY_JUMP_RETRACTION_S 0.10f                     /* 内部收腿轨迹的平滑过渡时长 [s]。 */
#define POLICY_JUMP_RETRACTION_CMD_HEIGHT_M 0.135f         /* 开始迎地伸腿前发给策略的收腿高度目标 [m]（对齐 retraction_command_height=0.135）。 */
#define POLICY_JUMP_LANDING_REACH_S 0.25f                  /* 迎地伸腿过渡时长 [s]（对齐 landing_reach_seconds=0.25）。 */
#define POLICY_JUMP_REFERENCE_GRAVITY 9.804f               /* 飞行轨迹时钟使用训练配置重力值 [m/s²]（对齐 jump.gravity=9.804）。 */
#define POLICY_JUMP_MIN_FLIGHT_REF_S 0.12f                 /* 计算迎地时机时采用的飞行参考时长下限 [s]。 */
#define POLICY_JUMP_CMD_LEAD_S 0.08f                       /* 迎地高度目标的轨迹速度前馈时长 [s]。 */
#define POLICY_JUMP_LANDING_TUCK_HOLD_S 0.18f              /* 从触地高度平滑过渡到落地缓冲高度的时长 [s]（对齐仿真 landing_tuck_hold_seconds=0.18）。 */
#define POLICY_JUMP_SETTLE_S 0.12f                         /* 从落地缓冲高度平滑恢复到站立高度的时长 [s]。 */
#define POLICY_JUMP_TOUCH_HEIGHT_MIN_M 0.13f               /* 用于生成落地轨迹的触地机身高度估计下限 [m]（对齐 crouch_height=0.13，避免把较低触地高度人为抬高）。 */
#define POLICY_JUMP_LANDING_CUSHION_M 0.18f                /* 原地或低速起跳时的落地缓冲高度上限 [m]（对齐 landing_cushion_height=0.18）。 */
#define POLICY_JUMP_MOVING_CUSHION_M 0.19f                 /* 行进起跳时的落地缓冲高度上限 [m]（对齐 moving_landing_cushion_height=0.19）。 */
#define POLICY_JUMP_MOVING_CUSHION_MIN_V_MPS 0.80f         /* 蹬伸阶段记录的轮速估计达到此阈值时使用行进缓冲高度 [m/s]。 */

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
