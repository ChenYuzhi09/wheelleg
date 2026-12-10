/**
 ******************************************************************************
 * @file           : Control_Task.c
 * @brief          : Control task
 * @author         : GrassFan Wang
 * @date           : 2025/01/22
 * @version        : v2.1
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/

#include "cmsis_os.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Policy_Task.h"
#include "Task_Config.h"
#include "Config.h"
#include "motor.h"
#include "wheelleg_chassis.h"
#include "INS_Task.h"

/* Hardware-to-MuJoCo (+Y left axis, URDF q=0) alignment tables configured in Config.h. */
const float Control_MotorSign[ACTION_DIM] = HW_MOTOR_SIGN_INIT;
const float Control_HipZeroOffsetRad[4] = HW_HIP_ZERO_OFFSET_RAD_INIT;

static bool control_torque_valid;
static uint32_t control_generation;
static TickType_t control_torque_tick;
static SupportForceHistory_t support_history;

Control_SupportForce_Typedef Control_SupportForce;

static void Control_SupportForce_Init(void);
static void Control_SupportForce_Update(void);

void Control_Task(void const *argument)
{
    (void)argument;
    Control_SupportForce_Init();
    TickType_t last_wake = xTaskGetTickCount();
    float action[ACTION_DIM];
    float position[ACTION_DIM];
    float velocity[ACTION_DIM];

    for (;;)
    {
        /* 每周期更新轮端法向支持力估计与离地检测（内部按 2 ms 节拍执行差分，与 DM8009 反馈率一致）。 */
        Control_SupportForce_Update();

        float torque[ACTION_DIM] = {0};
        /* Only compute closed-loop torques while Comm_Task has armed the chassis
         * and both policy actions and all 6 motor feedbacks are fresh and fault-free. */
        const uint32_t generation = Policy_GetGeneration();
        bool valid = Comm_IsPolicyArmed() &&
                     Policy_ReadLatestAction(action) &&
                     Control_ReadJointFeedback(position, velocity);
        if (valid)
        {
            Wheelleg_MotorTorque(torque, action, position, velocity);
            /* Reject any non-finite torque before publishing to CAN TX. */
            for (size_t i = 0; i < ACTION_DIM; ++i)
            {
                if (!isfinite(torque[i]))
                {
                    memset(torque, 0, sizeof torque);
                    valid = false;
                    break;
                }
            }
        }

        taskENTER_CRITICAL();
        valid = valid && Policy_GetState() == POLICY_RUNNING && generation == Policy_GetGeneration();
        if (!valid) memset(torque, 0, sizeof torque);
        control_generation = generation;
        memcpy(Policy_Info.torque, torque, sizeof Policy_Info.torque);
        control_torque_valid = valid;
        control_torque_tick = xTaskGetTickCount();
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}

bool Control_ReadJointFeedback(float position[ACTION_DIM], float velocity[ACTION_DIM])
{
    bool fresh = true;
    taskENTER_CRITICAL();
    const uint32_t now_ms = HAL_GetTick();
    for (size_t i = 0; i < 4; ++i)
    {
        /* Convert physical DM8009 shaft angle/speed to MuJoCo +Y / URDF-zero coordinates
         * used by the wheelleg observer and torque controller. */
        position[i] = Control_MotorSign[i] *
                      (Hip_Motor[i].Data.Position - Control_HipZeroOffsetRad[i]);
        velocity[i] = Control_MotorSign[i] * Hip_Motor[i].Data.Velocity;

        /* Require initialized, fresh feedback and no DM8009 hardware fault (State >= 0x8:
         * over-voltage, under-voltage, over-current, over-temp, comm loss, or overload). */
        fresh = fresh && Hip_Motor[i].Data.Initlized &&
                Hip_Motor[i].Data.State < 8U &&
                now_ms - Hip_Motor[i].Data.LastFeedbackMs < MOTOR_FEEDBACK_TIMEOUT_MS;
    }

    for (size_t i = 0; i < 2; ++i)
    {
        /* Convert physical C620/M3508 wheel output-shaft angle/speed to MuJoCo +Y sign
         * (positive = robot rolling forward). */
        position[4 + i] = Control_MotorSign[4 + i] * (Wheel_Motor[i].Data.Angle * Angle_to_rad);
        velocity[4 + i] = Control_MotorSign[4 + i] * (Wheel_Motor[i].Data.Velocity * RPM_TO_RAD);
        fresh = fresh && Wheel_Motor[i].Data.Initlized &&
                now_ms - Wheel_Motor[i].Data.LastFeedbackMs < MOTOR_FEEDBACK_TIMEOUT_MS;
    }
    taskEXIT_CRITICAL();
    return fresh;
}

bool Control_ReadLatestTorque(float torque[ACTION_DIM])
{
    taskENTER_CRITICAL();
    const TickType_t age = xTaskGetTickCount() - control_torque_tick;
    const bool valid = control_torque_valid && Policy_GetState() == POLICY_RUNNING &&
                       control_generation == Policy_GetGeneration() && age < pdMS_TO_TICKS(CONTROL_TORQUE_TIMEOUT_MS);
    if (valid)
    {
        memcpy(torque, Policy_Info.torque, sizeof Policy_Info.torque);
    }
    taskEXIT_CRITICAL();
    return valid;
}

static float Support_WrapPi(float angle)
{
    if (!isfinite(angle))
    {
        return NAN;
    }
    angle = fmodf(angle + PI, 2.0f * PI);
    if (angle < 0.0f)
    {
        angle += 2.0f * PI;
    }
    return angle - PI;
}

static void Support_ApplyImuMountTrim(float vec[3])
{
    const float pitch_rad = POLICY_IMU_PITCH_OFFSET_DEG * DegreesToRadians;
    const float roll_rad = POLICY_IMU_ROLL_OFFSET_DEG * DegreesToRadians;

    if (pitch_rad != 0.0f)
    {
        const float cp = cosf(pitch_rad);
        const float sp = sinf(pitch_rad);
        const float x = vec[0];
        const float z = vec[2];
        vec[0] = cp * x + sp * z;
        vec[2] = -sp * x + cp * z;
    }

    if (roll_rad != 0.0f)
    {
        const float cr = cosf(roll_rad);
        const float sr = sinf(roll_rad);
        const float y = vec[1];
        const float z = vec[2];
        vec[1] = cr * y - sr * z;
        vec[2] = sr * y + cr * z;
    }
}

/* 同轴五连杆正运动学与解析雅可比（L5 = 0，+x 向前，+y 向下；
 * J 两行依次对应 [L0_dot, Psi_Dot]，两列依次对应 [前髋 alpha1, 后髋 alpha2]）。 */
static uint8_t Support_SolveVirtualLeg(SupportVirtualLeg_t *leg,
                                       float alpha1_front, float alpha2_rear,
                                       float alpha1_dot, float alpha2_dot)
{
    const uint8_t was_valid = leg->valid;
    leg->valid = 0U;
    leg->Alpha1_B_Calf = alpha1_front;
    leg->Alpha2_A_Thigh = alpha2_rear;

    const float c_x = SUPPORT_LINK_ACTIVE_M * cosf(alpha2_rear);
    const float c_y = SUPPORT_LINK_ACTIVE_M * sinf(alpha2_rear);
    const float d_x = SUPPORT_LINK_ACTIVE_M * cosf(alpha1_front);
    const float d_y = SUPPORT_LINK_ACTIVE_M * sinf(alpha1_front);
    const float cd_x = d_x - c_x;
    const float cd_y = d_y - c_y;
    const float cd = sqrtf(cd_x * cd_x + cd_y * cd_y);

    if (!isfinite(cd) || cd < SUPPORT_GEOMETRY_EPS ||
        cd > 2.0f * SUPPORT_LINK_PASSIVE_M - SUPPORT_GEOMETRY_EPS)
    {
        goto invalid_geometry;
    }

    const float along = 0.5f * cd;
    const float height_sq = SUPPORT_LINK_PASSIVE_M * SUPPORT_LINK_PASSIVE_M - along * along;
    if (!isfinite(height_sq) || height_sq <= SUPPORT_GEOMETRY_EPS)
    {
        goto invalid_geometry;
    }
    const float height = sqrtf(height_sq);
    const float chord_x = 0.5f * (c_x + d_x);
    const float chord_y = 0.5f * (c_y + d_y);

    /* 固定实体腿装配支路：cross(D - C, E - C) > 0。 */
    const float x_c = chord_x - height * cd_y / cd;
    const float y_c = chord_y + height * cd_x / cd;
    const float length_sq = x_c * x_c + y_c * y_c;
    if (!isfinite(length_sq) || length_sq < SUPPORT_GEOMETRY_EPS)
    {
        goto invalid_geometry;
    }
    const float length = sqrtf(length_sq);

    leg->Alpha3_B_Passive = atan2f(y_c - d_y, x_c - d_x);
    leg->Alpha4_A_Passive = atan2f(y_c - c_y, x_c - c_x);
    leg->Psi = atan2f(y_c, x_c);

    const float denominator = sinf(leg->Alpha3_B_Passive - leg->Alpha4_A_Passive);
    if (!isfinite(denominator) || fabsf(denominator) < SUPPORT_GEOMETRY_EPS)
    {
        goto invalid_geometry;
    }

    leg->J[0][0] = -SUPPORT_LINK_ACTIVE_M * sinf(alpha1_front - leg->Alpha3_B_Passive) *
                   sinf(leg->Psi - leg->Alpha4_A_Passive) / denominator;
    leg->J[0][1] = SUPPORT_LINK_ACTIVE_M * sinf(alpha2_rear - leg->Alpha4_A_Passive) *
                   sinf(leg->Psi - leg->Alpha3_B_Passive) / denominator;
    leg->J[1][0] = -SUPPORT_LINK_ACTIVE_M * sinf(alpha1_front - leg->Alpha3_B_Passive) *
                   cosf(leg->Psi - leg->Alpha4_A_Passive) / (length * denominator);
    leg->J[1][1] = SUPPORT_LINK_ACTIVE_M * sinf(alpha2_rear - leg->Alpha4_A_Passive) *
                   cosf(leg->Psi - leg->Alpha3_B_Passive) / (length * denominator);

    if (!isfinite(leg->J[0][0]) || !isfinite(leg->J[0][1]) ||
        !isfinite(leg->J[1][0]) || !isfinite(leg->J[1][1]))
    {
        goto invalid_geometry;
    }

    const float raw_length_rate = leg->J[0][0] * alpha1_dot + leg->J[0][1] * alpha2_dot;
    const float raw_angle_rate = leg->J[1][0] * alpha1_dot + leg->J[1][1] * alpha2_dot;
    leg->L0 = length;

    if (!was_valid)
    {
        leg->L0_dot = raw_length_rate;
        leg->Psi_Dot = raw_angle_rate;
    }
    else
    {
        leg->L0_dot += SUPPORT_RATE_FILTER_ALPHA * (raw_length_rate - leg->L0_dot);
        leg->Psi_Dot += SUPPORT_RATE_FILTER_ALPHA * (raw_angle_rate - leg->Psi_Dot);
    }

    leg->valid = 1U;
    return 1U;

invalid_geometry:
    leg->L0 = 0.0f;
    leg->L0_dot = 0.0f;
    leg->Psi_Dot = 0.0f;
    memset(leg->J, 0, sizeof(leg->J));
    return 0U;
}

/* 计算当前腿几何下的有符号气弹簧轴向补偿力 [N]（反馈反解时从电机轴向力中扣除该项）。 */
static float Support_GasSpringCompensation(const SupportVirtualLeg_t *leg)
{
    const float theta = PI + leg->Alpha4_A_Passive - leg->Alpha2_A_Thigh;
    const float sin_theta = sinf(theta);
    if (!leg->valid || !(leg->L0 > 0.0f) || fabsf(sin_theta) < SUPPORT_GEOMETRY_EPS)
    {
        return NAN;
    }

    const float spring_angle = theta - SUPPORT_GAS_SPRING_OFFSET_RAD;
    const float mount_product = SUPPORT_GAS_SPRING_S2_M * SUPPORT_GAS_SPRING_S3_M;
    const float spring_len_sq = SUPPORT_GAS_SPRING_S2_M * SUPPORT_GAS_SPRING_S2_M +
                                SUPPORT_GAS_SPRING_S3_M * SUPPORT_GAS_SPRING_S3_M -
                                2.0f * mount_product * cosf(spring_angle);
    if (!isfinite(spring_len_sq) || spring_len_sq <= SUPPORT_GEOMETRY_EPS)
    {
        return NAN;
    }
    const float spring_length = sqrtf(spring_len_sq);
    const float compression = (spring_length < SUPPORT_GAS_SPRING_EXT_LEN_M)
                                  ? (SUPPORT_GAS_SPRING_EXT_LEN_M - spring_length)
                                  : 0.0f;
    const float spring_force = SUPPORT_GAS_SPRING_PRELOAD_N + SUPPORT_GAS_SPRING_K_N_M * compression;
    const float ratio = leg->L0 * mount_product * sinf(spring_angle) /
                        (spring_length * SUPPORT_LINK_ACTIVE_M * SUPPORT_LINK_PASSIVE_M * sin_theta);
    const float compensation = -spring_force * ratio;
    return isfinite(compensation) ? compensation : NAN;
}

static void Control_SupportForce_Init(void)
{
    taskENTER_CRITICAL();
    memset(&Control_SupportForce, 0, sizeof(Control_SupportForce));
    taskEXIT_CRITICAL();
    memset(&support_history, 0, sizeof(support_history));
}

static void Control_SupportForce_Update(void)
{
    float ins_accel[3];
    float ins_gyro[3];
    float ins_gravity[3];
    float hip_pos[4];
    float hip_vel[4];
    float hip_torque_fb[4];
    bool hip_ok[4];
    uint32_t now_ms;

    /* 原子快照 IMU 与四路 DM8009 实际反馈（严禁代入策略指令力矩，必须使用电机实测反馈力矩）。 */
    taskENTER_CRITICAL();
    now_ms = HAL_GetTick();
    memcpy(ins_accel, INS_Info.Accel, sizeof(ins_accel));
    memcpy(ins_gyro, INS_Info.Gyro, sizeof(ins_gyro));
    memcpy(ins_gravity, INS_Info.Gravity, sizeof(ins_gravity));
    for (size_t i = 0; i < 4; ++i)
    {
        hip_pos[i] = Control_MotorSign[i] * (Hip_Motor[i].Data.Position - Control_HipZeroOffsetRad[i]);
        hip_vel[i] = Control_MotorSign[i] * Hip_Motor[i].Data.Velocity;
        hip_torque_fb[i] = Control_MotorSign[i] * Hip_Motor[i].Data.Torque;
        hip_ok[i] = Hip_Motor[i].Data.Initlized &&
                    Hip_Motor[i].Data.State < 8U &&
                    (now_ms - Hip_Motor[i].Data.LastFeedbackMs) < MOTOR_FEEDBACK_TIMEOUT_MS;
    }
    taskEXIT_CRITICAL();

    /* 1. 用 INS 同坐标系下的单位重力向下矢量 INS_Info.Gravity 与比力 INS_Info.Accel 点积，
     *    直接得到世界系竖直加速度 az [m/s^2]（已扣重力，向上为正），无需再区分四元数符号。 */
    const float g_norm_sq = ins_gravity[0] * ins_gravity[0] +
                            ins_gravity[1] * ins_gravity[1] +
                            ins_gravity[2] * ins_gravity[2];
    const bool imu_ok = isfinite(g_norm_sq) && g_norm_sq > 0.5f && g_norm_sq < 1.5f &&
                        isfinite(ins_accel[0]) && isfinite(ins_accel[1]) && isfinite(ins_accel[2]) &&
                        isfinite(ins_gyro[0]) && isfinite(ins_gyro[1]) && isfinite(ins_gyro[2]);
    const float az = imu_ok
                         ? -(ins_gravity[0] * ins_accel[0] +
                             ins_gravity[1] * ins_accel[1] +
                             ins_gravity[2] * ins_accel[2]) /
                                   sqrtf(g_norm_sq) -
                               SUPPORT_GRAVITY_M_S2
                         : 0.0f;

    /* 变换到经安装偏角补偿后的底盘 FLU 坐标系，提取俯仰角（低头为正）与俯仰角速度。 */
    float body_gyro[3] = {
        POLICY_IMU_RFU_TO_FLU_SIGN * ins_gyro[1],
        -POLICY_IMU_RFU_TO_FLU_SIGN * ins_gyro[0],
        ins_gyro[2],
    };
    float body_gravity[3] = {
        POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[1],
        -POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[0],
        ins_gravity[2],
    };
    Support_ApplyImuMountTrim(body_gyro);
    Support_ApplyImuMountTrim(body_gravity);
    const float body_pitch = imu_ok ? atan2f(body_gravity[0], -body_gravity[2]) : 0.0f;
    const float body_pitch_rate = imu_ok ? body_gyro[1] : 0.0f;

    Control_SupportForce_Typedef out;
    taskENTER_CRITICAL();
    out = Control_SupportForce;
    taskEXIT_CRITICAL();
    out.body_accel_z = az;

    /* 策略关节顺序：[0]=L_f, [1]=L_r, [2]=R_r, [3]=R_f。
     * 左腿（side=0）前/后髋为 [0]/[1]；右腿（side=1）前/后髋为 [3]/[2]。 */
    static const uint8_t front_idx[2] = {0U, 3U};
    static const uint8_t rear_idx[2] = {1U, 2U};

    for (unsigned side = 0U; side < 2U; ++side)
    {
        const uint8_t fi = front_idx[side];
        const uint8_t ri = rear_idx[side];
        const uint32_t elapsed = now_ms - support_history.previous_tick[side];

        /* 未达到 2 ms 差分间隔时保留上一帧有效输出，避免在 DM8009 同一帧反馈上重复差分。 */
        if (support_history.history_valid[side] && elapsed < SUPPORT_DIFF_MIN_MS)
        {
            continue;
        }

        const bool side_sensors_ok = imu_ok && hip_ok[fi] && hip_ok[ri];
        SupportVirtualLeg_t *leg = &support_history.leg[side];
        const uint8_t leg_ok = side_sensors_ok &&
                               Support_SolveVirtualLeg(
                                   leg,
                                   hip_pos[fi] + SUPPORT_FRONT_ANGLE_OFFSET_RAD,
                                   hip_pos[ri] + SUPPORT_REAR_ANGLE_OFFSET_RAD,
                                   hip_vel[fi],
                                   hip_vel[ri]);

        const float a = leg->J[0][0], b = leg->J[0][1];
        const float c = leg->J[1][0], d = leg->J[1][1];
        const float det = a * d - b * c;
        const float tb = hip_torque_fb[fi]; /* 前髋（B 小腿）实测反馈力矩 [N·m] */
        const float ta = hip_torque_fb[ri]; /* 后髋（A 大腿）实测反馈力矩 [N·m] */
        const float length = leg->L0;
        const float length_rate = leg->L0_dot;
        const float angle = Support_WrapPi(leg->Psi - 0.5f * PI + body_pitch);
        const float rate = leg->Psi_Dot + body_pitch_rate;
        const float compensation = leg_ok ? Support_GasSpringCompensation(leg) : NAN;

        out.leg_length[side] = length;
        out.leg_downward[side] = leg_ok ? (length * sinf(leg->Psi)) : 0.0f;
        out.leg_length_rate[side] = length_rate;
        out.swing_angle[side] = angle;
        out.swing_rate[side] = rate;

        if (!leg_ok || !isfinite(compensation) || !isfinite(det) || fabsf(det) < 1.0e-6f ||
            !isfinite(tb) || !isfinite(ta) || !isfinite(length) || length < 0.01f ||
            !isfinite(length_rate) || !isfinite(angle) || !isfinite(rate))
        {
            out.valid[side] = 0U;
            out.airborne[side] = 0U;
            support_history.history_valid[side] = 0U;
            continue;
        }

        /* 首个有效样本或间隔超过 10 ms 时，仅建立速度/时间历史起点，下一帧起再输出加速度与支持力。 */
        if (!support_history.history_valid[side] || elapsed > SUPPORT_DIFF_MAX_MS)
        {
            support_history.previous_length_rate[side] = length_rate;
            support_history.previous_swing_rate[side] = rate;
            support_history.previous_tick[side] = now_ms;
            support_history.history_valid[side] = 1U;
            out.valid[side] = 0U;
            out.airborne[side] = 0U;
            continue;
        }

        const float dt = (float)elapsed * 0.001f;
        const float length_acc = (length_rate - support_history.previous_length_rate[side]) / dt;
        const float angle_acc = (rate - support_history.previous_swing_rate[side]) / dt;
        support_history.previous_length_rate[side] = length_rate;
        support_history.previous_swing_rate[side] = rate;
        support_history.previous_tick[side] = now_ms;

        /* tau = J^T * [F, Tp]^T，显式求逆反解电机轴向力与摆矩，并扣除有符号气弹簧控制补偿。 */
        const float force = (d * tb - c * ta) / det - compensation;
        const float torque = (a * ta - b * tb) / det;
        const float cs = cosf(angle);
        const float sn = sinf(angle);

        /* 轮端竖直加速度（世界系，向上为正）与法向支持力估计 [N]。 */
        const float wheel_acc = az - length_acc * cs + 2.0f * length_rate * rate * sn +
                                length * angle_acc * sn + length * rate * rate * cs;
        const float wheel_mass = (side == 0U) ? SUPPORT_LEFT_WHEEL_MASS_KG : SUPPORT_RIGHT_WHEEL_MASS_KG;
        const float fn = force * cs - torque * sn / length +
                         wheel_mass * (SUPPORT_GRAVITY_M_S2 + wheel_acc);

        out.length_accel[side] = length_acc;
        out.swing_accel[side] = angle_acc;
        out.axial_F[side] = force;
        out.swing_Tp[side] = torque;
        out.wheel_accel_z[side] = wheel_acc;
        out.normal_force[side] = fn;
        out.valid[side] = isfinite(fn) ? 1U : 0U;
        out.airborne[side] = (out.valid[side] && fn < SUPPORT_CONTACT_THRESHOLD_N) ? 1U : 0U;
        if (!out.valid[side])
        {
            support_history.history_valid[side] = 0U;
        }
    }

    taskENTER_CRITICAL();
    Control_SupportForce = out;
    taskEXIT_CRITICAL();
}

bool Control_ReadSupportForce(float wheel_force[2], uint8_t airborne[2])
{
    Control_SupportForce_Typedef snap;
    taskENTER_CRITICAL();
    snap = Control_SupportForce;
    taskEXIT_CRITICAL();

    if (wheel_force != NULL)
    {
        wheel_force[0] = snap.normal_force[0];
        wheel_force[1] = snap.normal_force[1];
    }
    if (airborne != NULL)
    {
        airborne[0] = snap.airborne[0];
        airborne[1] = snap.airborne[1];
    }
    return (snap.valid[0] != 0U) && (snap.valid[1] != 0U);
}

bool Control_ReadRecoveryFeedback(float wheel_force[2], float *base_height_m)
{
    Control_SupportForce_Typedef snap;
    taskENTER_CRITICAL();
    snap = Control_SupportForce;
    taskEXIT_CRITICAL();

    const bool valid = (snap.valid[0] != 0U) && (snap.valid[1] != 0U);
    if (wheel_force != NULL)
    {
        wheel_force[0] = valid ? snap.normal_force[0] : 0.0f;
        wheel_force[1] = valid ? snap.normal_force[1] : 0.0f;
    }
    if (base_height_m != NULL)
    {
        /* robot_v2 几何：髋轴高于 base_link 原点 0.088 m，轮半径 0.058 m，
         * 故 base_link 离地高度 z_base = L0 * cos(swing_angle) + 0.058 - 0.088 = L0 * cos(swing) - 0.030 m。 */
        const float h_left = snap.leg_length[0] * cosf(snap.swing_angle[0]);
        const float h_right = snap.leg_length[1] * cosf(snap.swing_angle[1]);
        const float est = 0.5f * (h_left + h_right) - 0.030f;
        *base_height_m = (valid && isfinite(est)) ? est : 0.0f;
    }
    return valid;
}

bool Control_ReadJumpFeedback(Control_JumpFeedback_t *feedback)
{
    Control_SupportForce_Typedef snap;
    taskENTER_CRITICAL();
    snap = Control_SupportForce;
    taskEXIT_CRITICAL();

    const bool valid = (snap.valid[0] != 0U) && (snap.valid[1] != 0U);
    if (feedback != NULL)
    {
        if (valid)
        {
            const float c0 = cosf(snap.swing_angle[0]);
            const float c1 = cosf(snap.swing_angle[1]);
            const float est_h = 0.5f * (snap.leg_length[0] * c0 + snap.leg_length[1] * c1) - 0.030f;
            const float est_vz = 0.5f * (snap.leg_length_rate[0] * c0 + snap.leg_length_rate[1] * c1);

            feedback->wheel_force[0] = snap.normal_force[0];
            feedback->wheel_force[1] = snap.normal_force[1];
            feedback->leg_length[0] = snap.leg_length[0];
            feedback->leg_length[1] = snap.leg_length[1];
            feedback->leg_downward[0] = snap.leg_downward[0];
            feedback->leg_downward[1] = snap.leg_downward[1];
            feedback->base_height_m = isfinite(est_h) ? est_h : 0.0f;
            feedback->leg_vz_mps = isfinite(est_vz) ? est_vz : 0.0f;
            feedback->body_accel_z = isfinite(snap.body_accel_z) ? snap.body_accel_z : 0.0f;
        }
        else
        {
            memset(feedback, 0, sizeof(*feedback));
        }
    }
    return valid;
}
