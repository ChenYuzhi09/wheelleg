#include "Policy_Task.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Detect_Task.h"
#include "cmsis_os.h"
#include "Task_Config.h"
#include "policy_firmware.h"
#include "cube_ai.h"
#include "remote_control.h"
#include "INS_Task.h"
#include "motor.h"
#include <string.h>
#include "Config.h"

static float previous_action[ACTION_DIM] = {0};
static bool policy_action_valid;
static TickType_t policy_action_tick;
static recovery_state policy_recovery_state;
static float policy_crouch_stable_s;
static bool policy_gyro_ref_valid;
static float policy_gyro_ref_yaw;
static Chassis_Mode_e policy_last_mode = Chassis_Off;

typedef struct
{
    float speed;   /* 小陀螺平移合速度幅值 [m/s] */
    float heading; /* 小陀螺参考系下平移方向角 [rad] */
    float yaw;     /* 底盘相对进入小陀螺时刻的偏航角 [rad] */
} Policy_GyroCmd_t;

static void Policy_Init(void);
static void Policy_ResetRuntimeState(void);
static float Policy_NormalizeStick(int16_t raw);
static void Policy_ApplyImuMountTrim(float vec[3]);
static bool Policy_Observation_Update(bool integrate_commands, bool gyro_mode, Policy_GyroCmd_t *gyro_cmd);
static CubeAi_Status RunPolicy(
    const float command[3], float height_target_m,
    const float body_gyro[3], const float body_gravity[3],
    const float joint_pos[6], const float joint_vel[6],
    const float tail[7], float action[ACTION_DIM]);

Policy_Info_Typedef Policy_Info;

/* 函数签名与 freertos.c 中的 extern 声明（`void const *argument`）一致。 */
void Policy_Task(void const *argument)
{
    (void)argument;
    Policy_Init();
    CubeAi_Status status = CubeAi_Init();
    if (status != CUBE_AI_OK)
    {
        Policy_ResetRuntimeState();
        vTaskDelete(NULL);
        return;
    }

    TickType_t last_wake = xTaskGetTickCount();
    float action[ACTION_DIM];

    for (;;)
    {
        taskENTER_CRITICAL();
        const bool rc_online = !remote_ctrl.rc_lost;
        taskEXIT_CRITICAL();

        /* 仅当 Comm_Task 已武装底盘（启动中或已激活）且遥控在线时，才运行闭环推理。
         * 始终将 IMU/关节传感器数据刷新到 Policy_Info 中，
         * 以便即使电机处于 OFF 状态也能进行台架验证。 */
        const bool armed = Comm_IsPolicyArmed() && rc_online;
        const Chassis_Mode_e active_mode = armed ? Comm_GetActiveMode() : Chassis_Off;

        /* 先刷新最新 IMU 重力、偏航角与关节反馈。
         * 处于恢复态时不积分遥控指令（保持速度=0、高度=0.26 m）；
         * 处于 Chassis_Spin（小陀螺）且未恢复时，按进入小陀螺时刻的朝向作为平移参考系。 */
        const bool gyro_active = armed && !policy_recovery_state.active && (active_mode == Chassis_Spin);
        if (!gyro_active)
        {
            policy_gyro_ref_valid = false;
        }
        Policy_GyroCmd_t gyro_cmd = {0.0f, 0.0f, 0.0f};
        const bool sensors_fresh = Policy_Observation_Update(armed && !policy_recovery_state.active,
                                                             gyro_active, &gyro_cmd);
        const bool run_policy = armed && sensors_fresh;

        if (run_policy)
        {
            /* 1. 从 Detect_Task 读取跌倒检测结果（以及预留的手动 Chassis_Recover 入口）：
             *    - 无论在 Normal 还是小陀螺模式下跌倒，Detect_IsFallen() 均置 true，
             *      此处直接无缝切入 Recover（不清空 previous_action，无力矩跳变）。 */
            if (!policy_recovery_state.active)
            {
                const bool manual_enter = (active_mode == Chassis_Recover) && (policy_last_mode != Chassis_Recover);
                if (manual_enter || Detect_IsFallen())
                {
                    recovery_begin(&policy_recovery_state);
                    policy_crouch_stable_s = 0.0f;
                    policy_gyro_ref_valid = false;
                    /* 切入 Recover 当帧即清零速度并回归标称高度 0.26 m，与训练约定一致。 */
                    Policy_Info.command[0] = 0.0f;
                    Policy_Info.command[1] = 0.0f;
                    Policy_Info.command[2] = 0.0f;
                    Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
                }
            }

            /* 2. 生成当前周期的策略尾标 tail[7]：
             *    - 恢复中调用 recovery_tail()（基于双轮支持力估计与 5 s 稳定判据自动交回 Normal）；
             *    - 若前趴/翻倒翻正后稳定在低蹲姿（<=35°、双轮着地、速度平稳满 2.0 s），也自动交回 Normal；
             *    - 小陀螺模式（Chassis_Spin）调用 gyro_tail()，支持原地旋转与旋转平移；
             *    - 其余激活态使用 normal_tail()。 */
            float tail[7];
            if (policy_recovery_state.active)
            {
                float wheel_force[2] = {0.0f, 0.0f};
                float base_height_m = 0.0f;
                const bool support_ok = Control_ReadRecoveryFeedback(wheel_force, &base_height_m);
                const float height_error = support_ok ? (base_height_m - POLICY_HEIGHT_DEFAULT_M) : 1.0f;
                const float speed = fabsf(0.5f * (Policy_Info.joint_vel[4] + Policy_Info.joint_vel[5]) * WHEEL_RADIUS_M);
                const float gx = Policy_Info.body_gyro[0];
                const float gy = Policy_Info.body_gyro[1];
                const float gz = Policy_Info.body_gyro[2];
                const float angular_speed = sqrtf(gx * gx + gy * gy + gz * gz);

                recovery_tail(&policy_recovery_state, tail, CONTROL_PERIOD_S,
                              Policy_Info.body_gravity[2], wheel_force,
                              height_error, speed, angular_speed);

                if (policy_recovery_state.active)
                {
                    const bool wheels_on_ground = support_ok &&
                                                  wheel_force[0] > WHEEL_CONTACT_THRESHOLD &&
                                                  wheel_force[1] > WHEEL_CONTACT_THRESHOLD;
                    const bool crouch_stable =
                        wheels_on_ground &&
                        (-Policy_Info.body_gravity[2]) >= cosf(POLICY_RECOVER_CROUCH_TILT_DEG * DegreesToRadians) &&
                        speed <= POLICY_RECOVER_CROUCH_SPEED_MPS &&
                        angular_speed <= RECOVER_STABLE_ANGULAR_SPEED;
                    policy_crouch_stable_s = crouch_stable ? (policy_crouch_stable_s + CONTROL_PERIOD_S) : 0.0f;
                    if (policy_crouch_stable_s >= POLICY_RECOVER_CROUCH_CONFIRM_S - 1.0e-5f)
                    {
                        policy_recovery_state.active = false;
                        policy_recovery_state.stable_seconds = 0.0f;
                        policy_crouch_stable_s = 0.0f;
                        normal_tail(tail);
                    }
                }
                else
                {
                    policy_crouch_stable_s = 0.0f;
                }
            }
            else if (gyro_active)
            {
                policy_crouch_stable_s = 0.0f;
                gyro_tail(tail, gyro_cmd.speed, gyro_cmd.heading, gyro_cmd.yaw);
            }
            else
            {
                policy_crouch_stable_s = 0.0f;
                normal_tail(tail);
            }

            status = RunPolicy(
                Policy_Info.command,
                Policy_Info.height_target_m,
                Policy_Info.body_gyro,
                Policy_Info.body_gravity,
                Policy_Info.joint_pos,
                Policy_Info.joint_vel,
                tail,
                action);
            policy_last_mode = active_mode;
        }
        else
        {
            /* 在失能/故障状态下清除 previous_action、恢复状态和命令，
             * 以免陈旧历史在重新使能时泄漏进第一个策略周期。 */
            status = CUBE_AI_RUNTIME_ERROR;
            Policy_ResetRuntimeState();
        }

        taskENTER_CRITICAL();
        policy_action_valid = run_policy && status == CUBE_AI_OK;
        if (policy_action_valid)
        {
            memcpy(Policy_Info.action, action, sizeof Policy_Info.action);
            policy_action_tick = xTaskGetTickCount();
        }
        else
        {
            memset(Policy_Info.action, 0, sizeof Policy_Info.action);
        }
        taskEXIT_CRITICAL();

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POLICY_PERIOD_MS));
    }
}

bool Policy_ReadLatestAction(float action[ACTION_DIM])
{
    taskENTER_CRITICAL();
    const TickType_t age = xTaskGetTickCount() - policy_action_tick;
    const bool valid = policy_action_valid && age < pdMS_TO_TICKS(POLICY_ACTION_TIMEOUT_MS);
    if (valid)
    {
        memcpy(action, Policy_Info.action, sizeof Policy_Info.action);
    }
    taskEXIT_CRITICAL();
    return valid;
}

static void Policy_Init(void)
{
    memset(&Policy_Info, 0, sizeof Policy_Info);
    Policy_ResetRuntimeState();
}

static void Policy_ResetRuntimeState(void)
{
    memset(previous_action, 0, sizeof previous_action);
    memset(Policy_Info.previous_action, 0, sizeof Policy_Info.previous_action);
    memset(Policy_Info.command, 0, sizeof Policy_Info.command);
    policy_recovery_state.active = false;
    policy_recovery_state.stable_seconds = 0.0f;
    policy_crouch_stable_s = 0.0f;
    policy_gyro_ref_valid = false;
    policy_gyro_ref_yaw = 0.0f;
    policy_last_mode = Chassis_Off;
    /* 与 Policy_Observation_Update() 未武装分支保持一致，默认回到标称站立高度 (0.26 m)。 */
    Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
    normal_tail(Policy_Info.tail);
}

static float Policy_NormalizeStick(int16_t raw)
{
    /* 应用对称中心死区，使 DT7 中位抖动不会妨碍
     * 进入策略训练过的站立死区，也不会导致 height_target_m 漂移。 */
    if (raw >= -RC_STICK_DEADZONE && raw <= RC_STICK_DEADZONE)
    {
        return 0.0f;
    }
    const float span = 660.0f - (float)RC_STICK_DEADZONE;
    const float shifted = (raw > 0) ? (float)(raw - RC_STICK_DEADZONE)
                                    : (float)(raw + RC_STICK_DEADZONE);
    return clamp(shifted / span, -1.0f, 1.0f);
}

static void Policy_ApplyImuMountTrim(float vec[3])
{
    /* 将 IMU 安装坐标系（FLU）中的 3D 向量（角速度或重力方向）同步旋转到真实底盘水平 FLU 系：
     * 先绕 +Y 旋转 pitch（消除水平时的 body_gravity[0] 偏置），再绕 +X 旋转 roll（消除 body_gravity[1] 偏置）。 */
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

static bool Policy_Observation_Update(bool integrate_commands, bool gyro_mode, Policy_GyroCmd_t *gyro_cmd)
{
    int16_t ch0 = 0;
    int16_t ch2 = 0;
    int16_t ch3 = 0;
    int16_t ch4 = 0;
    float ins_gyro[3];
    float ins_gravity[3];
    float ins_yaw_rad = 0.0f;

    /* 以原子方式快照遥控通道和 1 kHz INS 输出，以避免撕裂读取。 */
    taskENTER_CRITICAL();
    ch0 = remote_ctrl.DT7_rc.ch[0];
    ch2 = remote_ctrl.DT7_rc.ch[2];
    ch3 = remote_ctrl.DT7_rc.ch[3];
    ch4 = remote_ctrl.DT7_rc.ch[4];
    memcpy(ins_gyro, INS_Info.Gyro, sizeof ins_gyro);
    memcpy(ins_gravity, INS_Info.Gravity, sizeof ins_gravity);
    ins_yaw_rad = INS_Info.Angle[IMU_ANGLE_INDEX_YAW];
    taskEXIT_CRITICAL();

    if (integrate_commands && gyro_mode)
    {
        /* 小陀螺模式：锁定刚进入小陀螺时的底盘朝向作为操作者参考系（+X 前，+Y 左）。
         * 左摇杆 ch3（前后）与 ch2（左右）在参考系中给出平移速度（限幅 0.75 m/s），
         * 再按相对偏航角 rel_yaw 旋转到当前旋转中的车体系（匹配 GYRO_BODY_VELOCITY_OBSERVATION=1）。 */
        if (!policy_gyro_ref_valid)
        {
            policy_gyro_ref_yaw = ins_yaw_rad;
            policy_gyro_ref_valid = true;
        }
        const float rel_yaw = ins_yaw_rad - policy_gyro_ref_yaw;

        float vx_ref = Policy_NormalizeStick(ch3) * POLICY_GYRO_MAX_SPEED_MPS;
        float vy_ref = -Policy_NormalizeStick(ch2) * POLICY_GYRO_MAX_SPEED_MPS;
        float speed = sqrtf(vx_ref * vx_ref + vy_ref * vy_ref);
        if (speed > POLICY_GYRO_MAX_SPEED_MPS)
        {
            const float scale = POLICY_GYRO_MAX_SPEED_MPS / speed;
            vx_ref *= scale;
            vy_ref *= scale;
            speed = POLICY_GYRO_MAX_SPEED_MPS;
        }
        const float heading = (speed > 1.0e-4f) ? atan2f(vy_ref, vx_ref) : 0.0f;
        const float cy = cosf(rel_yaw);
        const float sy = sinf(rel_yaw);

        Policy_Info.command[0] = cy * vx_ref + sy * vy_ref;
        Policy_Info.command[1] = -sy * vx_ref + cy * vy_ref;
        Policy_Info.command[2] = POLICY_GYRO_YAW_RATE_RAD_S;
        Policy_Info.height_target_m -= Policy_NormalizeStick(ch4) * POLICY_HEIGHT_STEP_M;
        VAL_LIMIT(Policy_Info.height_target_m, POLICY_HEIGHT_MIN_M, POLICY_HEIGHT_MAX_M);

        if (gyro_cmd != NULL)
        {
            gyro_cmd->speed = speed;
            gyro_cmd->heading = heading;
            gyro_cmd->yaw = rel_yaw;
        }
    }
    else if (integrate_commands)
    {
        /* 普通模式命令向量（vx、vy=0、偏航角速度）以及训练高度范围 [0.20, 0.35] m。 */
        Policy_Info.command[0] = Policy_NormalizeStick(ch3) * POLICY_MAX_VX_MPS;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = POLICY_YAW_STICK_SIGN * Policy_NormalizeStick(ch0) * POLICY_MAX_YAW_RATE_RAD_S;
        Policy_Info.height_target_m -= Policy_NormalizeStick(ch4) * POLICY_HEIGHT_STEP_M;
        VAL_LIMIT(Policy_Info.height_target_m, POLICY_HEIGHT_MIN_M, POLICY_HEIGHT_MAX_M);
    }
    else
    {
        Policy_Info.command[0] = 0.0f;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = 0.0f;
        Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
    }

    /* 将 INS 坐标系（[0]=俯仰轴，[1]=横滚轴，[2]=偏航轴）变换到
     * 策略使用的右手 FLU 机体坐标系（[0]=横滚/+X 前，[1]=俯仰/+Y 左，[2]=偏航/+Z 上）。
     * 台架符号验证参见 Config.h 中的 POLICY_IMU_RFU_TO_FLU_SIGN。 */
    Policy_Info.body_gyro[0] = POLICY_IMU_RFU_TO_FLU_SIGN * ins_gyro[1];
    Policy_Info.body_gyro[1] = -POLICY_IMU_RFU_TO_FLU_SIGN * ins_gyro[0];
    Policy_Info.body_gyro[2] = ins_gyro[2];

    Policy_Info.body_gravity[0] = POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[1];
    Policy_Info.body_gravity[1] = -POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[0];
    Policy_Info.body_gravity[2] = ins_gravity[2];

    /* 补偿 IMU 安装俯仰/横滚偏角，使底盘水平时 body_gravity 为 [0, 0, -1]。 */
    Policy_ApplyImuMountTrim(Policy_Info.body_gyro);
    Policy_ApplyImuMountTrim(Policy_Info.body_gravity);

    return Control_ReadJointFeedback(Policy_Info.joint_pos, Policy_Info.joint_vel);
}

static CubeAi_Status RunPolicy(
    const float command[3], float height_target_m,
    const float body_gyro[3], const float body_gravity[3],
    const float joint_pos[6], const float joint_vel[6],
    const float tail[7], float action[ACTION_DIM])
{
    float observation[ACTOR_DIM];

    memcpy(Policy_Info.tail, tail, sizeof Policy_Info.tail);
    memcpy(Policy_Info.previous_action, previous_action, sizeof Policy_Info.previous_action);

    policy_observation(observation, command, height_target_m,
                       body_gyro, body_gravity,
                       joint_pos, joint_vel, previous_action, NULL, tail);

    const CubeAi_Input input[] = {{observation, sizeof observation}};
    const CubeAi_Output output[] = {{action, ACTION_DIM * sizeof(float)}};
    CubeAi_Status status = CubeAi_Run(input, 1, output, 1);

    if (status == CUBE_AI_OK)
    {
        for (size_t i = 0; i < ACTION_DIM; ++i)
        {
            if (!isfinite(action[i]))
            {
                return CUBE_AI_RUNTIME_ERROR;
            }
        }
        memcpy(previous_action, action, sizeof previous_action);
        memcpy(Policy_Info.previous_action, previous_action, sizeof Policy_Info.previous_action);
    }
    return status;
}
