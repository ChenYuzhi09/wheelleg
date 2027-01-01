#include "Policy_Task.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Detect_Task.h"
#include "cmsis_os.h"
#include "Task_Config.h"
#include "wheelleg_chassis.h"
#include "remote_control.h"
#include "INS_Task.h"
#include "pid.h"
#include "power_control.h"
#include <math.h>
#include <string.h>

#define NORMAL_FLAG_IDX 28
#define RECOVER_FLAG_IDX 31
#define WHEEL_CONTACT_THRESHOLD 5.0f

typedef struct
{
    bool active;
    float stable_seconds;
} recovery_state;

static void Policy_RecoveryBegin(recovery_state *state)
{
    state->active = true;
    state->stable_seconds = 0.0f;
}

static void Policy_RecoveryTail(recovery_state *state, float tail[7], float dt, float gravity_z,
                                const float wheel_force[2], float height_error, float speed, float angular_speed)
{
    if (state->active)
    {
        const float tilt = RECOVER_STABLE_TILT_DEG * DegreesToRadians;
        const bool stable = -gravity_z >= cosf(tilt) &&
                            wheel_force[0] > WHEEL_CONTACT_THRESHOLD &&
                            wheel_force[1] > WHEEL_CONTACT_THRESHOLD &&
                            fabsf(height_error) <= RECOVER_STABLE_HEIGHT_ERROR &&
                            speed <= RECOVER_STABLE_SPEED &&
                            angular_speed <= RECOVER_STABLE_ANGULAR_SPEED;
        state->stable_seconds = stable ? state->stable_seconds + dt : 0.0f;
        state->active = state->stable_seconds < RECOVER_STABLE_SECONDS - 1.0e-5f;
    }
    Wheelleg_NormalTail(tail);
    if (state->active)
    {
        tail[0] = 0.0f;
        tail[RECOVER_FLAG_IDX - NORMAL_FLAG_IDX] = 1.0f;
    }
}

static PowerCtrl_Follow follow_drive;
static PowerCtrl_Spin spin_drive;
static PowerCtrl_SpinExit spin_exit;

static recovery_state policy_recovery_state;
static RecoveryGuard recovery_guard;
static bool recovery_waiting;
static bool policy_self_right;
static bool policy_self_right_latched; /* 本次跌倒已触发过脚本：交 Normal 后防 Detect_IsFallen() 未清零导致立即重启 */
static float quiet_seconds;
static float handover_remaining_s;
static bool policy_gyro_ref_valid;
static float policy_gyro_ref_yaw;
static Policy_JumpState_t policy_jump;
static JumpCourse jump_course;
static float policy_yaw;
static Chassis_Mode_e policy_last_mode = Chassis_Off;
static Policy_ParkingState_t policy_parking;
static PID_Info_TypeDef policy_park_pid;
static PID_Info_TypeDef policy_yaw_pid;

static float scratch[ACTION_DIM];
static bool policy_action_valid;
static TickType_t policy_action_tick;
static bool policy_action_jump_active, policy_action_recovering, policy_action_waiting;

static void Policy_PipelineLock(void) { taskENTER_CRITICAL(); }
static void Policy_PipelineUnlock(void) { taskEXIT_CRITICAL(); }

/* Runs under the pipeline lock. Pipeline_Step passes its raw model action before
 * main post-processing; only revoke here (on NULL) and let RunPolicy publish once. */
static void Policy_PipelinePublish(const void *action)
{
    if (action != NULL)
        return;
    policy_action_valid = false;
    policy_action_jump_active = false;
    policy_action_recovering = false;
    policy_action_waiting = false;
    memset(Policy_Info.action, 0, sizeof Policy_Info.action);
    memset(Policy_Info.torque, 0, sizeof Policy_Info.torque);
}

#ifdef CUBE_AI_DEFAULT_MODEL
#define POLICY_DEFAULT_ACTIVE (&Policy_Default)
#else
#define POLICY_DEFAULT_ACTIVE NULL
#endif

static PolicyPipeline pipeline = {
    .active = POLICY_DEFAULT_ACTIVE,
    .history = Policy_Info.previous_action,
    .scratch = scratch,
    .action_bytes = sizeof scratch,
    .lock = Policy_PipelineLock,
    .unlock = Policy_PipelineUnlock,
    .publish = Policy_PipelinePublish,
};

PolicyState Policy_GetState(void) { return Pipeline_State(&pipeline); }
uint32_t Policy_GetGeneration(void) { return Pipeline_Generation(&pipeline); }
void Policy_EmergencyStop(void) { Pipeline_EmergencyStop(&pipeline); }
const PolicyDefinition *Policy_GetActive(void) { return Pipeline_Active(&pipeline); }
bool Policy_RequestSwitch(const PolicyDefinition *policy) { return Pipeline_Request(&pipeline, policy); }

bool Policy_ResetEmergency(void)
{
    if (!Comm_CanResetPolicy())
        return false;
    return Pipeline_ResetEmergency(&pipeline);
}

bool Policy_IsJumpActive(void)
{
    return policy_jump.phase != Jump_Idle;
}

static void Policy_Init(void);
static void Policy_ResetRuntimeState(void);
static float Policy_NormalizeStick(int16_t raw);
static float Policy_Smoothstep(float u);

/* At 50 Hz, adjust the forward wheel target only while pushing off.
 * Negative body Y rate is nose-up. Retain JumpCourse yaw differential
 * and leave the six motor torque envelopes to Wheelleg_MotorTorque. */
static void Policy_JumpPitchTrim(const Policy_JumpState_t *jump, float vx,
                                 float pitch_rate, float action[6])
{
    if (jump->phase != Jump_Thrust || jump->extension_reached ||
        jump->age < 0.0f || jump->age >= 0.1199f ||
        !isfinite(jump->age) || !isfinite(pitch_rate) || !isfinite(vx) ||
        vx <= 1.2f || vx > 1.501f)
        return;

    /* First 40 ms use feedforward, then compare gyro Y to the
     * extension rate envelope in rad/s at 40, 60, 80 and 100 ms. */
    static const float rate_floor[4] = {-0.98f, -0.20f, 0.30f, 0.60f};
    const unsigned tick = (unsigned)(jump->age / CONTROL_PERIOD_S + 0.5f);
    if (tick >= 6U)
        return;
#if POLICY_JUMP_HIGH && POLICY_JUMP_HIGH_50CM
    /* Last two push-off ticks only. Common sagittal hip offset in
     * joint coordinates, with mirrored motor signs. Max 0.09 rad. */
    if (tick >= 4U)
    {
        const float swing = wheelleg_clamp(-0.12f - 0.10f * pitch_rate, -0.18f, 0.0f);
        action[0] += swing;
        action[1] += swing;
        action[2] -= swing;
        action[3] -= swing;
    }
#endif
    const float trim = tick == 0U ? 0.71f : tick == 1U ? 1.00f
                                                       : wheelleg_clamp(2.79f * (rate_floor[tick - 2U] - pitch_rate), 0.0f, 0.92f);
    const float gain = wheelleg_clamp(POLICY_JUMP_PITCH_TRIM_GAIN, 0.0f, 1.0f) *
                       wheelleg_clamp((vx - 1.2f) / 0.3f, 0.0f, 1.0f);
    action[4] -= gain * trim;
    action[5] += gain * trim;
}

static float Policy_SmoothstepRate(float u, float duration);
static void Policy_Jump_Reset(bool set_cooldown, bool trigger_latched);
static bool Policy_Jump_TryTrigger(const Control_JumpFeedback_t *fb, bool fb_valid,
                                   float gravity_z, float current_height_target);
static void Policy_Jump_Step(float dt, const Control_JumpFeedback_t *fb, bool fb_valid,
                             const float gravity[3], float wheel_speed_mps);
static float Policy_Jump_HeightTarget(void);
static float Policy_Jump_StateTime(void);
static void Policy_Parking_Update(bool enabled, float command[3]);
static bool Policy_Observation_Update(bool integrate_commands, bool gyro_mode, bool jump_mode,
                                      Policy_GyroCmd_t *gyro_cmd, float *jump_trigger_out);
static CubeAi_Status RunPolicy(const PolicyFrame *frame);

Policy_Info_Typedef Policy_Info;

/* 函数签名与 freertos.c 中的 extern 声明（`void const *argument`）一致。 */
void Policy_Task(void const *argument)
{
    (void)argument;
    Policy_Init();
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        Pipeline_Init(&pipeline);
        const PolicyState pipeline_state = Policy_GetState();
        if (pipeline_state == POLICY_EMERGENCY || pipeline_state == POLICY_INIT)
        {
            Policy_ResetRuntimeState();
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POLICY_PERIOD_MS));
            continue;
        }

        taskENTER_CRITICAL();
        const bool rc_online = !remote_ctrl.rc_lost;
        taskEXIT_CRITICAL();

        /* 仅当 Comm_Task 已使能底盘（启动中或已激活）且遥控在线时，才运行闭环推理。
         * 始终将 IMU/关节传感器数据刷新到 Policy_Info 中，
         * 以便即使电机处于 OFF 状态也能进行台架验证。 */
        Chassis_Mode_e comm_mode;
        const bool armed = Comm_ReadPolicyState(&comm_mode) && rc_online;
        const Chassis_Mode_e active_mode = armed ? comm_mode : Chassis_Off;

        /* 先刷新最新 IMU 重力、偏航角与关节反馈。
         * 处于恢复态时不积分遥控指令（保持速度=0、高度=0.20 m）；
         * 处于 Chassis_Spin（小陀螺）且未恢复时，按进入小陀螺时刻的朝向作为平移参考系；
         * 处于 Chassis_Jump（跳跃）且未恢复时，空闲平地与 Follow 默认高度 0.20 m 一致，并由 ch4 触发跳跃。 */
        const bool gyro_active = armed && !policy_recovery_state.active && !policy_self_right && (active_mode == Chassis_Spin);
        const bool jump_active = armed && !policy_recovery_state.active && !policy_self_right && (active_mode == Chassis_Jump);
        if (active_mode != Chassis_Follow || policy_recovery_state.active)
            spin_exit = (PowerCtrl_SpinExit){0};
        else if (policy_last_mode == Chassis_Spin && fabsf(spin_drive.yaw_rad_s) >= 3.5f)
            spin_exit = (PowerCtrl_SpinExit){.yaw_rad_s = spin_drive.yaw_rad_s, .gyro_tail = true};
        if (!gyro_active)
        {
            spin_drive = (PowerCtrl_Spin){0};
            policy_gyro_ref_valid = false;
        }
        if (!jump_active)
        {
            jump_course = (JumpCourse){0};
            Policy_Jump_Reset(false, false);
            Policy_Info.jump_phase = (uint8_t)Jump_Idle;
        }
        Policy_GyroCmd_t gyro_cmd = {0.0f, 0.0f, 0.0f};
        float jump_trigger = 0.0f;
        const bool sensors_fresh = Policy_Observation_Update(armed && !policy_recovery_state.active && !policy_self_right,
                                                             gyro_active, jump_active,
                                                             &gyro_cmd, &jump_trigger);

        /* 翻倒自救完全由 Detect_IsFallen() 自动触发：先执行脚本化拨正/摆腿，SWING 完成后直接切回 Normal（暂不切入 RL recover）。
         * SWING 结束时倾角通常仍大于 POLICY_FALL_CLEAR_DEG(35°)，故锁存本次跌倒，待机身回正 Detect_IsFallen() 清零后才允许再次触发。 */
        const bool fallen_now = Detect_IsFallen();
        if (!armed || !fallen_now)
            policy_self_right_latched = false;
        if (armed && !policy_self_right && !policy_recovery_state.active && fallen_now && !policy_self_right_latched)
        {
            jump_course = (JumpCourse){0};
            taskENTER_CRITICAL();
            memset(Policy_Info.previous_action, 0, sizeof Policy_Info.previous_action);
            pipeline.has_history = false;
            taskEXIT_CRITICAL();
            recovery_waiting = false;
            policy_recovery_state.stable_seconds = 0.0f;
            recovery_guard = (RecoveryGuard){0};
            handover_remaining_s = 0.0f;
            policy_gyro_ref_valid = false;
            Policy_Jump_Reset(false, false);
            Policy_Info.jump_phase = (uint8_t)Jump_Idle;
            Policy_Info.command[0] = 0.0f;
            Policy_Info.command[1] = 0.0f;
            Policy_Info.command[2] = 0.0f;
            Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
            policy_self_right_latched = true;
            Control_SelfRightRequest();
            policy_self_right = true;
        }

        const bool run_policy = armed && sensors_fresh && !policy_self_right;
        /* 脚本自救期间保持 pipeline RUNNING，保证 Comm_Task 持续下发 Control_Task 的自救力矩。 */
        Pipeline_SetRunning(&pipeline, run_policy || (armed && policy_self_right));

        if (armed && policy_self_right)
        {
            (void)Policy_RecoveryBegin; /* RL recover 暂不接入，保留原入口函数避免未引用告警 */
            float tail[7];
            Wheelleg_NormalTail(tail);
            memcpy(Policy_Info.tail, tail, sizeof tail);

            if (Policy_GetState() == POLICY_RUNNING &&
                Control_SelfRightStage() == SR_HANDOFF)
            {
                /* SWING 已把双腿摆到交接窗口，直接以 Normal 策略接管（recovering=false，走正常 PD 与力矩包络）。
                 * RunPolicy 成功后再停止脚本并清指令渐入，避免交接帧清空力矩造成空窗。 */
                const PolicyFrame frame = {
                    .height = Policy_Info.height_target_m,
                    .command = Policy_Info.command,
                    .gyro = Policy_Info.body_gyro,
                    .gravity = Policy_Info.body_gravity,
                    .position = Policy_Info.joint_pos,
                    .velocity = Policy_Info.joint_vel,
                    .tail = tail,
                };
                if (RunPolicy(&frame) == CUBE_AI_OK)
                {
                    Control_SelfRightStop();
                    policy_self_right = false;
                    handover_remaining_s = POLICY_RECOVER_RAMP_S;
                }
            }
            policy_last_mode = active_mode;
        }
        else if (run_policy)
        {
            /* 1. 跌倒切入已在上方统一由 Detect_IsFallen() 触发（先走脚本化前置自救，再交回 Normal）；
             *    此处保留从恢复交接回 Normal 时的指令渐入。 */
            if (!policy_recovery_state.active && handover_remaining_s > 0.0f)
            {
                const float gain = Recovery_CommandGain(&handover_remaining_s, CONTROL_PERIOD_S);
                for (int i = 0; i < 3; ++i)
                    Policy_Info.command[i] *= gain;
                gyro_cmd.speed *= gain;
            }
            /* 跌倒切入逻辑已上移至 Detect_IsFallen() 统一入口（走前置脚本自救，SWING 后回 Normal）。 */

            if (policy_recovery_state.active)
                spin_exit = (PowerCtrl_SpinExit){0};
            if (spin_exit.yaw_rad_s != 0.0f)
                PowerCtrl_StepSpinExit(&spin_exit, Policy_Info.body_gyro[2], CONTROL_PERIOD_S);
            const bool exiting_spin = spin_exit.yaw_rad_s != 0.0f;

            /* 2. 生成当前周期的策略尾标 tail[7]：
             *    - 恢复中调用 recovery_tail()（基于双轮支持力估计与 5 s 稳定判据自动交回 Normal）；
             *    - 直立稳定时快速交接，低蹲姿保留较长确认时间；
             *    - 小陀螺模式（Chassis_Spin）调用 Wheelleg_GyroTail()，支持原地旋转与旋转平移；
             *    - 跳跃模式（Chassis_Jump）平地未起跳时以默认高度 0.20 m 运行 Wheelleg_NormalTail()，
             *      ch4 拨轮上升沿触发后进入 5 阶段跳跃状态机并调用 Wheelleg_JumpTail()；
             *    - 其余激活态使用 Wheelleg_NormalTail()。 */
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

                /* 跌倒后先全部卸力，等待连续静止 RECOVER_UNLOAD_QUIET_S (1.0 s) 后再启动起身策略，
                 * 避免跌倒瞬间或前方有障碍阻挡时带力矩硬顶翻车。 */
                if (recovery_waiting)
                {
                    float acc[3];
                    taskENTER_CRITICAL();
                    memcpy(acc, INS_Info.Accel, sizeof acc);
                    taskEXIT_CRITICAL();
                    const float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
                    const bool quiet = angular_speed <= RECOVER_STABLE_ANGULAR_SPEED &&
                                       fabsf(norm - GravityAccel) < .15f * GravityAccel;
                    quiet_seconds = quiet ? quiet_seconds + CONTROL_PERIOD_S : 0.0f;
                    recovery_waiting = quiet_seconds < RECOVER_UNLOAD_QUIET_S - 1.0e-5f;
                }
                if (recovery_waiting)
                {
                    Wheelleg_NormalTail(tail);
                    tail[0] = 0.0f;
                    tail[RECOVER_FLAG_IDX - NORMAL_FLAG_IDX] = 1.0f;
                }
                else
                {
                    Policy_RecoveryTail(&policy_recovery_state, tail, CONTROL_PERIOD_S,
                                  Policy_Info.body_gravity[2], wheel_force,
                                  height_error, speed, angular_speed);

                    if (policy_recovery_state.active)
                    {
                        const bool wheels_on_ground = support_ok &&
                                                      wheel_force[0] > WHEEL_CONTACT_THRESHOLD &&
                                                      wheel_force[1] > WHEEL_CONTACT_THRESHOLD;
                        if (RecoveryGuard_Update(&recovery_guard, wheels_on_ground,
                                                 Policy_Info.body_gravity[2],
                                                 Policy_Info.joint_vel[4] * WHEEL_RADIUS_M,
                                                 Policy_Info.joint_vel[5] * WHEEL_RADIUS_M,
                                                 angular_speed, CONTROL_PERIOD_S))
                        {
                            policy_recovery_state.active = false;
                            policy_recovery_state.stable_seconds = 0.0f;
                            Wheelleg_NormalTail(tail);
                        }
                    }
                    if (!policy_recovery_state.active)
                    {
                        handover_remaining_s = POLICY_RECOVER_RAMP_S;
                    }
                }
            }
            else if (exiting_spin)
            {
                /* 切换时不混合策略标志，也不改动 action。旋转段停止平移，
                 * 普通段重新从零渐入纵向指令。 */
                if (spin_exit.gyro_tail)
                {
                    Policy_Info.command[0] = 0.0f;
                    Policy_Info.command[1] = 0.0f;
                    Wheelleg_GyroTail(tail, 0.0f, 0.0f, policy_yaw - policy_gyro_ref_yaw);
                }
                else
                    Wheelleg_NormalTail(tail);
                Policy_Info.command[2] = spin_exit.yaw_rad_s;
            }
            else if (gyro_active)
            {
                float load, limit_mps, cut_loss;
                Control_ReadDrivePlan(&load, &limit_mps, &cut_loss);
                /* 保持恢复交接的速度渐入，并确保 gyro_tail 和车体系速度一致。 */
                Policy_Info.command[2] = PowerCtrl_ShapeSpin(&spin_drive, Policy_Info.command[2],
                                                             gyro_cmd.speed, load, cut_loss, CONTROL_PERIOD_S);
                Policy_Info.command[0] *= spin_drive.translation_scale;
                Policy_Info.command[1] *= spin_drive.translation_scale;
                gyro_cmd.speed *= spin_drive.translation_scale;
                Wheelleg_GyroTail(tail, gyro_cmd.speed, gyro_cmd.heading, gyro_cmd.yaw);
            }
            else if (jump_active)
            {
                // 首次切入 Chassis_Jump 时，若拨轮 ch4 尚未回中则先锁存，防止切模式瞬间误起跳.
                if (policy_last_mode != Chassis_Jump || handover_remaining_s > 0.0f)
                {
                    Policy_Jump_Reset(false, fabsf(jump_trigger) >= POLICY_JUMP_TRIGGER_RELEASE);
                }
                // 仅在 ch4 拨轮死区外时才允许触发跳跃，避免误触发。
                if (fabsf(jump_trigger) < POLICY_JUMP_TRIGGER_RELEASE)
                {
                    policy_jump.trigger_latched = false;
                }

                Control_JumpFeedback_t jump_fb;
                const bool jump_fb_ok = Control_ReadJumpFeedback(&jump_fb);

                if (policy_jump.phase == Jump_Idle)
                {
                    /* 空闲态推进冷却计时，并检测 ch4 上升沿触发。 */
                    Policy_Jump_Step(CONTROL_PERIOD_S, &jump_fb, jump_fb_ok,
                                     Policy_Info.body_gravity, 0.0f);
                    if (!policy_jump.trigger_latched &&
                        fabsf(jump_trigger) >= POLICY_JUMP_TRIGGER_THRESHOLD)
                    {
                        if (Policy_Jump_TryTrigger(&jump_fb, jump_fb_ok,
                                                   Policy_Info.body_gravity[2],
                                                   Policy_Info.height_target_m))
                        {
                            JumpCourse_Begin(&jump_course, policy_yaw, Policy_Info.command[2]);
                            policy_jump.trigger_latched = true;
                        }
                    }
                }
                else
                {
                    /* 跳跃进行中按 50 Hz 推进 CROUCH -> THRUST -> FLIGHT -> LAND -> IDLE。 */
                    const float wheel_speed_mps =
                        0.5f * (Policy_Info.joint_vel[4] + Policy_Info.joint_vel[5]) * WHEEL_RADIUS_M;
                    Policy_Jump_Step(CONTROL_PERIOD_S, &jump_fb, jump_fb_ok,
                                     Policy_Info.body_gravity, wheel_speed_mps);
                    if (policy_jump.phase == Jump_Idle)
                    {
                        /* 刚着陆收尾回到空闲行走，立即将高度目标复位到固定起跳站立高度 0.22 m。 */
                        Policy_Info.height_target_m = POLICY_JUMP_STAND_HEIGHT_M;
                    }
                }

                if (policy_jump.phase == Jump_Idle)
                {
                    /* 回到平地空闲态立即清除跳跃残留航向修正，平地不再被 trim_s 覆写 command[2] 或抑制驻车。 */
                    jump_course.straight = false;
                    jump_course.trim_s = 0.0f;
                }
                JumpCourse_Command(&jump_course, policy_jump.phase, policy_yaw, Policy_Info.command);
                if (policy_jump.phase != Jump_Idle)
                {
                    Policy_Info.height_target_m = Policy_Jump_HeightTarget();
                    /* Teacher sequence_only sets scaled clearance to zero. */
                    Wheelleg_JumpTail(tail, 0.0f, Policy_Jump_StateTime());
                }
                else
                {
                    Wheelleg_NormalTail(tail);
                }
                Policy_Info.jump_phase = (uint8_t)policy_jump.phase;
            }
            else
            {
                Wheelleg_NormalTail(tail);
            }

            /* 先规划遥控速度，再叠加原有驻车修正。恢复、跳跃阶段和小陀螺独立；Jump 平地空闲态与 Follow 一致整形。 */
            const bool flat_walk_shaping = (active_mode == Chassis_Follow ||
                                            (jump_active && policy_jump.phase == Jump_Idle)) &&
                                           !policy_recovery_state.active && !spin_exit.gyro_tail;
            if (flat_walk_shaping)
            {
                PowerCtrl_FollowInput drive = {
                    .request_mps = Policy_Info.command[0],
                    .speed_mps = 0.5f * (Policy_Info.joint_vel[4] + Policy_Info.joint_vel[5]) * WHEEL_RADIUS_M,
                    .gravity_x = Policy_Info.body_gravity[0],
                    .pitch_rate = Policy_Info.body_gyro[1],
                    .yaw_request = Policy_Info.command[2],
                    .yaw_rate = Policy_Info.body_gyro[2],
                };
                Control_ReadDrivePlan(&drive.load, &drive.limit_mps, &drive.cut_loss);
                Policy_Info.command[0] = PowerCtrl_ShapeVx(&follow_drive, &drive, CONTROL_PERIOD_S);
                if (!exiting_spin)
                    Policy_Info.command[2] = follow_drive.yaw_cmd_rad_s;
            }
            else
                follow_drive = (PowerCtrl_Follow){0};

            const bool parking_enabled = !policy_recovery_state.active &&
                                         !gyro_active && !exiting_spin &&
                                         (policy_jump.phase == Jump_Idle) &&
                                         (handover_remaining_s <= 0.0f) &&
                                         !(jump_active && jump_course.straight && jump_course.trim_s > 0.0f);
            Policy_Parking_Update(parking_enabled, Policy_Info.command);

            memcpy(Policy_Info.tail, tail, sizeof Policy_Info.tail);
            const PolicyFrame frame = {
                .height = Policy_Info.height_target_m,
                .command = Policy_Info.command,
                .gyro = Policy_Info.body_gyro,
                .gravity = Policy_Info.body_gravity,
                .position = Policy_Info.joint_pos,
                .velocity = Policy_Info.joint_vel,
                .tail = tail,
            };
            if (RunPolicy(&frame) != CUBE_AI_OK)
            {
                policy_parking = (Policy_ParkingState_t){0};
                if (policy_park_pid.PID_Calc_Clear != NULL)
                    policy_park_pid.PID_Calc_Clear(&policy_park_pid);
                if (policy_yaw_pid.PID_Calc_Clear != NULL)
                    policy_yaw_pid.PID_Calc_Clear(&policy_yaw_pid);
            }
            policy_last_mode = active_mode;
        }
        else
        {
            /* 在失能/故障状态下清除 previous_action、恢复状态和命令，
             * 以免陈旧历史在重新使能时泄漏进第一个策略周期。 */
            Policy_ResetRuntimeState();
        }

        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POLICY_PERIOD_MS));
    }
}

static void Policy_Init(void)
{
    memset(&Policy_Info, 0, sizeof Policy_Info);
    /* {KP, KI, KD, Alpha, Deadband, LimitIntegral, LimitOutput} */
    float park_pid_param[PID_PARAMETER_NUM] = {1.4f, 0.0f, 0.1f, 0.0f, 0.0f, 0.20f, 0.25f};
    float yaw_pid_param[PID_PARAMETER_NUM] = {2.5f, 0.0f, 0.0f, 0.0f, 0.0f, 0.20f, 0.80f};
    PID_Init(&policy_park_pid, PID_POSITION, park_pid_param);
    PID_Init(&policy_yaw_pid, PID_POSITION, yaw_pid_param);
    Policy_ResetRuntimeState();
}

// 重置观测，以及释放内存
static void Policy_ResetRuntimeState(void)
{
    Control_SelfRightStop();
    policy_self_right = false;
    policy_self_right_latched = false;
    follow_drive = (PowerCtrl_Follow){0};
    spin_drive = (PowerCtrl_Spin){0};
    spin_exit = (PowerCtrl_SpinExit){0};
    taskENTER_CRITICAL();
    pipeline.has_history = false;
    memset(Policy_Info.previous_action, 0, sizeof Policy_Info.previous_action);
    Policy_PipelinePublish(NULL);
    taskEXIT_CRITICAL();
    memset(Policy_Info.command, 0, sizeof Policy_Info.command);
    recovery_waiting = false;
    policy_recovery_state.active = false;
    policy_recovery_state.stable_seconds = 0.0f;
    recovery_guard = (RecoveryGuard){0};
    handover_remaining_s = 0.0f;
    policy_gyro_ref_valid = false;
    policy_gyro_ref_yaw = 0.0f;
    Policy_Jump_Reset(false, false);
    Policy_Info.jump_phase = (uint8_t)Jump_Idle;
    jump_course = (JumpCourse){0};
    policy_last_mode = Chassis_Off;
    policy_parking = (Policy_ParkingState_t){0};
    if (policy_park_pid.PID_Calc_Clear != NULL)
        policy_park_pid.PID_Calc_Clear(&policy_park_pid);
    if (policy_yaw_pid.PID_Calc_Clear != NULL)
        policy_yaw_pid.PID_Calc_Clear(&policy_yaw_pid);
    /* 与 Policy_Observation_Update() 未使能分支保持一致，默认回到标称站立高度 (0.20 m)。 */
    Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
    Wheelleg_NormalTail(Policy_Info.tail);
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
    return wheelleg_clamp(shifted / span, -1.0f, 1.0f);
}

/* Atomically read the latest published action and its matching mode flags. */
bool Policy_ReadLatestControl(float action[ACTION_DIM], bool *jump_active, bool *recovering, bool *waiting)
{
    taskENTER_CRITICAL();
    const TickType_t age = xTaskGetTickCount() - policy_action_tick;
    const bool fresh = policy_action_valid && pipeline.state == POLICY_RUNNING &&
                       age < pdMS_TO_TICKS(POLICY_ACTION_TIMEOUT_MS);
    if (fresh)
    {
        memcpy(action, Policy_Info.action, sizeof Policy_Info.action);
        if (jump_active != NULL) *jump_active = policy_action_jump_active;
        if (recovering != NULL) *recovering = policy_action_recovering;
        if (waiting != NULL) *waiting = policy_action_waiting;
    }
    taskEXIT_CRITICAL();
    return fresh;
}

bool Policy_ReadLatestAction(float action[ACTION_DIM])
{
    return Policy_ReadLatestControl(action, NULL, NULL, NULL);
}

static float Policy_Smoothstep(float u)
{
    u = wheelleg_clamp(u, 0.0f, 1.0f);
    return u * u * (3.0f - 2.0f * u);
}

static float Policy_SmoothstepRate(float u, float duration)
{
    if (duration <= 0.0f || u <= 0.0f || u >= 1.0f)
    {
        return 0.0f;
    }
    return 6.0f * u * (1.0f - u) / duration;
}

static void Policy_Jump_Reset(bool set_cooldown, bool trigger_latched)
{
    const float cooldown = set_cooldown ? POLICY_JUMP_COOLDOWN_S : 0.0f;
    memset(&policy_jump, 0, sizeof(policy_jump));
    policy_jump.phase = Jump_Idle;
    policy_jump.cooldown_s = cooldown;
    policy_jump.extension_span = POLICY_JUMP_STAND_HEIGHT_M;
    policy_jump.extension_velocity = 2.5f;
    policy_jump.root_at_thrust = POLICY_JUMP_STAND_HEIGHT_M;
    policy_jump.root_at_touch = POLICY_JUMP_STAND_HEIGHT_M;
    policy_jump.trigger_latched = trigger_latched;
}

static bool Policy_Jump_TryTrigger(const Control_JumpFeedback_t *fb, bool fb_valid,
                                   float gravity_z, float current_height_target)
{
    if (!fb_valid || fb == NULL || policy_jump.phase != Jump_Idle ||
        policy_jump.cooldown_s > 0.0f)
    {
        return false;
    }
    if (fb->wheel_force[0] <= POLICY_JUMP_CONTACT_FORCE_N ||
        fb->wheel_force[1] <= POLICY_JUMP_CONTACT_FORCE_N)
    {
        return false;
    }
    if ((-gravity_z) < cosf(POLICY_JUMP_TRIGGER_MAX_TILT_DEG * DegreesToRadians))
    {
        return false;
    }
    /* 等待切模式后的高度平滑过渡到达 0.22 m 附近后再允许起跳。 */
    if (fabsf(current_height_target - POLICY_JUMP_STAND_HEIGHT_M) > 0.025f)
    {
        return false;
    }

    Policy_Jump_Reset(false, true);
    policy_jump.phase = Jump_Crouch;
    return true;
}

static void Policy_Jump_LandingReach(float *reach_out, float *reach_rate_out)
{
    const float elapsed = policy_jump.age +
                          ((policy_jump.phase == Jump_Flight) ? policy_jump.flight_start_elapsed : 0.0f);
    const float flight_age = fmaxf(0.0f, elapsed - policy_jump.extension_elapsed);
    const float nominal = fmaxf(2.0f * policy_jump.extension_velocity / POLICY_JUMP_REFERENCE_GRAVITY,
                                POLICY_JUMP_MIN_FLIGHT_REF_S);
    const float start = nominal - POLICY_JUMP_LANDING_REACH_S;
    const float u = wheelleg_clamp((flight_age - start) / POLICY_JUMP_LANDING_REACH_S, 0.0f, 1.0f);
    *reach_out = Policy_Smoothstep(u);
    *reach_rate_out = Policy_SmoothstepRate(u, POLICY_JUMP_LANDING_REACH_S);
}

static float Policy_Jump_HeightTarget(void)
{
    if (policy_jump.phase == Jump_Crouch)
    {
        const float s = Policy_Smoothstep(policy_jump.age / POLICY_JUMP_CROUCH_S);
        return POLICY_JUMP_STAND_HEIGHT_M +
               (POLICY_JUMP_CROUCH_HEIGHT_M - POLICY_JUMP_STAND_HEIGHT_M) * s;
    }

    if (policy_jump.phase == Jump_Thrust || policy_jump.phase == Jump_Flight)
    {
        if (!policy_jump.extension_reached)
        {
            return POLICY_JUMP_EXTENSION_HEIGHT_M;
        }
        const float elapsed = policy_jump.age +
                              ((policy_jump.phase == Jump_Flight) ? policy_jump.flight_start_elapsed : 0.0f);
        const float flight_age = fmaxf(0.0f, elapsed - policy_jump.extension_elapsed);
        const float u = wheelleg_clamp(flight_age / POLICY_JUMP_RETRACTION_S, 0.0f, 1.0f);
        const float distance = POLICY_JUMP_RETRACTION_DIST_M + POLICY_JUMP_RETRACTION_MARGIN_M;
        float span = policy_jump.extension_span - distance * Policy_Smoothstep(u);
        float span_rate = -distance * Policy_SmoothstepRate(u, POLICY_JUMP_RETRACTION_S);

        float reach = 0.0f;
        float reach_rate = 0.0f;
        Policy_Jump_LandingReach(&reach, &reach_rate);
        const float gain = policy_jump.extension_span - span;
        span += gain * reach;
        span_rate = span_rate * (1.0f - reach) + gain * reach_rate;

        const float support_cmd = span + POLICY_JUMP_CMD_LEAD_S * span_rate;
        const float cmd = POLICY_JUMP_RETRACTION_CMD_HEIGHT_M +
                          (support_cmd - POLICY_JUMP_RETRACTION_CMD_HEIGHT_M) * reach;
        const float min_h = fminf(POLICY_JUMP_CROUCH_HEIGHT_M, POLICY_JUMP_RETRACTION_CMD_HEIGHT_M);
        return wheelleg_clamp(cmd, min_h, POLICY_JUMP_EXTENSION_HEIGHT_M);
    }

    if (policy_jump.phase == Jump_Land)
    {
        const float cap = (policy_jump.push_speed_xy >= POLICY_JUMP_MOVING_CUSHION_MIN_V_MPS)
                              ? POLICY_JUMP_MOVING_CUSHION_M
                              : POLICY_JUMP_LANDING_CUSHION_M;
        /* 对齐仿真 landing_cushion_height：floor 为 max(crouch_height, retraction_command_height)。 */
        const float cushion_floor = fmaxf(POLICY_JUMP_CROUCH_HEIGHT_M, POLICY_JUMP_RETRACTION_CMD_HEIGHT_M);
        const float low = fmaxf(cushion_floor,
                                fminf(policy_jump.root_at_touch, cap));
        if (policy_jump.age < POLICY_JUMP_LANDING_TUCK_HOLD_S)
        {
            const float c = Policy_Smoothstep(policy_jump.age / POLICY_JUMP_LANDING_TUCK_HOLD_S);
            return policy_jump.root_at_touch + (low - policy_jump.root_at_touch) * c;
        }
        const float r = Policy_Smoothstep((policy_jump.age - POLICY_JUMP_LANDING_TUCK_HOLD_S) /
                                          POLICY_JUMP_SETTLE_S);
        return low + (POLICY_JUMP_STAND_HEIGHT_M - low) * r;
    }

    return POLICY_JUMP_STAND_HEIGHT_M;
}
/* 每个阶段占归一化时间轴的 0.2，实际时长由各阶段参数决定。 */
static float Policy_Jump_StateTime(void)
{
    static const float phase_durations[5] = {
        3.2f,
        POLICY_JUMP_CROUCH_TOTAL_S,
        POLICY_JUMP_THRUST_TIMEOUT_S,
        POLICY_JUMP_FLIGHT_TIMEOUT_S,
        POLICY_JUMP_LANDING_TIMEOUT_S,
    };
    const unsigned phase = (policy_jump.phase <= Jump_Land)
                               ? (unsigned)policy_jump.phase
                               : (unsigned)Jump_Land;
    const float progress = wheelleg_clamp(policy_jump.age / phase_durations[phase], 0.0f, 0.999f);
    return ((float)phase + progress) * 0.2f;
}
/* 每次进入 FLIGHT 后从零开始累计。反馈无效或支持中断会打断连续确认。 */
static bool Policy_Jump_Touchdown(float age, float dt, bool valid, bool both_contact,
                                  float force, float az, float vz_before)
{
    const bool past_tuck = age >= POLICY_JUMP_TOUCHDOWN_GUARD_S - 1.0e-5f;
    const bool descending = vz_before < 0.0f;
    const bool shock = az > POLICY_JUMP_IMPACT_AZ_M_S2;
    const bool strong_force = force > POLICY_JUMP_TOUCHDOWN_FORCE_OVERRIDE_N;

    if (!valid || !isfinite(force) || !isfinite(az) || force <= POLICY_JUMP_TOUCHDOWN_FORCE_N)
    {
        policy_jump.touch_time = 0.0f;
        return false;
    }
    /* 低跳或遇台阶时，强支持与强冲击同时出现可以提前触地。 */
    if (strong_force && shock)
        return true;
    if (!past_tuck)
    {
        policy_jump.touch_time = 0.0f;
        return false;
    }

    /* 大倾角冲击可能仅单轮着地，此时竖直速度积分也可能已反向。 */
    if (az > POLICY_JUMP_SEVERE_AZ_M_S2 ||
        (descending && (shock || (strong_force && az > POLICY_JUMP_TOUCHDOWN_OVERRIDE_AZ_MIN_M_S2))))
        return true;

    const bool supported = az > POLICY_JUMP_TOUCHDOWN_AZ_MIN_M_S2 ||
                           (both_contact && az >= POLICY_JUMP_TOUCHDOWN_OVERRIDE_AZ_MIN_M_S2);
    policy_jump.touch_time = supported ? policy_jump.touch_time + dt : 0.0f;
    return policy_jump.touch_time >= POLICY_JUMP_TOUCHDOWN_CONFIRM_S - 1.0e-5f &&
           (descending || both_contact);
}

// 50 Hz 跳跃状态机推进函数，按 dt 秒推进当前阶段，若触发跳跃则从 Jump_Crouch 开始。
static void Policy_Jump_Step(float dt, const Control_JumpFeedback_t *fb, bool fb_valid,
                             const float gravity[3], float wheel_speed_mps)
{
    if (policy_jump.phase == Jump_Idle)
    {
        policy_jump.cooldown_s = fmaxf(0.0f, policy_jump.cooldown_s - dt);
        return;
    }

    const float age = policy_jump.age + dt;
    const bool both_contact = fb_valid && fb != NULL &&
                              fb->wheel_force[0] > POLICY_JUMP_CONTACT_FORCE_N &&
                              fb->wheel_force[1] > POLICY_JUMP_CONTACT_FORCE_N;
    const bool any_contact = fb_valid && fb != NULL &&
                             (fb->wheel_force[0] > POLICY_JUMP_CONTACT_FORCE_N ||
                              fb->wheel_force[1] > POLICY_JUMP_CONTACT_FORCE_N);
    const float max_force = (fb_valid && fb != NULL)
                                ? fmaxf(fb->wheel_force[0], fb->wheel_force[1])
                                : 0.0f;
    const float min_leg_len = (fb_valid && fb != NULL)
                                  ? fminf(fb->leg_length[0], fb->leg_length[1])
                                  : 0.0f;
    const float min_leg_downward = (fb_valid && fb != NULL)
                                       ? fminf(fb->leg_downward[0], fb->leg_downward[1])
                                       : 0.0f;
    const float base_h = (fb_valid && fb != NULL) ? fb->base_height_m : POLICY_JUMP_STAND_HEIGHT_M;
    const float leg_vz = (fb_valid && fb != NULL) ? fb->leg_vz_mps : 0.0f;
    const float body_az = (fb_valid && fb != NULL) ? fb->body_accel_z : 0.0f;
    /* 对齐仿真 fsm.py：单轴倾角 max(|pitch|, |roll|)；蹬伸全伸展解锁放宽至 15° 避免行进前倾卡死撞限位。 */
    const bool upright_g = (gravity != NULL) && (gravity[2] < 0.0f);
    const float max_rp_rad = upright_g
                                 ? fmaxf(fabsf(atan2f(gravity[0], -gravity[2])),
                                         fabsf(atan2f(gravity[1], -gravity[2])))
                                 : PI;
    const bool tilt_ok = upright_g && (max_rp_rad <= POLICY_JUMP_STABLE_TILT_DEG * DegreesToRadians);
    const bool ext_tilt_ok = upright_g && (max_rp_rad <= POLICY_JUMP_EXT_MAX_TILT_DEG * DegreesToRadians);

    if (policy_jump.phase == Jump_Crouch)
    {
        if (age >= POLICY_JUMP_CROUCH_TOTAL_S - 1.0e-5f)
        {
            policy_jump.phase = Jump_Thrust;
            policy_jump.age = 0.0f;
            policy_jump.root_at_thrust = base_h;
            policy_jump.est_vz = leg_vz;
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == Jump_Thrust)
    {
        policy_jump.push_speed_xy = fabsf(wheel_speed_mps);
        /* 接地期用零漂运动学速度 leg_vz 温和校正 IMU 积分（抑制偏置漂移），离地/卸载期纯惯性积分。 */
        const float pred_vz = policy_jump.est_vz + body_az * dt;
        policy_jump.est_vz = wheelleg_clamp(both_contact ? (0.7f * pred_vz + 0.3f * leg_vz) : pred_vz,
                                   -2.0f, 4.5f);
        const float vz_now = policy_jump.est_vz;
        if (fb_valid && vz_now > 0.15f && base_h > policy_jump.root_at_thrust + 0.01f)
        {
            policy_jump.launched = true;
        }

        const bool extended = fb_valid &&
                              min_leg_len >= POLICY_JUMP_EXT_LEG_LEN_M &&
                              min_leg_downward >= POLICY_JUMP_EXT_MIN_DEPTH_M;
        if (!policy_jump.extension_reached && policy_jump.launched && extended && ext_tilt_ok)
        {
            policy_jump.extension_reached = true;
            policy_jump.extension_elapsed = age;
            policy_jump.extension_span = wheelleg_clamp(base_h, POLICY_JUMP_STAND_HEIGHT_M,
                                               POLICY_JUMP_EXTENSION_HEIGHT_M);
            /* 与训练轨迹一致，用伸展完成时的竖直速度给迎地伸腿定时。 */
            policy_jump.extension_velocity = wheelleg_clamp(vz_now, 0.5f, 4.0f);
        }

        /* 离地确认：双轮支持力均低于 5 N 且机体竖直加速度跌入自由落体区（< -4 m/s^2）。
         * 与仿真 fsm.py 一致：进入 FLIGHT 时不强行置位 extension_reached，未完全蹬伸时继续在 FLIGHT 中判定。 */
        const bool airborne = fb_valid && !any_contact && (body_az < POLICY_JUMP_AIRBORNE_AZ_MAX_M_S2);
        policy_jump.air_time = airborne ? (policy_jump.air_time + dt) : 0.0f;
        if (policy_jump.launched && policy_jump.air_time >= POLICY_JUMP_AIRBORNE_CONFIRM_S - 1.0e-5f)
        {
            policy_jump.flight_start_elapsed = age;
            policy_jump.phase = Jump_Flight;
            policy_jump.touch_time = 0.0f;
            policy_jump.age = 0.0f;
            return;
        }
        if (age >= POLICY_JUMP_THRUST_TIMEOUT_S - 1.0e-5f)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == Jump_Flight)
    {
        const float elapsed = age + policy_jump.flight_start_elapsed;
        /* 空中持续积分竖直速度，使 FLIGHT 期才达全伸展时记录的 extension_velocity 反映实时速度。 */
        const float vz_before = policy_jump.est_vz;
        policy_jump.est_vz = wheelleg_clamp(vz_before + body_az * dt, -6.0f, 4.5f);
        const bool extended = fb_valid &&
                              min_leg_len >= POLICY_JUMP_EXT_LEG_LEN_M &&
                              min_leg_downward >= POLICY_JUMP_EXT_MIN_DEPTH_M;
        if (!policy_jump.extension_reached && !any_contact &&
            policy_jump.launched && extended && ext_tilt_ok)
        {
            policy_jump.extension_reached = true;
            policy_jump.extension_elapsed = elapsed;
            policy_jump.extension_span = wheelleg_clamp(base_h, POLICY_JUMP_STAND_HEIGHT_M,
                                               POLICY_JUMP_EXTENSION_HEIGHT_M);
            policy_jump.extension_velocity = wheelleg_clamp(policy_jump.est_vz, 0.5f, 4.0f);
        }

        /* 使用冲击前的速度，避免触地脉冲把下降速度积分为正。 */
        const bool touched = Policy_Jump_Touchdown(age, dt, fb_valid, both_contact,
                                                   max_force, body_az, vz_before);
        if (touched)
        {
            policy_jump.root_at_touch = wheelleg_clamp(base_h, POLICY_JUMP_TOUCH_HEIGHT_MIN_M,
                                              POLICY_JUMP_EXTENSION_HEIGHT_M);
            policy_jump.phase = Jump_Land;
            policy_jump.age = 0.0f;
            policy_jump.stable_time = 0.0f;
            return;
        }
        if (age >= POLICY_JUMP_FLIGHT_TIMEOUT_S - 1.0e-5f)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == Jump_Land)
    {
        /* 与仿真 fsm.py 一致：不设人为最小滞留时长，满足双轮着地、倾角、高度与竖直速度门限即开始计稳定窗。 */
        const bool settled = both_contact &&
                             tilt_ok &&
                             fabsf(base_h - POLICY_JUMP_STAND_HEIGHT_M) < 0.04f &&
                             fabsf(leg_vz) < 0.12f;
        policy_jump.stable_time = settled ? (policy_jump.stable_time + dt) : 0.0f;
        if (policy_jump.stable_time >= POLICY_JUMP_LANDING_STABLE_S - 1.0e-5f ||
            age >= POLICY_JUMP_LANDING_TIMEOUT_S - 1.0e-5f)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
    }
}

/* 将角度归一化到 [-pi, pi) */
static float Policy_WrapAngleRad(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

/* 重置驻车状态机与 PID 内部历史/积分 */
static void Policy_Parking_Reset(void)
{
    policy_parking = (Policy_ParkingState_t){0};
    if (policy_park_pid.PID_Calc_Clear != NULL)
        policy_park_pid.PID_Calc_Clear(&policy_park_pid);
    if (policy_yaw_pid.PID_Calc_Clear != NULL)
        policy_yaw_pid.PID_Calc_Clear(&policy_yaw_pid);
}

/* 指令空间零速驻车与航向保持外环（调用 Components/Controller/Src/pid.c）：
 *   - 航向保持：在有转向指令时按 dt 积分目标航向（并限制与当前 yaw 的最大超前角，避免堵转/饱和后回弹）；
 *     松杆后由 policy_yaw_pid（位置式 PID）加陀螺仪阻尼输出小幅 command[2] 抑制 yaw 漂移；
 *   - 前后驻车：仅在 vx=0 且 yaw_rate=0 且速度稳定后锁定里程计原点并平滑切入，
 *     由 policy_park_pid（位置式 PID）加平均轮速阻尼输出小幅限幅速度指令 command[0]，
 *     不直接覆写轮电机力矩/位置，避免破坏 RL 倒立摆平衡环。 */
static void Policy_Parking_Update(bool enabled, float command[3])
{
    if (!enabled || command == NULL)
    {
        Policy_Parking_Reset();
        return;
    }

    const float wheel_angle[2] = {Policy_Info.joint_pos[4], Policy_Info.joint_pos[5]};
    const float wheel_speed_mps =
        0.5f * (Policy_Info.joint_vel[4] + Policy_Info.joint_vel[5]) * WHEEL_RADIUS_M;
    const float yaw_rate = Policy_Info.body_gyro[2];
    if (!isfinite(wheel_angle[0]) || !isfinite(wheel_angle[1]) ||
        !isfinite(wheel_speed_mps) || !isfinite(policy_yaw) || !isfinite(yaw_rate))
    {
        Policy_Parking_Reset();
        return;
    }

    if (!policy_parking.initialized)
    {
        policy_parking.initialized = true;
        policy_parking.quiet_s = 0.0f;
        policy_parking.blend = 0.0f;
        policy_parking.reference_yaw = policy_yaw;
        policy_parking.previous_wheel_angle[0] = wheel_angle[0];
        policy_parking.previous_wheel_angle[1] = wheel_angle[1];
        policy_parking.displacement_m = 0.0f;
        policy_parking.wheel_speed_mps = wheel_speed_mps;
        if (policy_park_pid.PID_Calc_Clear != NULL)
            policy_park_pid.PID_Calc_Clear(&policy_park_pid);
        if (policy_yaw_pid.PID_Calc_Clear != NULL)
            policy_yaw_pid.PID_Calc_Clear(&policy_yaw_pid);
    }

    const bool zero_vx = (fabsf(command[0]) < 1.0e-4f);
    const bool zero_yaw = (fabsf(command[2]) < 1.0e-4f);

    const float dl = Policy_WrapAngleRad(wheel_angle[0] - policy_parking.previous_wheel_angle[0]);
    const float dr = Policy_WrapAngleRad(wheel_angle[1] - policy_parking.previous_wheel_angle[1]);
    policy_parking.previous_wheel_angle[0] = wheel_angle[0];
    policy_parking.previous_wheel_angle[1] = wheel_angle[1];
    policy_parking.wheel_speed_mps = wheel_speed_mps;

    if (zero_yaw)
    {
        /* 误差经过 wrap 后以 (Target=yaw_err, Measure=0) 输入 PID，避免 ±pi 跨界跳变。 */
        float yaw_err = Policy_WrapAngleRad(policy_parking.reference_yaw - policy_yaw);
        if (fabsf(yaw_err) < 0.01f)
        {
            yaw_err = 0.0f;
        }
        const float yaw_pid_out = PID_Calculate(&policy_yaw_pid, yaw_err, 0.0f);
        command[2] = wheelleg_clamp(yaw_pid_out - 0.15f * yaw_rate, -0.80f, 0.80f);
    }
    else
    {
        if (policy_yaw_pid.PID_Calc_Clear != NULL)
            policy_yaw_pid.PID_Calc_Clear(&policy_yaw_pid);
        float ref_yaw = Policy_WrapAngleRad(policy_parking.reference_yaw + command[2] * CONTROL_PERIOD_S);
        const float lead = Policy_WrapAngleRad(ref_yaw - policy_yaw);
        if (fabsf(lead) > 0.35f)
        {
            ref_yaw = Policy_WrapAngleRad(policy_yaw + ((lead > 0.0f) ? 0.35f : -0.35f));
        }
        policy_parking.reference_yaw = ref_yaw;
    }

    if (zero_vx && zero_yaw)
    {
        const bool was_settled = (policy_parking.quiet_s >= 0.25f - 1.0e-5f);
        if (fabsf(wheel_speed_mps) <= 0.25f)
        {
            policy_parking.quiet_s = fminf(1.25f, policy_parking.quiet_s + CONTROL_PERIOD_S);
        }
        else if (!was_settled)
        {
            policy_parking.quiet_s = 0.0f;
            policy_parking.blend = 0.0f;
            policy_parking.displacement_m = 0.0f;
            if (policy_park_pid.PID_Calc_Clear != NULL)
                policy_park_pid.PID_Calc_Clear(&policy_park_pid);
        }

        const bool settled = (policy_parking.quiet_s >= 0.25f - 1.0e-5f);
        if (settled)
        {
            if (!was_settled)
            {
                policy_parking.displacement_m = 0.0f;
                policy_parking.blend = 0.0f;
                if (policy_park_pid.PID_Calc_Clear != NULL)
                    policy_park_pid.PID_Calc_Clear(&policy_park_pid);
            }
            else
            {
                policy_parking.displacement_m = wheelleg_clamp(
                    policy_parking.displacement_m + 0.5f * (dl + dr) * WHEEL_RADIUS_M,
                    -0.50f, 0.50f);
            }
            policy_parking.blend = fminf(1.0f, policy_parking.blend + CONTROL_PERIOD_S / 0.25f);

            /* 驻车目标位移为 0，Measure 为当前位移（死区内归零避免 PID 内部死区保持旧输出）。 */
            const float meas_disp = (fabsf(policy_parking.displacement_m) < 0.015f)
                                        ? 0.0f
                                        : policy_parking.displacement_m;
            const float park_pid_out = PID_Calculate(&policy_park_pid, 0.0f, meas_disp);
            const float vx_trim = wheelleg_clamp(park_pid_out - 0.20f * wheel_speed_mps, -0.25f, 0.25f);
            command[0] = policy_parking.blend * vx_trim;
        }
    }
    else
    {
        policy_parking.quiet_s = 0.0f;
        policy_parking.blend = 0.0f;
        policy_parking.displacement_m = 0.0f;
        if (policy_park_pid.PID_Calc_Clear != NULL)
            policy_park_pid.PID_Calc_Clear(&policy_park_pid);
    }
}

/*观测更新*/
static bool Policy_Observation_Update(bool integrate_commands, bool gyro_mode, bool jump_mode,
                                      Policy_GyroCmd_t *gyro_cmd, float *jump_trigger_out)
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
    ins_yaw_rad = INS_Info.Yaw_Angle * DegreesToRadians;
    taskEXIT_CRITICAL();

    policy_yaw = ins_yaw_rad;
    const float ch4_norm = Policy_NormalizeStick(ch4);
    if (jump_trigger_out != NULL)
    {
        *jump_trigger_out = ch4_norm;
    }

    if (integrate_commands && gyro_mode)
    {
        /* 小陀螺模式(虚拟角度为正方向)：
         *   - 刚进入小陀螺时，虚拟前方朝向 policy_gyro_ref_yaw 锁定为当前底盘朝向；
         *   - 旋转过程中可通过右摇杆水平 ch[0] 连续旋转虚拟前方朝向（右拨顺时针、左拨逆时针，
         *     与普通模式转向手感一致），相当于无云台时的虚拟云台视角；
         *   - 左摇杆 ch[3]（前后）与 ch[2]（左右）在该虚拟视角下给出平移速度（限幅 0.75 m/s），
         *     再按相对偏航角 rel_yaw 旋转到当前旋转中的车体系（匹配 GYRO_BODY_VELOCITY_OBSERVATION=1）。 */
        if (!policy_gyro_ref_valid)
        {
            policy_gyro_ref_yaw = ins_yaw_rad;
            policy_gyro_ref_valid = true;
        }
        else
        {
            policy_gyro_ref_yaw += POLICY_YAW_STICK_SIGN *
                                   Policy_NormalizeStick(ch0) *
                                   POLICY_GYRO_VIRTUAL_YAW_RATE_RAD_S *
                                   CONTROL_PERIOD_S;
            if (policy_gyro_ref_yaw >= PI)
            {
                policy_gyro_ref_yaw -= 2.0f * PI;
            }
            else if (policy_gyro_ref_yaw < -PI)
            {
                policy_gyro_ref_yaw += 2.0f * PI;
            }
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
        Policy_Info.height_target_m -= ch4_norm * POLICY_HEIGHT_STEP_M;
        VAL_LIMIT(Policy_Info.height_target_m, POLICY_HEIGHT_MIN_M, POLICY_HEIGHT_MAX_M);

        if (gyro_cmd != NULL)
        {
            gyro_cmd->speed = speed;
            gyro_cmd->heading = heading;
            gyro_cmd->yaw = rel_yaw;
        }
    }
    else if (integrate_commands && jump_mode)
    {
        /* 跳跃模式（Chassis_Jump）：
         *   - 前进/后退与转向同普通模式，支持原地起跳与行进间起跳；
         *   - 平地未起跳（Jump_Idle）时高度平滑收敛到 Follow 默认高度 0.20 m，与 Follow 平地一致；
         *     ch4 专用于触发起跳（避免拨 ch4 起跳时把高度调离可起跳窗口）。 */
        Policy_Info.command[0] = Policy_NormalizeStick(ch3) * POLICY_MAX_VX_MPS;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = POLICY_YAW_STICK_SIGN * Policy_NormalizeStick(ch0) * POLICY_MAX_YAW_RATE_RAD_S;
        if (policy_jump.phase == Jump_Idle)
        {
            const float dh = wheelleg_clamp(POLICY_HEIGHT_DEFAULT_M - Policy_Info.height_target_m,
                                   -POLICY_HEIGHT_STEP_M, POLICY_HEIGHT_STEP_M);
            Policy_Info.height_target_m += dh;
        }
    }
    else if (integrate_commands)
    {
        /* 普通模式命令向量（vx、vy=0、偏航角速度）以及训练高度范围 [0.20, 0.35] m。 */
        Policy_Info.command[0] = Policy_NormalizeStick(ch3) * POLICY_MAX_VX_MPS;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = POLICY_YAW_STICK_SIGN * Policy_NormalizeStick(ch0) * POLICY_MAX_YAW_RATE_RAD_S;
        Policy_Info.height_target_m -= ch4_norm * POLICY_HEIGHT_STEP_M;
        VAL_LIMIT(Policy_Info.height_target_m, POLICY_HEIGHT_MIN_M, POLICY_HEIGHT_MAX_M);
    }
    else
    {
        Policy_Info.command[0] = 0.0f;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = 0.0f;
        Policy_Info.height_target_m = POLICY_HEIGHT_DEFAULT_M;
    }

    memcpy(Policy_Info.body_gyro, ins_gyro, sizeof Policy_Info.body_gyro);
    memcpy(Policy_Info.body_gravity, ins_gravity, sizeof Policy_Info.body_gravity);

    return Control_ReadJointFeedback(Policy_Info.joint_pos, Policy_Info.joint_vel);
}

static CubeAi_Status RunPolicy(const PolicyFrame *frame)
{
    float action[ACTION_DIM];

    taskENTER_CRITICAL();
    const uint32_t generation = pipeline.generation;
    taskEXIT_CRITICAL();

    if (policy_recovery_state.active && recovery_waiting)
    {
        /* Keep previous_action untouched while waiting for free-fall to settle. */
        taskENTER_CRITICAL();
        if (pipeline.state != POLICY_RUNNING || pipeline.generation != generation)
        {
            taskEXIT_CRITICAL();
            return CUBE_AI_RUNTIME_ERROR;
        }
        memset(Policy_Info.action, 0, sizeof Policy_Info.action);
        policy_action_valid = true;
        policy_action_jump_active = false;
        policy_action_recovering = true;
        policy_action_waiting = true;
        policy_action_tick = xTaskGetTickCount();
        taskEXIT_CRITICAL();
        return CUBE_AI_OK;
    }

    if (!WheellegPolicy_Step(&pipeline, frame))
    {
        taskENTER_CRITICAL();
        Policy_PipelinePublish(NULL);
        taskEXIT_CRITICAL();
        return CUBE_AI_RUNTIME_ERROR;
    }

    memcpy(action, scratch, sizeof action);

    if (policy_jump.phase != Jump_Idle && jump_course.straight)
    {
        if (!isfinite(policy_yaw) || !isfinite(frame->gyro[2]))
        {
            Policy_EmergencyStop();
            return CUBE_AI_RUNTIME_ERROR;
        }
        Policy_JumpPitchTrim(&policy_jump, frame->command[0], frame->gyro[1], action);
    }
    if (policy_recovery_state.active)
    {
        for (size_t i = 0; i < ACTION_DIM; ++i)
        {
            const float limit = i < 4 ? RECOVER_HIP_ACTION : RECOVER_WHEEL_ACTION;
            action[i] = wheelleg_clamp(action[i], -limit, limit);
        }
    }

    for (size_t i = 0; i < ACTION_DIM; ++i)
    {
        if (!isfinite(action[i]))
        {
            Policy_EmergencyStop();
            return CUBE_AI_RUNTIME_ERROR;
        }
    }

    taskENTER_CRITICAL();
    if (pipeline.state != POLICY_RUNNING || pipeline.generation != generation)
    {
        taskEXIT_CRITICAL();
        return CUBE_AI_RUNTIME_ERROR;
    }
    memcpy(Policy_Info.action, action, sizeof Policy_Info.action);
    memcpy(Policy_Info.previous_action, action, sizeof Policy_Info.previous_action);
    memcpy(scratch, action, sizeof scratch);
    policy_action_valid = true;
    policy_action_jump_active = policy_jump.phase != Jump_Idle;
    policy_action_recovering = policy_recovery_state.active;
    policy_action_waiting = policy_recovery_state.active && recovery_waiting;
    policy_action_tick = xTaskGetTickCount();
    taskEXIT_CRITICAL();
    return CUBE_AI_OK;
}
