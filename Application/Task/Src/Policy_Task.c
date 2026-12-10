#include "Policy_Task.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Detect_Task.h"
#include "cmsis_os.h"
#include "Task_Config.h"
#include "wheelleg_chassis.h"
#include "remote_control.h"
#include "INS_Task.h"
#include <math.h>
#include <string.h>
#include "Config.h"

#define POLICY_PERIOD_S (POLICY_PERIOD_MS / 1000.0f)
#define NORMAL_FLAG_IDX 28
#define RECOVER_FLAG_IDX 31
#define GYRO_FRAME_COMMAND 1
#define RECOVER_STABLE_SECONDS 5.0f
#define RECOVER_STABLE_TILT_DEG 12.0f
#define RECOVER_STABLE_HEIGHT_ERROR 0.04f
#define RECOVER_STABLE_SPEED 0.15f
#define RECOVER_STABLE_ANGULAR_SPEED 0.4f
#define WHEEL_CONTACT_THRESHOLD 5.0f

static void normal_tail(float tail[7])
{
    memset(tail, 0, 7 * sizeof(float));
    tail[0] = 1.0f;
}

/* Use world command heading and body yaw as in the command path. */
static void gyro_tail(float tail[7], float speed, float heading, float yaw)
{
    float joint = -yaw;
    if (GYRO_FRAME_COMMAND) {
        if (speed > 0.0f) {
            joint += heading;
        }
        heading = 0.0f;
    }
    tail[0] = 0.0f;
    tail[1] = 1.0f;
    tail[2] = speed;
    tail[3] = sinf(heading);
    tail[4] = cosf(heading);
    tail[5] = sinf(joint);
    tail[6] = cosf(joint);
}

static void jump_tail(float tail[7], float scaled_target, float state_time)
{
    memset(tail, 0, 7 * sizeof(float));
    tail[4] = 1.0f;
    tail[5] = scaled_target;
    tail[6] = state_time;
}

typedef struct {
    bool active;
    float stable_seconds;
} recovery_state;

static void recovery_begin(recovery_state *state)
{
    state->active = true;
    state->stable_seconds = 0.0f;
}

/* Supply measured contact forces, height error and speed norms each policy tick. */
static void recovery_tail(
    recovery_state *state, float tail[7], float dt, float gravity_z,
    const float wheel_force[2], float height_error, float speed, float angular_speed)
{
    if (state->active) {
        float tilt = RECOVER_STABLE_TILT_DEG * 0.017453292519943295f;
        bool stable =
            -gravity_z >= cosf(tilt)
            && wheel_force[0] > WHEEL_CONTACT_THRESHOLD
            && wheel_force[1] > WHEEL_CONTACT_THRESHOLD
            && fabsf(height_error) <= RECOVER_STABLE_HEIGHT_ERROR
            && speed <= RECOVER_STABLE_SPEED
            && angular_speed <= RECOVER_STABLE_ANGULAR_SPEED;
        state->stable_seconds = stable ? state->stable_seconds + dt : 0.0f;
        state->active = state->stable_seconds < RECOVER_STABLE_SECONDS - 1.0e-5f;
    }
    normal_tail(tail);
    if (state->active) {
        tail[0] = 0.0f;
        tail[RECOVER_FLAG_IDX - NORMAL_FLAG_IDX] = 1.0f;
    }
}

typedef enum
{
    POLICY_JUMP_IDLE = 0U,
    POLICY_JUMP_CROUCH = 1U,
    POLICY_JUMP_THRUST = 2U,
    POLICY_JUMP_FLIGHT = 3U,
    POLICY_JUMP_LAND = 4U,
} Policy_JumpPhase_e;

typedef struct
{
    Policy_JumpPhase_e phase;
    float age;
    float cooldown_s;
    bool launched;
    bool extension_reached;
    float extension_elapsed;
    float extension_span;
    float extension_velocity;
    float flight_start_elapsed;
    float air_time;
    float root_at_thrust;
    float root_at_touch;
    float push_speed_xy;
    float stable_time;
    float est_vz;
    bool trigger_latched;
} Policy_JumpState_t;

static recovery_state policy_recovery_state;
static float policy_crouch_stable_s;
static bool policy_gyro_ref_valid;
static float policy_gyro_ref_yaw;
static Policy_JumpState_t policy_jump;
static volatile bool policy_jump_in_progress;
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
static float Policy_Smoothstep(float u);
static float Policy_SmoothstepRate(float u, float duration);
static void Policy_Jump_Reset(bool set_cooldown, bool trigger_latched);
static bool Policy_Jump_TryTrigger(const Control_JumpFeedback_t *fb, bool fb_valid,
                                   float gravity_z, float current_height_target);
static void Policy_Jump_Step(float dt, const Control_JumpFeedback_t *fb, bool fb_valid,
                             float gravity_z, float wheel_speed_mps);
static float Policy_Jump_HeightTarget(void);
static float Policy_Jump_StateTime(void);
static bool Policy_Observation_Update(bool integrate_commands, bool gyro_mode, bool jump_mode,
                                      Policy_GyroCmd_t *gyro_cmd, float *jump_trigger_out);


Policy_Info_Typedef Policy_Info;


static bool valid;
static TickType_t published;
static float scratch[ACTION_DIM];

static void lock(void) { taskENTER_CRITICAL(); }
static void unlock(void) { taskEXIT_CRITICAL(); }

static void publish(const void *action)
{
    valid = action != NULL;
    if (valid) {
        memcpy(Policy_Info.action, action, sizeof Policy_Info.action);
        published = xTaskGetTickCount();
    } else {
        memset(Policy_Info.action, 0, sizeof Policy_Info.action);
        memset(Policy_Info.torque, 0, sizeof Policy_Info.torque);
    }
}

static PolicyPipeline pipeline = {
    .active = &Policy_Default,
    .history = Policy_Info.previous_action, .scratch = scratch, .action_bytes = sizeof scratch,
    .lock = lock, .unlock = unlock, .publish = publish,
};

PolicyState Policy_GetState(void) { return Pipeline_State(&pipeline); }
uint32_t Policy_GetGeneration(void) { return Pipeline_Generation(&pipeline); }
void Policy_EmergencyStop(void) { Pipeline_EmergencyStop(&pipeline); }
const PolicyDefinition *Policy_GetActive(void) { return Pipeline_Active(&pipeline); }
bool Policy_RequestSwitch(const PolicyDefinition *policy) { return Pipeline_Request(&pipeline, policy); }

bool Policy_ResetEmergency(void)
{
    lock();
    bool reset = Comm_CanResetPolicy() && Pipeline_ResetEmergency(&pipeline);
    unlock();
    return reset;
}

bool Policy_ReadLatestAction(float action[ACTION_DIM])
{
    lock();
    bool fresh = valid && xTaskGetTickCount() - published < pdMS_TO_TICKS(POLICY_ACTION_TIMEOUT_MS);
    if (fresh) memcpy(action, Policy_Info.action, sizeof Policy_Info.action);
    unlock();
    return fresh;
}

/* 函数签名与 freertos.c 中的 extern 声明（`void const *argument`）一致。 */
void Policy_Task(void const *argument)
{
    (void)argument;
    Policy_Init();
    TickType_t last_wake = xTaskGetTickCount();

    for (;;)
    {
        Pipeline_Init(&pipeline);
        if (Policy_GetState() == POLICY_EMERGENCY || Policy_GetState() == POLICY_INIT) {
            Policy_ResetRuntimeState();
            vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(POLICY_PERIOD_MS));
            continue;
        }
        const bool rc_online = !remote_ctrl.rc_lost;

        /* 仅当 Comm_Task 已使能底盘（启动中或已激活）且遥控在线时，才运行闭环推理。
         * 始终将 IMU/关节传感器数据刷新到 Policy_Info 中，
         * 以便即使电机处于 OFF 状态也能进行台架验证。 */
        const bool armed = Comm_IsPolicyArmed() && rc_online;
        const Chassis_Mode_e active_mode = armed ? Comm_GetActiveMode() : Chassis_Off;

        /* 先刷新最新 IMU 重力、偏航角与关节反馈。
         * 处于恢复态时不积分遥控指令（保持速度=0、高度=0.26 m）；
         * 处于 Chassis_Spin（小陀螺）且未恢复时，按进入小陀螺时刻的朝向作为平移参考系；
         * 处于 Chassis_Jump（跳跃）且未恢复时，空闲行走固定腿长 0.25 m 并由 ch4 触发跳跃。 */
        const bool gyro_active = armed && !policy_recovery_state.active && (active_mode == Chassis_Spin);
        const bool jump_active = armed && !policy_recovery_state.active && (active_mode == Chassis_Jump);
        if (!gyro_active)
        {
            policy_gyro_ref_valid = false;
        }
        if (!jump_active)
        {
            Policy_Jump_Reset(false, false);
            policy_jump_in_progress = false;
            Policy_Info.jump_phase = (uint8_t)POLICY_JUMP_IDLE;
        }
        Policy_GyroCmd_t gyro_cmd = {0.0f, 0.0f, 0.0f};
        float jump_trigger = 0.0f;
        const bool sensors_fresh = Policy_Observation_Update(armed && !policy_recovery_state.active,
                                                             gyro_active, jump_active,
                                                             &gyro_cmd, &jump_trigger);
        const bool run_policy = armed && sensors_fresh;

        Pipeline_SetRunning(&pipeline, run_policy);
        if (run_policy)
        {
            /* 1. 从 Detect_Task 读取跌倒检测结果（以及预留的手动 Chassis_Recover 入口）：
             *    - 无论在 Normal、小陀螺还是跳跃模式下跌倒，Detect_IsFallen() 均置 true，
             *      此处直接无缝切入 Recover（不清空 previous_action，无力矩跳变）。 */
            if (!policy_recovery_state.active)
            {
                const bool manual_enter = (active_mode == Chassis_Recover) && (policy_last_mode != Chassis_Recover);
                if (manual_enter || Detect_IsFallen())
                {
                    recovery_begin(&policy_recovery_state);
                    policy_crouch_stable_s = 0.0f;
                    policy_gyro_ref_valid = false;
                    Policy_Jump_Reset(false, false);
                    policy_jump_in_progress = false;
                    Policy_Info.jump_phase = (uint8_t)POLICY_JUMP_IDLE;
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
             *    - 跳跃模式（Chassis_Jump）平时以固定高度 0.25 m 运行 normal_tail()，
             *      ch4 拨轮上升沿触发后进入 5 阶段跳跃状态机并调用 jump_tail()；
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

                recovery_tail(&policy_recovery_state, tail, POLICY_PERIOD_S,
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
                    policy_crouch_stable_s = crouch_stable ? (policy_crouch_stable_s + POLICY_PERIOD_S) : 0.0f;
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
            else if (jump_active)
            {
                policy_crouch_stable_s = 0.0f;

                /* 首次切入 Chassis_Jump 时，若拨轮 ch4 尚未回中则先锁存，防止切模式瞬间误起跳。 */
                if (policy_last_mode != Chassis_Jump)
                {
                    Policy_Jump_Reset(false, fabsf(jump_trigger) >= POLICY_JUMP_TRIGGER_RELEASE);
                }

                if (fabsf(jump_trigger) < POLICY_JUMP_TRIGGER_RELEASE)
                {
                    policy_jump.trigger_latched = false;
                }

                Control_JumpFeedback_t jump_fb;
                const bool jump_fb_ok = Control_ReadJumpFeedback(&jump_fb);

                if (policy_jump.phase == POLICY_JUMP_IDLE)
                {
                    /* 空闲态推进冷却计时，并检测 ch4 上升沿触发。 */
                    Policy_Jump_Step(POLICY_PERIOD_S, &jump_fb, jump_fb_ok,
                                     Policy_Info.body_gravity[2], 0.0f);
                    if (!policy_jump.trigger_latched &&
                        fabsf(jump_trigger) >= POLICY_JUMP_TRIGGER_THRESHOLD)
                    {
                        if (Policy_Jump_TryTrigger(&jump_fb, jump_fb_ok,
                                                   Policy_Info.body_gravity[2],
                                                   Policy_Info.height_target_m))
                        {
                            policy_jump.trigger_latched = true;
                        }
                    }
                }
                else
                {
                    /* 跳跃进行中按 50 Hz 推进 CROUCH -> THRUST -> FLIGHT -> LAND -> IDLE。 */
                    const float wheel_speed_mps =
                        0.5f * (Policy_Info.joint_vel[4] + Policy_Info.joint_vel[5]) * WHEEL_RADIUS_M;
                    Policy_Jump_Step(POLICY_PERIOD_S, &jump_fb, jump_fb_ok,
                                     Policy_Info.body_gravity[2], wheel_speed_mps);
                    if (policy_jump.phase == POLICY_JUMP_IDLE)
                    {
                        /* 刚着陆收尾回到空闲行走，立即将高度目标复位到固定起跳站立高度 0.25 m。 */
                        Policy_Info.height_target_m = POLICY_JUMP_STAND_HEIGHT_M;
                    }
                }

                if (policy_jump.phase != POLICY_JUMP_IDLE)
                {
                    Policy_Info.height_target_m = Policy_Jump_HeightTarget();
                    jump_tail(tail, 0.0f, Policy_Jump_StateTime());
                }
                else
                {
                    normal_tail(tail);
                }
                policy_jump_in_progress = (policy_jump.phase != POLICY_JUMP_IDLE);
                Policy_Info.jump_phase = (uint8_t)policy_jump.phase;
            }
            else
            {
                policy_crouch_stable_s = 0.0f;
                normal_tail(tail);
            }

            memcpy(Policy_Info.tail, tail, sizeof Policy_Info.tail);
            const PolicyFrame frame = {
                .command = Policy_Info.command, .height = Policy_Info.height_target_m,
                .gyro = Policy_Info.body_gyro, .gravity = Policy_Info.body_gravity,
                .position = Policy_Info.joint_pos, .velocity = Policy_Info.joint_vel, .tail = tail,
            };
            WheellegPolicy_Step(&pipeline, &frame);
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
bool Policy_IsJumpActive(void)
{
    return policy_jump_in_progress;
}

static void Policy_Init(void)
{
    memset(&Policy_Info, 0, sizeof Policy_Info);
    Policy_ResetRuntimeState();
}

static void Policy_ResetRuntimeState(void)
{
    memset(Policy_Info.command, 0, sizeof Policy_Info.command);
    policy_recovery_state.active = false;
    policy_recovery_state.stable_seconds = 0.0f;
    policy_crouch_stable_s = 0.0f;
    policy_gyro_ref_valid = false;
    policy_gyro_ref_yaw = 0.0f;
    Policy_Jump_Reset(false, false);
    policy_jump_in_progress = false;
    Policy_Info.jump_phase = (uint8_t)POLICY_JUMP_IDLE;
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
    return wheelleg_clamp(shifted / span, -1.0f, 1.0f);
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
    policy_jump.phase = POLICY_JUMP_IDLE;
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
    if (!fb_valid || fb == NULL || policy_jump.phase != POLICY_JUMP_IDLE ||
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
    /* 等待切模式后的高度平滑过渡到达 0.25 m 附近后再允许起跳。 */
    if (fabsf(current_height_target - POLICY_JUMP_STAND_HEIGHT_M) > 0.025f)
    {
        return false;
    }

    Policy_Jump_Reset(false, true);
    policy_jump.phase = POLICY_JUMP_CROUCH;
    return true;
}

static void Policy_Jump_LandingReach(float *reach_out, float *reach_rate_out)
{
    const float elapsed = policy_jump.age +
                          ((policy_jump.phase == POLICY_JUMP_FLIGHT) ? policy_jump.flight_start_elapsed : 0.0f);
    const float flight_age = fmaxf(0.0f, elapsed - policy_jump.extension_elapsed);
    const float nominal = fmaxf(2.0f * policy_jump.extension_velocity / POLICY_JUMP_GRAVITY_M_S2,
                                POLICY_JUMP_MIN_FLIGHT_REF_S);
    const float start = nominal - POLICY_JUMP_LANDING_REACH_S;
    const float u = wheelleg_clamp((flight_age - start) / POLICY_JUMP_LANDING_REACH_S, 0.0f, 1.0f);
    *reach_out = Policy_Smoothstep(u);
    *reach_rate_out = Policy_SmoothstepRate(u, POLICY_JUMP_LANDING_REACH_S);
}

static float Policy_Jump_HeightTarget(void)
{
    if (policy_jump.phase == POLICY_JUMP_CROUCH)
    {
        const float s = Policy_Smoothstep(policy_jump.age / POLICY_JUMP_CROUCH_S);
        return POLICY_JUMP_STAND_HEIGHT_M +
               (POLICY_JUMP_CROUCH_HEIGHT_M - POLICY_JUMP_STAND_HEIGHT_M) * s;
    }

    if (policy_jump.phase == POLICY_JUMP_THRUST || policy_jump.phase == POLICY_JUMP_FLIGHT)
    {
        if (!policy_jump.extension_reached)
        {
            return POLICY_JUMP_EXTENSION_HEIGHT_M;
        }
        const float elapsed = policy_jump.age +
                              ((policy_jump.phase == POLICY_JUMP_FLIGHT) ? policy_jump.flight_start_elapsed : 0.0f);
        const float flight_age = fmaxf(0.0f, elapsed - policy_jump.extension_elapsed);
        const float u = wheelleg_clamp(flight_age / POLICY_JUMP_RETRACTION_S, 0.0f, 1.0f);
        float span = policy_jump.extension_span - POLICY_JUMP_RETRACTION_DIST_M * Policy_Smoothstep(u);
        float span_rate = -POLICY_JUMP_RETRACTION_DIST_M * Policy_SmoothstepRate(u, POLICY_JUMP_RETRACTION_S);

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

    if (policy_jump.phase == POLICY_JUMP_LAND)
    {
        const float cap = (policy_jump.push_speed_xy >= POLICY_JUMP_MOVING_CUSHION_MIN_V_MPS)
                              ? POLICY_JUMP_MOVING_CUSHION_M
                              : POLICY_JUMP_LANDING_CUSHION_M;
        const float low = fmaxf(POLICY_JUMP_CROUCH_HEIGHT_M,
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

static float Policy_Jump_StateTime(void)
{
    static const float phase_durations[5] = {
        1.5f,
        POLICY_JUMP_CROUCH_TOTAL_S,
        POLICY_JUMP_THRUST_TIMEOUT_S,
        POLICY_JUMP_FLIGHT_TIMEOUT_S,
        POLICY_JUMP_LANDING_TIMEOUT_S,
    };
    const unsigned phase = (policy_jump.phase <= POLICY_JUMP_LAND)
                               ? (unsigned)policy_jump.phase
                               : (unsigned)POLICY_JUMP_LAND;
    const float progress = wheelleg_clamp(policy_jump.age / phase_durations[phase], 0.0f, 0.999f);
    return ((float)phase + progress) * 0.2f;
}

static void Policy_Jump_Step(float dt, const Control_JumpFeedback_t *fb, bool fb_valid,
                             float gravity_z, float wheel_speed_mps)
{
    if (policy_jump.phase == POLICY_JUMP_IDLE)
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
    const bool tilt_ok = (-gravity_z) >= cosf(POLICY_JUMP_STABLE_TILT_DEG * DegreesToRadians);

    if (policy_jump.phase == POLICY_JUMP_CROUCH)
    {
        if (age >= POLICY_JUMP_CROUCH_TOTAL_S - 1.0e-5f)
        {
            policy_jump.phase = POLICY_JUMP_THRUST;
            policy_jump.age = 0.0f;
            policy_jump.root_at_thrust = base_h;
            policy_jump.est_vz = fmaxf(0.0f, leg_vz);
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == POLICY_JUMP_THRUST)
    {
        policy_jump.push_speed_xy = fabsf(wheel_speed_mps);
        policy_jump.est_vz = wheelleg_clamp(policy_jump.est_vz + body_az * dt, -2.0f, 4.5f);
        const float vz_now = fmaxf(policy_jump.est_vz, leg_vz);
        if (fb_valid && vz_now > 0.15f && base_h > policy_jump.root_at_thrust + 0.01f)
        {
            policy_jump.launched = true;
        }

        const bool extended = fb_valid &&
                              min_leg_len >= POLICY_JUMP_EXT_LEG_LEN_M &&
                              min_leg_downward >= POLICY_JUMP_EXT_MIN_DEPTH_M;
        if (!policy_jump.extension_reached && policy_jump.launched && extended && tilt_ok)
        {
            policy_jump.extension_reached = true;
            policy_jump.extension_elapsed = age;
            policy_jump.extension_span = wheelleg_clamp(base_h, POLICY_JUMP_STAND_HEIGHT_M,
                                               POLICY_JUMP_EXTENSION_HEIGHT_M);
            policy_jump.extension_velocity = wheelleg_clamp(vz_now, 1.2f, 3.2f);
        }

        /* 离地确认：双轮支持力均低于 20 N 且机体竖直加速度跌入自由落体区（< -4 m/s^2）。 */
        const bool airborne = fb_valid && !any_contact && (body_az < POLICY_JUMP_AIRBORNE_AZ_MAX_M_S2);
        policy_jump.air_time = airborne ? (policy_jump.air_time + dt) : 0.0f;
        if (policy_jump.launched && policy_jump.air_time >= POLICY_JUMP_AIRBORNE_CONFIRM_S - 1.0e-5f)
        {
            if (!policy_jump.extension_reached)
            {
                policy_jump.extension_reached = true;
                policy_jump.extension_elapsed = age;
                policy_jump.extension_span = wheelleg_clamp(base_h, POLICY_JUMP_STAND_HEIGHT_M,
                                                   POLICY_JUMP_EXTENSION_HEIGHT_M);
                policy_jump.extension_velocity = wheelleg_clamp(vz_now, 1.2f, 3.2f);
            }
            policy_jump.flight_start_elapsed = age;
            policy_jump.phase = POLICY_JUMP_FLIGHT;
            policy_jump.age = 0.0f;
            return;
        }
        if (age >= POLICY_JUMP_THRUST_TIMEOUT_S)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == POLICY_JUMP_FLIGHT)
    {
        const float elapsed = age + policy_jump.flight_start_elapsed;
        const bool extended = fb_valid &&
                              min_leg_len >= POLICY_JUMP_EXT_LEG_LEN_M &&
                              min_leg_downward >= POLICY_JUMP_EXT_MIN_DEPTH_M;
        if (!policy_jump.extension_reached && !any_contact &&
            policy_jump.launched && extended && tilt_ok)
        {
            policy_jump.extension_reached = true;
            policy_jump.extension_elapsed = elapsed;
            policy_jump.extension_span = wheelleg_clamp(base_h, POLICY_JUMP_STAND_HEIGHT_M,
                                               POLICY_JUMP_EXTENSION_HEIGHT_M);
            policy_jump.extension_velocity = wheelleg_clamp(policy_jump.est_vz, 1.2f, 3.2f);
        }

        /* 着陆确认：支持力超过 20 N 且竖直加速度跳出自由落体区（> -3 m/s^2），或单轮冲击超过 80 N。 */
        const bool touched = fb_valid &&
                             ((any_contact && body_az > POLICY_JUMP_TOUCHDOWN_AZ_MIN_M_S2) ||
                              (max_force > POLICY_JUMP_TOUCHDOWN_FORCE_OVERRIDE_N));
        if (touched)
        {
            policy_jump.root_at_touch = wheelleg_clamp(base_h, POLICY_JUMP_TOUCH_HEIGHT_MIN_M,
                                              POLICY_JUMP_EXTENSION_HEIGHT_M);
            policy_jump.phase = POLICY_JUMP_LAND;
            policy_jump.age = 0.0f;
            policy_jump.stable_time = 0.0f;
            return;
        }
        if (age >= POLICY_JUMP_FLIGHT_TIMEOUT_S)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
        return;
    }

    if (policy_jump.phase == POLICY_JUMP_LAND)
    {
        const bool settled = both_contact &&
                             tilt_ok &&
                             fabsf(base_h - POLICY_JUMP_STAND_HEIGHT_M) < 0.045f &&
                             fabsf(leg_vz) < 0.18f &&
                             age >= (POLICY_JUMP_LANDING_TUCK_HOLD_S + POLICY_JUMP_SETTLE_S * 0.7f);
        policy_jump.stable_time = settled ? (policy_jump.stable_time + dt) : 0.0f;
        if (policy_jump.stable_time >= 0.10f - 1.0e-5f || age >= POLICY_JUMP_LANDING_TIMEOUT_S - 1.0e-5f)
        {
            Policy_Jump_Reset(true, policy_jump.trigger_latched);
            return;
        }
        policy_jump.age = age;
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
    ins_yaw_rad = INS_Info.Angle[IMU_ANGLE_INDEX_YAW];
    taskEXIT_CRITICAL();

    const float ch4_norm = Policy_NormalizeStick(ch4);
    if (jump_trigger_out != NULL)
    {
        *jump_trigger_out = ch4_norm;
    }

    if (integrate_commands && gyro_mode)
    {
        /* 小陀螺模式（带虚拟视角）：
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
                                   POLICY_PERIOD_S;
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
         *   - 空闲行走阶段忽略 ch4 调高，平滑收敛并锁定在起跳标称高度 0.25 m（ch4 专用于触发起跳）。 */
        Policy_Info.command[0] = Policy_NormalizeStick(ch3) * POLICY_MAX_VX_MPS;
        Policy_Info.command[1] = 0.0f;
        Policy_Info.command[2] = POLICY_YAW_STICK_SIGN * Policy_NormalizeStick(ch0) * POLICY_MAX_YAW_RATE_RAD_S;
        if (policy_jump.phase == POLICY_JUMP_IDLE)
        {
            const float dh = wheelleg_clamp(POLICY_JUMP_STAND_HEIGHT_M - Policy_Info.height_target_m,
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
