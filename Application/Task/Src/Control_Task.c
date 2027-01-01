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
#include "power_control.h"
#include "referee_system.h"

/* Hardware-to-MuJoCo (+Y left axis, URDF q=0) alignment tables configured in Config.h. */
const float Control_MotorSign[ACTION_DIM] = HW_MOTOR_SIGN_INIT;
const float Control_HipZeroOffsetRad[4] = HW_HIP_ZERO_OFFSET_RAD_INIT;

static bool control_torque_valid;
static float control_hip_kd;
static TickType_t control_torque_tick;
static uint32_t control_generation;
static SupportForceHistory_t support_history;
static PowerCtrl_TypeDef wheel_power_ctrl;

/* ===================== 脚本化翻倒自救（READY_RETRACT 由 Normal 策略替代） =====================
 * 移植自 rmcod2027_-infantry_-balance 提交 46637e2（翻倒自救1.1，堵转会自行重启）的
 * Chassis_Recovery_Update + READY_IDLE/WAIT_GRAVITY/SYNC/TURN_OVER/SWING/RETRY。
 * 参数宏与参考工程 Chassis_Control_Internal.h 一一对应。 */
#define SR_STILL_MS                 500U
#define SR_STILL_BODY_RATE_RAD_S    0.2f
#define SR_STILL_LEG_RATE_RAD_S     0.2f
#define SR_STILL_WHEEL_SPEED_MPS    0.3f
#define SR_JOINT_CONFIRM_MS         200U
#define SR_CONFIRM_TIMEOUT_MS       500U
#define SR_PI_WRAP                  3.1415926f
#define SR_SWING_WINDOW_MIN_RAD     2.8f
#define SR_WHEEL_RADIUS_M           0.058f
#define SR_MIN_ACCEL_M_S2           4.0f
#define SR_UP_COS                   0.96592583f
#define SR_TURN_RATE_RAD_S          2.5f
#define SR_SWING_RATE_RAD_S         (-SR_TURN_RATE_RAD_S)
#define SR_SWING_CRAWL_RAD_S        0.5f
#define SR_APPROACH_GAIN_S          2.0f
#define SR_TURN_LENGTH_M            0.32f
#define SR_CONTACT_MARGIN_RAD       1.80f
#define SR_ACCEL_FILTER_S           0.10f
#define SR_SYNC_TOL_RAD             0.06f
#define SR_SYNC_PAIR_TOL_RAD        0.02f
#define SR_SYNC_COMMON_TOL_RAD      0.08f
#define SR_STOP_RATE_RAD_S          0.08f
#define SR_SETTLE_MS                60U
#define SR_STALL_MS                 1200U
#define SR_RETRY_MAX                2U
#define SR_RETRY_MS                 500U
#define SR_STALL_SYNC_RAD           0.10f
#define SR_STALL_PAIR_RAD           0.04f
#define SR_TIMEOUT_MS               35000U
#define SR_RATE_KP                  16.0f
#define SR_SWING_RATE_KP            12.0f
#define SR_TURN_KP                  28.0f
#define SR_RATE_ACCEL_MAX           5.0f
#define SR_RATE_JERK_MAX            50.0f
#define SR_SWING_FALL_NM_S          150.0f
#define SR_SWING_EXIT_COS           0.92718385f
#define SR_SWING_EXIT_MS            100U
#define SR_RATE_KD                  0.04f
#define SR_RATE_FILTER_S            0.020f
#define SR_HOLD_KP                  25.0f
#define SR_LEG_TARGET_M             0.15f
#define SR_LEG_KP_N_M               2400.0f
#define SR_LEG_KD_N_S_M             100.0f
#define SR_LEG_FORCE_MIN_N          (-200.0f)
#define SR_LEG_FORCE_MAX_N          200.0f
#define SR_LEG_RATE_MPS             0.5f
#define SR_LEG_RAMP_MIN_M           0.14f
#define SR_LEG_RAMP_MAX_M           0.35f
#define SR_SWING_LEG_MIN_M          0.15f
#define SR_SWING_LEG_MAX_M          0.40f
#define SR_SWING_RISE_NM_S          60.0f
#define SR_SWING_TORQUE_MAX_NM      60.0f
#define SR_JOINT_MAX_NM             40.0f
#define SR_CONTROL_PERIOD_MS        2U
#define SR_MAX_DT_S                 0.002f

typedef struct
{
    float psi, psi_dot;        /* leg->Psi、相对机体的 leg->Psi_Dot */
    float length, length_rate; /* leg->L0、leg->L0_dot */
    float j[2][2];             /* J 第一列前髋 alpha1，第二列后髋 alpha2 */
    float gas_comp;            /* Support_GasSpringCompensation 输出 [N] */
    uint8_t valid;
} SelfRightLegInput;

typedef struct
{
    uint32_t now_ms;
    float dt_s;
    bool feedback_ok;          /* 六电机反馈新鲜无故障且双腿五连杆解算有效 */
    float accel[3];            /* INS_Info.Accel 比力 [m/s^2]，静止正立沿 +z */
    float up_x, up_z;          /* 世界向上方向在机体系 x/z 分量（= -INS_Info.Gravity[0]/[2]） */
    bool attitude_ok;
    float gyro[3];             /* INS_Info.Gyro [rad/s]，FLU */
    float wheel_speed[2];      /* 左右轮线速度 [m/s]（仅取绝对值） */
    SelfRightLegInput leg[2];  /* [0]=左腿（alpha1=position[0], alpha2=position[1]），[1]=右腿（position[3]/[2]） */
} SelfRightInput;

typedef struct
{
    SelfRightStage_e stage;
    float accel[3];
    uint32_t started_ms;
    bool started_ms_valid;
    uint32_t still_since_ms;
    bool still_tracking;
    uint32_t confirm_begin_ms;
    uint32_t confirm_since_ms;
    bool confirm_tracking;

    float direction;
    float sync_psi;
    float rate_ref[2];
    float planned_rate[2];
    float planned_accel[2];
    uint8_t holding[2];
    float hold_psi[2];
    uint8_t settling;
    uint32_t settled_since_ms;
    uint8_t refall_tracking;
    uint32_t refall_since_ms;
    uint8_t sync_stall_settling;
    uint8_t derivative_valid;
    float error_derivative[2];
    float previous_error[2];
    uint32_t last_motion_ms[2];
    uint8_t retry_count;
    uint32_t retry_since_ms;

    float leg_target[2];
    uint8_t leg_ref_initialized;
    float prev_swing_torque[2];
} SelfRightState;

/* 以下三个标志/状态跨任务共享，统一在临界区内读写；
 * self_right 结构体的清零与推进只在 Control_Task 上下文执行。 */
static SelfRightState self_right;
static bool self_right_run;
static bool self_right_start_pending;

static void SelfRight_StartReset(SelfRightState *s);
static bool SelfRight_Step(SelfRightState *s, const SelfRightInput *in, float torque[ACTION_DIM]);
static float sr_gas_spring_comp(unsigned side, const SupportVirtualLeg_t *leg);

/* Self-right five-bar state and 2 ms cadence (reference CHASSIS_CONTROL_PERIOD_MS = 2 ms).
 * Solved ONLY from reference joint_angle/joint_speed conventions (raw Hip_Motor axes),
 * independent of support_history which uses RL MuJoCo zero offsets. */
static SupportVirtualLeg_t sr_legs[2];
static uint32_t sr_last_step_ms;
static bool sr_step_has_run;
static float sr_hold_torque[ACTION_DIM];

void Control_SelfRightRequest(void)
{
    taskENTER_CRITICAL();
    if (!self_right_run)
        self_right_start_pending = true;
    taskEXIT_CRITICAL();
}

void Control_SelfRightStop(void)
{
    taskENTER_CRITICAL();
    self_right_start_pending = false;
    self_right_run = false;
    taskEXIT_CRITICAL();
}

bool Control_SelfRightActive(void)
{
    taskENTER_CRITICAL();
    const bool active = self_right_run;
    taskEXIT_CRITICAL();
    return active;
}

SelfRightStage_e Control_SelfRightStage(void)
{
    taskENTER_CRITICAL();
    const SelfRightStage_e stage = self_right_run ? self_right.stage : SR_OFF;
    taskEXIT_CRITICAL();
    return stage;
}

void Control_ReadDrivePlan(float *load, float *limit_mps, float *cut_loss)
{
    taskENTER_CRITICAL();
    *load = wheel_power_ctrl.drive_load;
    *limit_mps = wheel_power_ctrl.drive_limit_mps;
    *cut_loss = wheel_power_ctrl.cut_loss;
    taskEXIT_CRITICAL();
}
volatile SupperCap_Info_Typedef SupperCap_Info;

Control_SupportForce_Typedef Control_SupportForce;

static void Control_SupportForce_Init(void);
static void Control_SupportForce_Update(void);
static float Support_GasSpringCompensation(const SupportVirtualLeg_t *leg);
static uint8_t Support_SolveVirtualLeg(SupportVirtualLeg_t *leg,
                                       float alpha1_front, float alpha2_rear,
                                       float alpha1_dot, float alpha2_dot);

void Control_Task(void const *argument)
{
    (void)argument;
    Control_SupportForce_Init();
    PowerCtrl_Init(&wheel_power_ctrl);
    TickType_t last_wake = xTaskGetTickCount();
    TickType_t previous_tick = last_wake;
    float action[ACTION_DIM];
    HipHandover handover = {0};
    uint32_t follow_started_ms = 0;
    bool follow_start = false;
    RecoveryMotion motion = {0};
    float position[ACTION_DIM];
    float velocity[ACTION_DIM];
    /* 离线台架沿用 50 W / 60 J，不覆盖真实裁判数据。 */
    uint32_t last_meter_sequence = 0;
    for (;;)
    {
        /* 每周期更新轮端法向支持力估计与离地检测（内部按 2 ms 节拍执行差分，与 DM8009 反馈率一致）。 */
        Control_SupportForce_Update();

        /* 在本任务上下文消费自救启动/复位请求，避免跨任务 memset self_right。 */
        bool sr_tick;
        taskENTER_CRITICAL();
        if (self_right_start_pending && !self_right_run)
        {
            SelfRight_StartReset(&self_right);
            memset(sr_legs, 0, sizeof sr_legs);
            memset(sr_hold_torque, 0, sizeof sr_hold_torque);
            sr_last_step_ms = 0U;
            sr_step_has_run = false;
            self_right_run = true;
        }
        self_right_start_pending = false;
        sr_tick = self_right_run;
        taskEXIT_CRITICAL();

        float torque[ACTION_DIM] = {0};
        float demand = 0.0f;
        float drive_limit_mps = 0.0f;
        bool jump_active = false;
        /* Only compute closed-loop torques while Comm_Task has armed the chassis
         * and both policy actions and all 6 motor feedbacks are fresh and fault-free. */
        bool recovering = false, waiting = false;
        Chassis_Mode_e mode;
        const uint32_t generation = Policy_GetGeneration();
        const bool armed = Comm_ReadPolicyState(&mode);
        const bool joint_fb_ok = Control_ReadJointFeedback(position, velocity);
        bool valid = armed && Policy_ReadLatestControl(action, &jump_active, &recovering, &waiting) &&
                     joint_fb_ok;
        const TickType_t now = xTaskGetTickCount();
        const float dt = (float)(now - previous_tick) / (float)configTICK_RATE_HZ;
        previous_tick = now;
        float kd = 0.0f;

        if (sr_tick)
        {
            /* 自救期间禁用动作/运动看门狗，轮力矩始终为 0，髋部 MIT kp=0、kd=0（同参考 CAN 下发）。 */
            motion = (RecoveryMotion){0};
            recovering = true;
            jump_active = false;
            waiting = false;

            float ins_accel[3], ins_gravity[3], ins_gyro[3];
            float raw_pos[4], raw_vel[4];
            bool all_hips_enabled = true;
            taskENTER_CRITICAL();
            memcpy(ins_accel, INS_Info.Accel, sizeof ins_accel);
            memcpy(ins_gravity, INS_Info.Gravity, sizeof ins_gravity);
            memcpy(ins_gyro, INS_Info.Gyro, sizeof ins_gyro);
            for (unsigned i = 0; i < 4U; ++i)
            {
                raw_pos[i] = Hip_Motor[i].Data.Position;
                raw_vel[i] = Hip_Motor[i].Data.Velocity;
                if (Hip_Motor[i].Data.State != 1U)
                    all_hips_enabled = false;
            }
            taskEXIT_CRITICAL();

            /* 按参考 Balance_Input.c 原公式构造模型关节角与角速度。
             * 物理对应（按 CAN ID 核对）：DM[0]=0x02=Hip_Motor[0] 左小腿(alpha1)，
             * DM[1]=0x01=Hip_Motor[1] 左大腿(alpha2)，DM[3]=0x03=Hip_Motor[3] 右小腿(alpha1)，
             * DM[2]=0x04=Hip_Motor[2] 右大腿(alpha2)。 */
            float ja[4], js[4];
            ja[0] = raw_pos[0] + 2.28543f;
            ja[1] = raw_pos[1] + PI + 0.43791f;
            ja[2] = -(raw_pos[3] - 2.28543f);
            ja[3] = -(raw_pos[2] - 0.43791f) + PI;
            js[0] = raw_vel[0];
            js[1] = raw_vel[1];
            js[2] = -raw_vel[3];
            js[3] = -raw_vel[2];

            const uint32_t now_ms = HAL_GetTick();
            const uint32_t elapsed_ms = now_ms - sr_last_step_ms;
            const bool do_step = !sr_step_has_run || elapsed_ms >= SR_CONTROL_PERIOD_MS;
            float torque_cmd[ACTION_DIM];
            memcpy(torque_cmd, sr_hold_torque, sizeof torque_cmd);
            bool sr_ok = true;

            if (do_step)
            {
                const float sr_dt = sr_step_has_run ? (float)elapsed_ms * 0.001f
                                                    : (float)SR_CONTROL_PERIOD_MS * 0.001f;
                /* 与参考 500 Hz 相同节拍更新五连杆与 0.15 滤波 */
                Support_SolveVirtualLeg(&sr_legs[0], ja[0], ja[1], js[0], js[1]);
                Support_SolveVirtualLeg(&sr_legs[1], ja[2], ja[3], js[2], js[3]);

                SelfRightInput in;
                memset(&in, 0, sizeof in);
                in.now_ms = now_ms;
                in.dt_s = sr_dt;
                memcpy(in.gyro, ins_gyro, sizeof in.gyro);
                memcpy(in.accel, ins_accel, sizeof in.accel);
                in.up_x = -ins_gravity[0];
                in.up_z = -ins_gravity[2];
                const float g_sq = ins_gravity[0] * ins_gravity[0] +
                                   ins_gravity[1] * ins_gravity[1] +
                                   ins_gravity[2] * ins_gravity[2];
                in.attitude_ok = isfinite(g_sq) && g_sq > 0.5f && g_sq < 1.5f &&
                                 isfinite(in.up_x) && isfinite(in.up_z);
                in.wheel_speed[0] = velocity[4] * WHEEL_RADIUS_M;
                in.wheel_speed[1] = velocity[5] * WHEEL_RADIUS_M;

                for (unsigned side = 0; side < 2U; ++side)
                {
                    const SupportVirtualLeg_t *leg = &sr_legs[side];
                    SelfRightLegInput *dst = &in.leg[side];
                    dst->psi = leg->Psi;
                    dst->psi_dot = leg->Psi_Dot;
                    dst->length = leg->L0;
                    dst->length_rate = leg->L0_dot;
                    for (unsigned r = 0; r < 2U; ++r)
                        for (unsigned c = 0; c < 2U; ++c)
                            dst->j[r][c] = leg->J[r][c];
                    dst->valid = (leg->valid != 0U && joint_fb_ok) ? 1U : 0U;
                    dst->gas_comp = sr_gas_spring_comp(side, leg);
                }
                /* SR_CONFIRM 起要求四髋真实处于使能态(State==1)，失能期间的离线反馈在 WAIT_STILL 单独放行。 */
                in.feedback_ok = joint_fb_ok && all_hips_enabled && in.leg[0].valid && in.leg[1].valid;

                sr_ok = SelfRight_Step(&self_right, &in, torque_cmd);
                if (sr_ok)
                    memcpy(sr_hold_torque, torque_cmd, sizeof sr_hold_torque);
                sr_last_step_ms = now_ms;
                sr_step_has_run = true;
            }
            if (sr_ok)
                memcpy(torque, torque_cmd, sizeof torque);
            if (!sr_ok)
            {
                taskENTER_CRITICAL();
                self_right_run = false;
                self_right_start_pending = false;
                taskEXIT_CRITICAL();
                self_right.stage = SR_OFF;
                Policy_EmergencyStop();
                valid = false;
            }
            else if (!armed || Policy_GetState() != POLICY_RUNNING || generation != Policy_GetGeneration())
            {
                taskENTER_CRITICAL();
                self_right_run = false;
                self_right_start_pending = false;
                taskEXIT_CRITICAL();
                self_right.stage = SR_OFF;
                valid = false;
            }
            else
            {
                valid = true;
                /* 让 HipHandover 以本拍脚本力矩为起点，交接到 Normal 策略时平滑过渡。 */
                handover.initialized = true;
                handover.recovering = false;
                handover.kd = 0.0f;
                handover.blend = 0.0f;
                memcpy(handover.torque, torque, 4U * sizeof(float));
            }
        }
        else
        {
            if (!armed || (valid && !recovering && !motion.stopped) || (valid && recovering && waiting))
                motion = (RecoveryMotion){0};
            if (valid && recovering && !waiting)
            {
                float gyro[3];
                taskENTER_CRITICAL();
                memcpy(gyro, INS_Info.Gyro, sizeof gyro);
                taskEXIT_CRITICAL();
                if (dt >= CONTROL_TORQUE_TIMEOUT_MS * .001f)
                    motion.stopped = true;
                valid = RecoveryMotion_Update(&motion, position, velocity, gyro, dt);
            }
            valid = valid && !motion.stopped;
            if (valid && !waiting)
            {
                Wheelleg_MotorTorqueMode(torque, action, position, velocity, jump_active || recovering);
                /* 双轮功率控制（仅约束轮电机 torque[4..5]，不干预髋关节 torque[0..3]）。 */
                taskENTER_CRITICAL();
                const float ref_limit_w = Referee_System_Info.robot_status.chassis_power_limit;
                const float buf_energy_j = Referee_System_Info.power_heat_data.buffer_energy;
                const SupperCap_Info_Typedef meter = SupperCap_Info;
                taskEXIT_CRITICAL();

                const bool meter_ok = meter.wheels_fresh &&
                                      HAL_GetTick() - meter.received_ms <= POWER_METER_MAX_AGE_MS && isfinite(meter.Power);
                if (meter.sequence != last_meter_sequence)
                {
                    last_meter_sequence = meter.sequence;
                    if (meter_ok)
                    {
                        /* 同一物理轴下电流和速度的符号一致，不需要策略坐标变换。 */
                        float tau[2], omega[2];
                        for (unsigned i = 0; i < 2; ++i)
                        {
                            tau[i] = meter.current_raw[i] * (M3508_OUTPUT_TORQUE_PER_AMP / C620_COMMANDS_PER_AMP);
                            omega[i] = meter.wheel_rpm[i] * RPM_TO_RAD;
                        }
                        PowerCtrl_Observe(&wheel_power_ctrl, tau, omega, meter.Power, POWER_METER_WHEELS_ONLY);
                    }
                }
                SupperCap_Info.Buffer_Energy = ref_limit_w > 0 ? buf_energy_j : 60.0f;
                PowerCtrl_Limit(&wheel_power_ctrl, &torque[4], &velocity[4],
                                ref_limit_w > 0 ? ref_limit_w : 80.0f,
                                SupperCap_Info.Buffer_Energy);
                /* 限幅前需求和新鲜的双轮电功率取较大值，掉线后只使用模型。
                 * 前端预算随 RLS 和缓冲能量变化，不向后端传递降额后的功率。 */
                const float raw = wheel_power_ctrl.est_power_raw_w;
                const float power = (meter_ok && POWER_METER_WHEELS_ONLY) ? fmaxf(raw, meter.Power) : raw;
                demand = wheelleg_clamp(power / wheel_power_ctrl.max_power_w, 0.0f, 1.25f);
                drive_limit_mps = PowerCtrl_CruiseLimit(&wheel_power_ctrl, WHEEL_RADIUS_M);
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

            /* Bound only initial Follow feedforward. Local damping stays active.
             * Start at the first valid action, not at the enable request. */
            if (!valid || recovering || mode != Chassis_Follow)
                follow_start = false;
            else if (!handover.initialized)
            {
                follow_start = true;
                follow_started_ms = HAL_GetTick();
            }
            if (follow_start)
            {
                const uint32_t elapsed = HAL_GetTick() - follow_started_ms;
                const float limit = FOLLOW_START_HIP_NM_S * (elapsed + 1U) * .001f;
                for (unsigned i = 0; i < 4; ++i)
                    torque[i] = wheelleg_clamp(torque[i], -limit, limit);
                if (elapsed >= 100U)
                    follow_start = false;
            }
            if (valid && recovering && waiting)
            {
                memset(torque, 0, sizeof torque);
                handover.initialized = true;
                handover.recovering = true;
                handover.kd = 0.0f;
                handover.blend = 0.0f;
                memset(handover.torque, 0, sizeof handover.torque);
            }
            else
            {
                kd = HipHandover_Update(&handover, torque, velocity, valid, jump_active, recovering, dt);
                if (valid && recovering)
                    Recovery_LimitTorque(&handover, torque, velocity, motion.age);
            }
        }
        taskENTER_CRITICAL();
        /* Revoke torques computed across a concurrent stop/model switch. */
        if (valid && (Policy_GetState() != POLICY_RUNNING || generation != Policy_GetGeneration()))
            valid = false;
        if (!valid)
            memset(torque, 0, sizeof torque);
        control_generation = generation;
        /* 按控制周期统计需求，避免 50 Hz 策略只看到瞬间的功率尖峰。 */
        if (valid && !waiting && !recovering && !jump_active &&
            isfinite(wheel_power_ctrl.est_power_raw_w) && wheel_power_ctrl.max_power_w > 0.0f)
        {
            wheel_power_ctrl.drive_limit_mps = drive_limit_mps;
            const float alpha = dt / (0.04f + dt);
            wheel_power_ctrl.drive_load += alpha * (demand - wheel_power_ctrl.drive_load);
            wheel_power_ctrl.cut_loss += alpha * (1.0f - wheel_power_ctrl.torque_scale - wheel_power_ctrl.cut_loss);
        }
        else
        {
            wheel_power_ctrl.drive_limit_mps = 0.0f;
            wheel_power_ctrl.drive_load = 0.0f;
            wheel_power_ctrl.cut_loss = 0.0f;
        }
        memcpy(Policy_Info.torque, torque, sizeof Policy_Info.torque);
        control_torque_valid = valid;
        control_hip_kd = valid ? kd : 0.0f;
        control_torque_tick = xTaskGetTickCount();
        taskEXIT_CRITICAL();
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(CONTROL_PERIOD_MS));
    }
}
/* 读取最新关节位置/速度反馈，若返回 true 则 position[ACTION_DIM] 与 velocity[ACTION_DIM] 已更新且有效。 */
bool Control_ReadJointFeedback(float position[ACTION_DIM], float velocity[ACTION_DIM])
{
    bool fresh = true;
    taskENTER_CRITICAL();
    const uint32_t now_ms = HAL_GetTick();
    for (size_t i = 0; i < 4; ++i)
    {
        /* Convert physical DM8009 shaft angle/speed to MuJoCo +Y / URDF-zero coordinates
         * expected by the policy codec and Wheelleg_MotorTorque(). */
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

bool Control_ReadLatestTorque(float torque[ACTION_DIM], float *hip_kd)
{
    taskENTER_CRITICAL();
    const TickType_t age = xTaskGetTickCount() - control_torque_tick;
    const bool valid = control_torque_valid &&
                       Policy_GetState() == POLICY_RUNNING &&
                       control_generation == Policy_GetGeneration() &&
                       age < pdMS_TO_TICKS(CONTROL_TORQUE_TIMEOUT_MS);
    if (valid)
    {
        memcpy(torque, Policy_Info.torque, sizeof Policy_Info.torque);
        if (hip_kd != NULL)
            *hip_kd = control_hip_kd;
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

    /* Read chassis pitch (nose-down positive) and pitch rate from FLU vectors. */
    const float body_pitch = imu_ok ? atan2f(ins_gravity[0], -ins_gravity[2]) : 0.0f;
    const float body_pitch_rate = imu_ok ? ins_gyro[1] : 0.0f;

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

// 读取跳跃阶段的轮端法向支持力、腿长、腿下垂高度、腿轴向速度、底盘离地高度与竖直加速度。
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

/* ===================== 脚本化翻倒自救静态实现 ===================== */

/* 左右共用镜像后的单侧含轮质心表（L0, a, b 单位 m），见参考文档 7.5 节。 */
static const struct
{
    float length, a, b;
} sr_leg_com[] = {
    {0.150f, 0.052854f, 0.058461f},
    {0.160f, 0.058941f, 0.058237f},
    {0.180f, 0.070713f, 0.057560f},
    {0.200f, 0.082089f, 0.056625f},
    {0.220f, 0.093184f, 0.055461f},
    {0.240f, 0.104074f, 0.054078f},
    {0.260f, 0.114811f, 0.052473f},
    {0.280f, 0.125433f, 0.050635f},
    {0.300f, 0.135967f, 0.048543f},
    {0.320f, 0.146433f, 0.046168f},
    {0.340f, 0.156846f, 0.043467f},
    {0.350f, 0.162037f, 0.041977f},
    {0.360f, 0.167219f, 0.040381f},
    {0.380f, 0.177560f, 0.036817f},
    {0.400f, 0.187879f, 0.032630f},
};

static float sr_wrap_pi(float angle)
{
    return atan2f(sinf(angle), cosf(angle));
}

static void SelfRight_StartReset(SelfRightState *s)
{
    memset(s, 0, sizeof(*s));
    s->stage = SR_WAIT_STILL;
}

/* 与参考 46637e2 Chassis_Gas_Spring_Compensation 完全一致（实车数据拟合多项式，单位 N）。 */
static float sr_gas_spring_comp(unsigned side, const SupportVirtualLeg_t *leg)
{
    static const struct
    {
        float min_length_m, constant_N, linear_N, quadratic_N;
    } gas_spring_fit[2] = {
        {0.170f, -147.9663f, -24.6034f, 11.8386f},
        {0.173f, -157.9015f, -20.2749f, 12.7075f},
    };
    if (side >= 2U)
        return NAN;
    const float theta = PI + leg->Alpha4_A_Passive - leg->Alpha2_A_Thigh;
    if (!leg->valid || !isfinite(leg->L0) || leg->L0 <= 0.0f ||
        !isfinite(theta) || fabsf(sinf(theta)) < 1.0e-5f)
        return NAN;
    const float length = wheelleg_clamp(leg->L0, gas_spring_fit[side].min_length_m, 0.345f);
    const float x = (length - 0.260f) * 10.0f;
    return gas_spring_fit[side].constant_N
         + x * (gas_spring_fit[side].linear_N + x * gas_spring_fit[side].quadratic_N);
}

static float sr_swing_gravity(const SelfRightLegInput *leg, float up_x, float up_z)
{
    const float weight_N = 2.067112f * 9.81f;
    const unsigned last = sizeof(sr_leg_com) / sizeof(sr_leg_com[0]) - 1U;
    const float length = wheelleg_clamp(leg->length, sr_leg_com[0].length, sr_leg_com[last].length);
    unsigned i = 0U;
    while (i + 1U < last && length > sr_leg_com[i + 1U].length)
        ++i;

    const float ratio = (length - sr_leg_com[i].length)
        / (sr_leg_com[i + 1U].length - sr_leg_com[i].length);
    const float a = sr_leg_com[i].a + ratio * (sr_leg_com[i + 1U].a - sr_leg_com[i].a);
    const float b = sr_leg_com[i].b + ratio * (sr_leg_com[i + 1U].b - sr_leg_com[i].b);
    const float sn = sinf(leg->psi);
    const float cs = cosf(leg->psi);
    return weight_N * (up_x * (-a * sn - b * cs) + up_z * (-a * cs + b * sn));
}

static void sr_enter(SelfRightState *s, SelfRightStage_e stage, uint32_t now_ms)
{
    s->stage = stage;
    s->refall_tracking = 0U;
    s->settling = 0U;
    s->sync_stall_settling = 0U;
    s->derivative_valid = 0U;
    for (unsigned i = 0; i < 2; ++i)
    {
        s->rate_ref[i] = 0.0f;
        if (stage == SR_WAIT_GRAVITY || stage == SR_RETRY)
        {
            s->planned_rate[i] = 0.0f;
            s->planned_accel[i] = 0.0f;
        }
        s->holding[i] = 0U;
        s->last_motion_ms[i] = now_ms;
    }
    if (stage != SR_TURN_OVER)
        s->leg_ref_initialized = 0U;
}

static void sr_plan_turn(SelfRightState *s, float pitch, uint32_t now_ms)
{
    sr_enter(s, SR_SYNC, now_ms);
    const float cs = cosf(pitch);
    const float hip_height = 0.280836f * fabsf(sinf(pitch)) + 0.081032f * fabsf(cs)
        + 0.033795f * cs;
    const float offset = acosf(wheelleg_clamp((hip_height - SR_WHEEL_RADIUS_M)
        / SR_TURN_LENGTH_M, -1.0f, 1.0f)) + SR_CONTACT_MARGIN_RAD;
    s->direction = pitch >= 0.0f ? 1.0f : -1.0f;
    s->sync_psi = sr_wrap_pi(0.5f * PI - pitch
        - s->direction * fminf(offset, PI));
}

static void sr_position_legs(SelfRightState *s, const SelfRightInput *in)
{
    const uint32_t now = in->now_ms;
    const bool sync = s->stage == SR_SYNC;
    const float errors[2] = {
        sr_wrap_pi(s->sync_psi - in->leg[0].psi),
        sr_wrap_pi(s->sync_psi - in->leg[1].psi)
    };
    const uint8_t aligned = sync && fabsf(errors[0] - errors[1]) <= SR_SYNC_PAIR_TOL_RAD
        && fabsf(errors[0]) <= SR_SYNC_COMMON_TOL_RAD
        && fabsf(errors[1]) <= SR_SYNC_COMMON_TOL_RAD;
    float sync_tol = aligned ? SR_SYNC_COMMON_TOL_RAD : SR_SYNC_TOL_RAD;
    s->sync_stall_settling = sync && (s->sync_stall_settling
        || now - s->last_motion_ms[0] >= SR_STALL_MS
        || now - s->last_motion_ms[1] >= SR_STALL_MS)
        && fabsf(errors[0] - errors[1]) <= SR_STALL_PAIR_RAD
        && fabsf(errors[0]) <= SR_STALL_SYNC_RAD && fabsf(errors[1]) <= SR_STALL_SYNC_RAD
        && fabsf(in->leg[0].psi_dot) <= SR_STOP_RATE_RAD_S
        && fabsf(in->leg[1].psi_dot) <= SR_STOP_RATE_RAD_S
        && fabsf(in->leg[0].length - SR_TURN_LENGTH_M) <= 0.025f
        && fabsf(in->leg[1].length - SR_TURN_LENGTH_M) <= 0.025f;
    if (s->sync_stall_settling)
        sync_tol = SR_STALL_SYNC_RAD;
    uint8_t settled = 1U;
    for (unsigned i = 0; i < 2; ++i)
    {
        const SelfRightLegInput *leg = &in->leg[i];
        const float error = errors[i];
        const float angle = fabsf(leg->psi);
        const uint8_t reached = sync ? fabsf(error) <= sync_tol
                                     : (angle > SR_SWING_WINDOW_MIN_RAD && angle < SR_PI_WRAP);
        if (reached)
        {
            if (!s->holding[i])
                s->hold_psi[i] = sync ? s->sync_psi : leg->psi;
            s->rate_ref[i] = 0.0f;
        }
        else if (sync)
        {
            const float cap = fminf(SR_TURN_RATE_RAD_S,
                                    SR_SWING_CRAWL_RAD_S + SR_APPROACH_GAIN_S * fabsf(error));
            s->rate_ref[i] = wheelleg_clamp(4.0f * error, -cap, cap);
        }
        else
        {
            const float remaining = leg->psi + SR_SWING_WINDOW_MIN_RAD;
            s->rate_ref[i] = angle <= SR_SWING_WINDOW_MIN_RAD
                ? fmaxf(SR_SWING_RATE_RAD_S, -SR_SWING_CRAWL_RAD_S - SR_APPROACH_GAIN_S * remaining)
                : SR_SWING_RATE_RAD_S;
        }
        if (s->holding[i] != reached)
        {
            s->error_derivative[i] = 0.0f;
            s->previous_error[i] = s->planned_rate[i] - leg->psi_dot;
        }
        s->holding[i] = reached;
        if (!reached || fabsf(leg->psi_dot) > SR_STOP_RATE_RAD_S ||
            (sync && fabsf(leg->length - SR_TURN_LENGTH_M) > 0.025f))
            settled = 0U;
    }
    if (!settled)
    {
        s->settling = 0U;
    }
    else if (!s->settling)
    {
        s->settling = 1U;
        s->settled_since_ms = now;
    }
    else if (s->stage != SR_HANDOFF && now - s->settled_since_ms >= SR_SETTLE_MS)
    {
        /* 参考此处进入 READY_RETRACT；本工程在此进入 SR_HANDOFF 并交给 Normal 策略。 */
        sr_enter(s, sync ? SR_TURN_OVER : SR_HANDOFF, now);
    }
}

static void sr_plan_rate(SelfRightState *s, unsigned side, float dt)
{
    if (dt <= 0.0f)
        return;
    const float delta = s->rate_ref[side] - s->planned_rate[side];
    const float da = SR_RATE_JERK_MAX * dt;
    const float need = fabsf(delta) / dt;
    const float n = floorf(0.5f + sqrtf(0.25f + 2.0f * need / da));
    const float limit = fminf(SR_RATE_ACCEL_MAX, need / n + 0.5f * (n - 1.0f) * da);
    const float previous = s->planned_accel[side];
    s->planned_accel[side] = wheelleg_clamp(copysignf(limit, delta), previous - da, previous + da);
    s->planned_rate[side] += s->planned_accel[side] * dt;
}

static float sr_rate_torque(SelfRightState *s, unsigned side, float dt, float psi, float psi_dot)
{
    sr_plan_rate(s, side, fminf(dt, SR_MAX_DT_S));
    const float error = s->planned_rate[side] - psi_dot;
    if (s->derivative_valid && dt > 0.0f)
    {
        const float derivative = (error - s->previous_error[side]) / dt;
        s->error_derivative[side] += dt / (SR_RATE_FILTER_S + dt)
            * (derivative - s->error_derivative[side]);
    }
    s->previous_error[side] = error;
    float kp = SR_RATE_KP;
    if (s->stage == SR_TURN_OVER)
        kp = SR_TURN_KP;
    else if (s->stage == SR_SWING)
        kp = SR_SWING_RATE_KP;
    float torque = kp * error + SR_RATE_KD * s->error_derivative[side];
    if (s->holding[side])
        torque += SR_HOLD_KP * sr_wrap_pi(s->hold_psi[side] - psi);
    return torque;
}

static bool SelfRight_Step(SelfRightState *s, const SelfRightInput *in, float torque[ACTION_DIM])
{
    memset(torque, 0, ACTION_DIM * sizeof(float));
    if (s->stage == SR_OFF)
        return true;

    const uint32_t now = in->now_ms;
    const float dt = in->dt_s;
    const float *raw = in->accel;
    const float raw_sq = raw[0] * raw[0] + raw[1] * raw[1] + raw[2] * raw[2];

    /* 参考 Chassis_Recovery_Update + Chassis_Recovery.c：静止等待期间髋电机失能（由 Comm_Task 发
     * Motor_Disable 并暂停髋 MIT 帧），下一状态 SR_CONFIRM 再发 Motor_Enable 并确认反馈。
     * 失能时髋反馈可能中断（feedback_ok=false）：与参考一致跳过腿速项，只查机身角速度与轮速。 */
    if (s->stage == SR_WAIT_STILL)
    {
        const float swing_rate_l = in->leg[0].psi_dot + in->gyro[1];
        const float swing_rate_r = in->leg[1].psi_dot + in->gyro[1];
        const bool base_stable = isfinite(raw_sq) && isfinite(in->gyro[0]) && isfinite(in->gyro[1]) &&
            isfinite(in->gyro[2]) && isfinite(in->wheel_speed[0]) && isfinite(in->wheel_speed[1]) &&
            fabsf(in->gyro[0]) <= SR_STILL_BODY_RATE_RAD_S
            && fabsf(in->gyro[1]) <= SR_STILL_BODY_RATE_RAD_S
            && fabsf(in->gyro[2]) <= SR_STILL_BODY_RATE_RAD_S
            && fabsf(in->wheel_speed[0]) <= SR_STILL_WHEEL_SPEED_MPS
            && fabsf(in->wheel_speed[1]) <= SR_STILL_WHEEL_SPEED_MPS;
        const bool leg_rate_ok = !in->feedback_ok
            || (in->leg[0].valid && in->leg[1].valid &&
                fabsf(swing_rate_l) <= SR_STILL_LEG_RATE_RAD_S &&
                fabsf(swing_rate_r) <= SR_STILL_LEG_RATE_RAD_S);
        const bool stable = base_stable && leg_rate_ok;
        s->prev_swing_torque[0] = s->prev_swing_torque[1] = 0.0f;
        if (!stable)
        {
            s->still_tracking = false;
            return true;
        }
        if (!s->still_tracking)
        {
            s->still_since_ms = now;
            s->still_tracking = true;
        }
        if ((uint32_t)(now - s->still_since_ms) < SR_STILL_MS)
            return true;
        s->still_tracking = false;
        s->stage = SR_CONFIRM;
        s->confirm_begin_ms = now;
        s->confirm_tracking = false;
        return true;
    }

    /* 参考 ready_update：关节反馈连续确认 200 ms，500 ms 未完成则判超时锁存。 */
    if (s->stage == SR_CONFIRM)
    {
        s->prev_swing_torque[0] = s->prev_swing_torque[1] = 0.0f;
        if (now - s->confirm_begin_ms >= SR_CONFIRM_TIMEOUT_MS)
            return false;
        if (!in->feedback_ok)
        {
            s->confirm_tracking = false;
            return true;
        }
        if (!s->confirm_tracking)
        {
            s->confirm_since_ms = now;
            s->confirm_tracking = true;
        }
        if (now - s->confirm_since_ms < SR_JOINT_CONFIRM_MS)
            return true;
        s->stage = SR_IDLE;
    }

    /* 参考 input_valid 故障规则：确认完成后反馈或五连杆/姿态失效立即退出。 */
    if (!in->feedback_ok || !in->leg[0].valid || !in->leg[1].valid || !in->attitude_ok)
        return false;

    float *acc = s->accel;
    if (s->stage == SR_IDLE || s->stage == SR_WAIT_GRAVITY)
        memcpy(acc, raw, sizeof(s->accel));
    else
    {
        const float alpha = dt / (SR_ACCEL_FILTER_S + dt);
        for (unsigned i = 0; i < 3; ++i)
            acc[i] += alpha * (raw[i] - acc[i]);
    }
    const float magnitude = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    if (s->stage == SR_IDLE)
    {
        s->started_ms = now;
        s->started_ms_valid = true;
    }
    if (!isfinite(raw_sq) || !isfinite(magnitude) || !s->started_ms_valid ||
        now - s->started_ms >= SR_TIMEOUT_MS)
        return false;

    const bool low_force = raw_sq < SR_MIN_ACCEL_M_S2 * SR_MIN_ACCEL_M_S2;
    bool retry_unload = false;
    if (s->stage == SR_HANDOFF)
    {
        /* 保持交接姿态，退出只能由 Policy_Task 调 Control_SelfRightStop。 */
    }
    else if (s->stage == SR_RETRY && now - s->retry_since_ms < SR_RETRY_MS)
    {
        retry_unload = true;
    }
    else if (low_force || magnitude < SR_MIN_ACCEL_M_S2 ||
             hypotf(acc[0], acc[2]) < 0.1f * magnitude)
    {
        if (s->stage != SR_WAIT_GRAVITY)
            sr_enter(s, SR_WAIT_GRAVITY, now);
    }
    else if (s->stage == SR_SWING)
    {
        if (acc[2] >= SR_SWING_EXIT_COS * magnitude)
            s->refall_tracking = 0U;
        else if (!s->refall_tracking)
        {
            s->refall_tracking = 1U;
            s->refall_since_ms = now;
        }
        else if (now - s->refall_since_ms >= SR_SWING_EXIT_MS)
            sr_plan_turn(s, atan2f(-acc[0], acc[2]), now);
    }
    else if (acc[2] >= SR_UP_COS * magnitude)
    {
        sr_enter(s, SR_SWING, now);
    }
    else if (s->stage != SR_SYNC && s->stage != SR_TURN_OVER)
    {
        sr_plan_turn(s, atan2f(-acc[0], acc[2]), now);
    }

    if (!retry_unload && (s->stage == SR_SYNC || s->stage == SR_SWING || s->stage == SR_HANDOFF))
        sr_position_legs(s, in);
    if (!retry_unload && s->stage == SR_TURN_OVER)
    {
        const float lead = s->direction * sr_wrap_pi(in->leg[0].psi - in->leg[1].psi);
        for (unsigned i = 0; i < 2; ++i)
        {
            const float offset = i == 0U ? lead : -lead;
            s->rate_ref[i] = s->direction * wheelleg_clamp(
                SR_TURN_RATE_RAD_S - 5.0f * offset, 0.0f, SR_TURN_RATE_RAD_S);
        }
    }

    if (!retry_unload && s->stage != SR_HANDOFF)
    {
        for (unsigned i = 0; i < 2; ++i)
        {
            const float ref = s->rate_ref[i];
            const float rate = in->leg[i].psi_dot;
            if (ref == 0.0f || rate * copysignf(1.0f, ref) >= SR_STOP_RATE_RAD_S)
                s->last_motion_ms[i] = now;
            else if (now - s->last_motion_ms[i] >= SR_STALL_MS)
            {
                if (s->retry_count >= SR_RETRY_MAX)
                    return false;
                ++s->retry_count;
                s->retry_since_ms = now;
                sr_enter(s, SR_RETRY, now);
                retry_unload = true;
                break;
            }
        }
    }

    /* 腿长参考（对应参考 Chassis_StartBalance_Target + Chassis_Reference_Ramp_Legs）。 */
    const float leg_base_target = (s->stage == SR_SYNC || s->stage == SR_TURN_OVER)
        ? SR_TURN_LENGTH_M : SR_LEG_TARGET_M;
    if (!s->leg_ref_initialized)
    {
        for (unsigned side = 0; side < 2; ++side)
        {
            s->leg_target[side] = in->leg[side].length;
            if (s->stage == SR_SWING)
                s->leg_target[side] = wheelleg_clamp(in->leg[side].length,
                                                     SR_SWING_LEG_MIN_M, SR_SWING_LEG_MAX_M);
        }
        s->leg_ref_initialized = 1U;
    }
    if (s->stage != SR_WAIT_GRAVITY && s->stage != SR_RETRY &&
        s->stage != SR_SWING && s->stage != SR_HANDOFF)
    {
        const float leg_ramp = SR_LEG_RATE_MPS * dt;
        const float target = wheelleg_clamp(leg_base_target, SR_LEG_RAMP_MIN_M, SR_LEG_RAMP_MAX_M);
        for (unsigned leg = 0; leg < 2U; ++leg)
            s->leg_target[leg] += wheelleg_clamp(target - s->leg_target[leg], -leg_ramp, leg_ramp);
    }

    /* 模型力计算（对应参考 Chassis_Ready_Control）。 */
    float F[2];
    for (unsigned i = 0; i < 2; ++i)
        F[i] = SR_LEG_KP_N_M * (s->leg_target[i] - in->leg[i].length)
             - SR_LEG_KD_N_S_M * in->leg[i].length_rate;

    const float up_x = in->attitude_ok ? in->up_x : 0.0f;
    const float up_z = in->attitude_ok ? in->up_z : 0.0f;
    const float torque_dt = fminf(dt, SR_MAX_DT_S);
    const float step = SR_SWING_RISE_NM_S * torque_dt;
    float swing_torque[2];
    for (unsigned leg = 0; leg < 2; ++leg)
    {
        const float previous = s->prev_swing_torque[leg];
        if (s->stage == SR_RETRY)
        {
            const float tq = previous + wheelleg_clamp(0.0f - previous,
                -SR_SWING_FALL_NM_S * torque_dt, SR_SWING_FALL_NM_S * torque_dt);
            swing_torque[leg] = tq;
            s->prev_swing_torque[leg] = tq;
            continue;
        }
        float tq = sr_swing_gravity(&in->leg[leg], up_x, up_z);
        tq += sr_rate_torque(s, leg, dt, in->leg[leg].psi, in->leg[leg].psi_dot);

        if (isfinite(tq))
        {
            const SelfRightStage_e stage = s->stage;
            if ((stage == SR_SYNC || stage == SR_TURN_OVER || stage == SR_SWING) && previous * tq > 0.0f)
            {
                const float minimum = fabsf(previous) - SR_SWING_FALL_NM_S * torque_dt;
                tq = copysignf(fmaxf(fabsf(tq), minimum), previous);
            }
            tq = wheelleg_clamp(tq, fminf(previous, 0.0f) - step, fmaxf(previous, 0.0f) + step);
            tq = wheelleg_clamp(tq, -SR_SWING_TORQUE_MAX_NM, SR_SWING_TORQUE_MAX_NM);
        }
        swing_torque[leg] = tq;
        s->prev_swing_torque[leg] = tq;
    }
    s->derivative_valid = s->stage != SR_RETRY;

    /* 参考输出链顺序：气弹簧叠加到轴向 F → 模型力限幅 → J^T 映射 → 单关节 ±40 Nm。 */
    for (unsigned side = 0; side < 2; ++side)
    {
        F[side] = wheelleg_clamp(F[side] + in->leg[side].gas_comp, SR_LEG_FORCE_MIN_N, SR_LEG_FORCE_MAX_N);
        swing_torque[side] = wheelleg_clamp(swing_torque[side],
                                           -SR_SWING_TORQUE_MAX_NM, SR_SWING_TORQUE_MAX_NM);
        if (!isfinite(F[side]) || !isfinite(swing_torque[side]))
            return false;
    }

    /* 策略关节序 [0]=L_f(col0 左), [1]=L_r(col1 左), [2]=R_r(col1 右), [3]=R_f(col0 右)。
     * J 的列与 position[i] 只差常数零偏，故 J^T 力矩直接写入对应策略关节通道。 */
    const float t0 = in->leg[0].j[0][0] * F[0] + in->leg[0].j[1][0] * swing_torque[0];
    const float t1 = in->leg[0].j[0][1] * F[0] + in->leg[0].j[1][1] * swing_torque[0];
    const float t2 = in->leg[1].j[0][1] * F[1] + in->leg[1].j[1][1] * swing_torque[1];
    const float t3 = in->leg[1].j[0][0] * F[1] + in->leg[1].j[1][0] * swing_torque[1];
    if (!isfinite(t0) || !isfinite(t1) || !isfinite(t2) || !isfinite(t3))
        return false;
    torque[0] = wheelleg_clamp(t0, -SR_JOINT_MAX_NM, SR_JOINT_MAX_NM);
    torque[1] = wheelleg_clamp(t1, -SR_JOINT_MAX_NM, SR_JOINT_MAX_NM);
    torque[2] = wheelleg_clamp(t2, -SR_JOINT_MAX_NM, SR_JOINT_MAX_NM);
    torque[3] = wheelleg_clamp(t3, -SR_JOINT_MAX_NM, SR_JOINT_MAX_NM);
    return true;
}
