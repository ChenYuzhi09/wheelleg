/**
 ******************************************************************************
 * @file           : Comm_Task.c
 * @brief          : Communication task
 * @author         : GrassFam Wang
 * @date           : 2025/1/22
 * @version        : v1.1
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "remote_control.h"
#include "Task_Config.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "motor.h"
#include "Config.h"
#include "policy_firmware.h"

Comm_Info_Typedef Comm_Info;
int16_t Control_C620Current[2];

/* 当 Comm_Task 正在启动或正在主动驱动底盘时为 true；
 * Policy_Task 和 Control_Task 会读取该标志，
 * 以便在禁用时干净地重置推理状态。 */
static bool comm_policy_armed;
static Chassis_Mode_e comm_active_mode = Chassis_Off;
static void Comm_SetPolicyState(bool armed, Chassis_Mode_e mode);
static Chassis_Mode_e Comm_ReadRequestedMode(bool *online, bool *stable);
static void Comm_SendWheelCurrent(int16_t left, int16_t right);
static bool Comm_SetHipEnable(Chassis_Mode_e target);
static void CAN_Send_Msg(const float torque[ACTION_DIM], float hip_kd);

static void Comm_RecordStartTimeout(uint32_t hip_rx_start, uint32_t wheel_rx_start)
{
  /* Diagnostics only. Never substitute CAN traffic for verified joint feedback. */
  taskENTER_CRITICAL();
  const uint32_t now = HAL_GetTick();
  uint8_t stale = 0, fault = 0;
  for (unsigned i = 0; i < 4; ++i)
  {
    if (!Hip_Motor[i].Data.Initlized || now - Hip_Motor[i].Data.LastFeedbackMs >= MOTOR_FEEDBACK_TIMEOUT_MS)
      stale |= 1U << i;
    if (Hip_Motor[i].Data.State >= 8U) fault |= 1U << i;
  }
  for (unsigned i = 0; i < 2; ++i)
  {
    if (!Wheel_Motor[i].Data.Initlized || now - Wheel_Motor[i].Data.LastFeedbackMs >= MOTOR_FEEDBACK_TIMEOUT_MS)
      stale |= 1U << (4U + i);
  }
  Comm_Info.Last_Start_Stale_Mask = stale;
  Comm_Info.Last_Start_Hip_Fault_Mask = fault;
  Comm_Info.Last_Start_Hip_Rx = BSP_FDCAN_RxStats[1].received_count - hip_rx_start;
  Comm_Info.Last_Start_Wheel_Rx = BSP_FDCAN_RxStats[2].received_count - wheel_rx_start;
  BSP_FDCAN_SilentStart((Comm_Info.Last_Start_Hip_Rx == 0U ? CAN_HIP_MASK : 0U) |
                        (Comm_Info.Last_Start_Wheel_Rx == 0U ? CAN_WHEEL_MASK : 0U));
  ++Comm_Info.Start_Timeouts;
  taskEXIT_CRITICAL();
}

void Comm_Task(void const *argument)
{
  (void)argument;
  static const float zero_torque[ACTION_DIM] = {0};
  Comm_MotorState motor_state = COMM_MOTORS_OFF;
  TickType_t hips_started = 0;
  TickType_t last_wake = xTaskGetTickCount();
  bool rearm_required = false;
  uint32_t previous_blocked = 0;
  bool settling = false;
  uint32_t settle_start = 0;
  uint32_t hip_rx_start = 0, wheel_rx_start = 0;

  Comm_SetPolicyState(false, Chassis_Off);
  Comm_Info.Chassis_Mode = Chassis_Off;
  Comm_Info.Last_Chassis_Mode = Chassis_Off;

  for (;;)
  {
    float torque[ACTION_DIM];
    float hip_kd = 0.0f;
    bool online = false;
    bool stable;
    const Chassis_Mode_e requested_mode = Comm_ReadRequestedMode(&online, &stable);
    const bool drive_requested = requested_mode != Chassis_Off;
    const uint32_t restarted = BSP_FDCAN_Service();
    const uint32_t blocked = BSP_FDCAN_Blocked();
    if (blocked || restarted)
    {
      Comm_SetPolicyState(false, Chassis_Off);
      motor_state = COMM_MOTORS_OFF;
      rearm_required = true;
      if (blocked & ~previous_blocked) BSP_FDCAN_CancelDrive();
      /* Stop the healthy peer immediately. Repeat disable on hip restart. */
      Comm_SendWheelCurrent(0, 0);
      if ((blocked & ~previous_blocked) || (restarted & CAN_HIP_MASK))
        Comm_SetHipEnable(Chassis_Off);
      settling = true;
      settle_start = HAL_GetTick();
    }
    previous_blocked = blocked;
    if (settling && HAL_GetTick() - settle_start >= MOTOR_FEEDBACK_TIMEOUT_MS)
      settling = false;
    /* A changed pair during STARTING invalidates this attempt. OFF and RC
     * loss always act immediately, including while a pair is being qualified. */
    const bool start_changed = motor_state == COMM_MOTORS_STARTING &&
                               (!stable || requested_mode != comm_active_mode);
    const bool torque_valid = drive_requested && !start_changed &&
                              Control_ReadLatestTorque(torque, &hip_kd);
    const bool waiting_for_feedback = motor_state == COMM_MOTORS_STARTING && xTaskGetTickCount() - hips_started < pdMS_TO_TICKS(MOTOR_START_TIMEOUT_MS);

    /* Clear fault/disconnect re-arm latch only after RC is online and switch returns to OFF. */
    if (!settling && online && stable && !drive_requested)
    {
      rearm_required = false;
    }

    if (settling)
    {
      /* Remain disarmed until any pre-restart motor samples have expired. */
    }
    else if (motor_state == COMM_MOTORS_OFF)
    {
      Comm_SetPolicyState(false, Chassis_Off);
      Comm_SendWheelCurrent(0, 0);
      if (drive_requested && stable && !rearm_required)
      {
        ++Comm_Info.Start_Attempts;
        hip_rx_start = BSP_FDCAN_RxStats[1].received_count;
        wheel_rx_start = BSP_FDCAN_RxStats[2].received_count;
        if (Comm_SetHipEnable(requested_mode))
        {
          motor_state = COMM_MOTORS_STARTING;
          Comm_SetPolicyState(true, requested_mode);
          hips_started = xTaskGetTickCount();
        }
        else
        {
          Comm_SetHipEnable(Chassis_Off);
          rearm_required = true;
        }
        last_wake = xTaskGetTickCount();
      }
    }
    else if (torque_valid)
    {
      /* Staying in COMM_MOTORS_ACTIVE lets you switch between active modes
       * (e.g., Chassis_Follow <-> Chassis_Recover <-> Chassis_Spin <-> Chassis_Jump)
       * seamlessly without re-sending Motor_Enable or interrupting CAN torque frames. */
      motor_state = COMM_MOTORS_ACTIVE;
      Comm_SetPolicyState(true, requested_mode);
      CAN_Send_Msg(torque, hip_kd);
    }
    else if (drive_requested && !start_changed && waiting_for_feedback)
    {
      /* Send zero-torque frames while waiting for DM8009 feedback + first policy tick
       * so command-driven DM8009 telemetry populates Control_ReadJointFeedback(). */
      Comm_SetPolicyState(true, requested_mode);
      CAN_Send_Msg(zero_torque, 0.0f);
    }
    else
    {
      /* Safe shutdown on switch-off, RC loss, motor timeout/fault, or stale policy/control. */
      Comm_SetPolicyState(false, Chassis_Off);
      Comm_SendWheelCurrent(0, 0);
      Comm_SetHipEnable(Chassis_Off);
      if (drive_requested && !start_changed && motor_state == COMM_MOTORS_STARTING)
      {
        Comm_RecordStartTimeout(hip_rx_start, wheel_rx_start);
      }
      motor_state = COMM_MOTORS_OFF;
      rearm_required = drive_requested || !online;
      last_wake = xTaskGetTickCount();
    }

    /* A send or IRQ may have failed during this iteration, even mid-enable. */
    Comm_Info.CAN_Blocked_Mask = (uint8_t)BSP_FDCAN_Blocked();
    if (Comm_Info.CAN_Blocked_Mask)
    {
      Comm_SetPolicyState(false, Chassis_Off);
      motor_state = COMM_MOTORS_OFF;
      rearm_required = true;
    }
    Comm_Info.Last_Chassis_Mode = Comm_Info.Chassis_Mode;
    Comm_Info.Chassis_Mode = (motor_state == COMM_MOTORS_ACTIVE) ? requested_mode : Chassis_Off;
    Comm_Info.Motor_State = motor_state;
    Comm_Info.Requested_Mode = requested_mode;
    Comm_Info.Rearm_Required = rearm_required;

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(COMM_PERIOD_MS));
  }
}

static void Comm_SetPolicyState(bool armed, Chassis_Mode_e mode)
{
  taskENTER_CRITICAL();
  comm_policy_armed = armed;
  comm_active_mode = mode;
  taskEXIT_CRITICAL();
}

bool Comm_ReadPolicyState(Chassis_Mode_e *mode)
{
  taskENTER_CRITICAL();
  const bool armed = comm_policy_armed;
  if (mode != NULL)
  {
    *mode = comm_active_mode;
  }
  taskEXIT_CRITICAL();
  return armed;
}

/* 将 DT7 的 3x3 开关矩阵（s[1] 右侧，s[0] 左侧）映射为请求的底盘模式。
 * 保留为嵌套 switch，便于将来增加模式（Chassis_Spin、Chassis_Jump、Chassis_Recover）时
 * 直接修改对应 case，而不影响电机安全逻辑。 */
static Chassis_Mode_e Comm_SelectChassisMode(uint8_t s0, uint8_t s1)
{
  switch (s1)
  {
  case 1U:
    switch (s0)
    {
    case 1U:
      return Chassis_Jump; /* 右上 + 左上：Normal 行驶（内建自动跌倒检测与 Recover 无缝切换） */
    case 3U:
      return Chassis_Spin; /* 右上 + 左中：小陀螺 */
    case 2U:
      return Chassis_Off; /* 右上 + 左下：失能 */
    default:
      return Chassis_Off;
    }

  case 3U:
    switch (s0)
    {
    case 1U:
      return Chassis_Off;
    case 3U:
      return Chassis_Follow;
    case 2U:
      return Chassis_Off;
    default:
      return Chassis_Off;
    }

  case 2U:
    switch (s0)
    {
    case 1U:
      return Chassis_Off;
    case 3U:
      return Chassis_Off;
    case 2U:
      return Chassis_Off;
    default:
      return Chassis_Off;
    }

  default:
    return Chassis_Off;
  }
}

static Chassis_Mode_e Comm_ReadRequestedMode(bool *online, bool *stable)
{
  uint8_t s0;
  uint8_t s1;

  taskENTER_CRITICAL();
  *online = !remote_ctrl.rc_lost;
  s0 = remote_ctrl.DT7_rc.s[0];
  s1 = remote_ctrl.DT7_rc.s[1];
  *stable = *online && remote_ctrl.switch_frames >= DT7_ARM_FRAMES &&
            remote_ctrl.switch_last_ms - remote_ctrl.switch_since_ms >= DT7_ARM_STABLE_MS &&
            HAL_GetTick() - remote_ctrl.switch_last_ms <= DT7_SWITCH_GAP_MS;
  taskEXIT_CRITICAL();

  if (!(*online))
  {
    return Chassis_Off;
  }
  return Comm_SelectChassisMode(s0, s1);
}

static bool Comm_SetHipEnable(Chassis_Mode_e target)
{
  const bool enable = target != Chassis_Off;
  bool online, stable;
  for (size_t i = 0; i < sizeof Hip_Motor / sizeof Hip_Motor[0]; ++i)
  {
    if (enable && (BSP_FDCAN_Blocked() ||
                   Comm_ReadRequestedMode(&online, &stable) != target || !stable))
    {
      return false;
    }

    DM_Motor_Command(&FDCAN2_TxFrame, &Hip_Motor[i], enable ? Motor_Enable : Motor_Disable);
    /* 禁用时立即发送、零延迟，用于快速急停（FDCAN2 发送 FIFO 可容纳 8 帧）。
     * 使能时使用较短间隔（2 ms），而不是 30 ms，
     * 避免前面的髋关节电机在最后一个电机完成使能前就超过 MOTOR_FEEDBACK_TIMEOUT_MS。 */
    if (enable && (i + 1U < sizeof Hip_Motor / sizeof Hip_Motor[0]))
    {
      osDelay(HIP_ENABLE_SPACING_MS);
    }
  }
  return !enable || (!BSP_FDCAN_Blocked() &&
                     Comm_ReadRequestedMode(&online, &stable) == target && stable);
}

static int16_t Comm_TorqueToC620(float torque_nm)
{
  /* 对非有限力矩做保护，避免 lroundf() 产生未定义输出。 */
  if (!isfinite(torque_nm))
  {
    return 0;
  }
  const float amps = torque_nm / M3508_OUTPUT_TORQUE_PER_AMP;
  return (int16_t)lroundf(clamp(amps, -20.0f, 20.0f) * C620_COMMANDS_PER_AMP);
}

static void Comm_SendWheelCurrent(int16_t left, int16_t right)
{
  const uint16_t left_bits = (uint16_t)left;
  const uint16_t right_bits = (uint16_t)right;

  taskENTER_CRITICAL();
  Control_C620Current[0] = left;
  Control_C620Current[1] = right;
  taskEXIT_CRITICAL();

  /* 在 FDCAN3 上发送经典 CAN 0x200 帧（与 FDCAN3 接收 0x201/0x202 匹配）。
   * 显式将未使用的电调槽位 [4..7] 置零。 */
  FDCAN3_TxFrame.Header.Identifier = Wheel_Motor[0].FDCANFrame.TxIdentifier;
  FDCAN3_TxFrame.Data[0] = (uint8_t)(left_bits >> 8);
  FDCAN3_TxFrame.Data[1] = (uint8_t)left_bits;
  FDCAN3_TxFrame.Data[2] = (uint8_t)(right_bits >> 8);
  FDCAN3_TxFrame.Data[3] = (uint8_t)right_bits;
  FDCAN3_TxFrame.Data[4] = 0U;
  FDCAN3_TxFrame.Data[5] = 0U;
  FDCAN3_TxFrame.Data[6] = 0U;
  FDCAN3_TxFrame.Data[7] = 0U;
  USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
}

static void CAN_Send_Msg(const float torque[ACTION_DIM], float hip_kd)
{
  /* 在发送给 C620（FDCAN3）和 DM8009（FDCAN2）之前，
   * 将 MuJoCo +Y 约定的策略力矩转换回每个物理电机轴上的符号。
   * 注意：不要在这里单独对轮电机加负号，否则会与 Control_Task 反馈符号相反导致正反馈失控；
   * 如需反转轮电机方向，请统一修改 Config.h 中的 HW_MOTOR_SIGN_INIT[4..5]。 */
  if (BSP_FDCAN_Blocked()) return;
  const float left_wheel_nm = torque[4] * Control_MotorSign[4];
  const float right_wheel_nm = torque[5] * Control_MotorSign[5];
  Comm_SendWheelCurrent(Comm_TorqueToC620(left_wheel_nm), Comm_TorqueToC620(right_wheel_nm));

  for (size_t i = 0; i < sizeof Hip_Motor / sizeof Hip_Motor[0]; ++i)
  {
    if (BSP_FDCAN_Blocked()) return;
    const float hip_nm = torque[i] * Control_MotorSign[i];
    /* 激活态下在 DM8009 本地附加零延迟 MIT 阻尼 hip_kd（v_des=0, KP=0），
     * 阻尼项 -KD * dq 在任意正负号约定下均与转速反向，不改变力矩方向。 */
    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame, &Hip_Motor[i], 0.0f, 0.0f, 0.0f, hip_kd, hip_nm);
  }
}