#include "cmsis_os.h"
#include "Comm_Task.h"
#include "Control_Task.h"
#include "Policy_Task.h"
#include "remote_control.h"
#include "Task_Config.h"
#include "fdcan.h"
#include "bsp_can.h"
#include "motor.h"
#include "Config.h"
#include "wheelleg_chassis.h"

/* 跨模块共享的底盘模式与启动状态信息，由本任务周期写入。 */
Comm_Info_Typedef Comm_Info;

static bool comm_policy_armed;
static Chassis_Mode_e comm_active_mode = Chassis_Off;

static SrHipState sr_hip_state = SR_HIP_NORMAL;
static uint32_t sr_hip_power_ms;

static Chassis_Mode_e Comm_ReadRequestedMode(bool *online, bool *stable);
static Chassis_Mode_e Comm_SelectChassisMode(uint8_t s0, uint8_t s1);
static bool Comm_SetHipEnable(Chassis_Mode_e target);
static int16_t Comm_TorqueToC620(float torque_nm);
static void Comm_RecordStartTimeout(uint32_t hip_rx_start, uint32_t wheel_rx_start);
static void Comm_SendMotorCmd(const float torque[ACTION_DIM], float hip_kd, bool send_hips);
static void Comm_SendSuperCapLimit(int16_t power_limit_w);
static void Comm_SendWheelCurrent(int16_t left, int16_t right);
static void Comm_SetPolicyState(bool armed, Chassis_Mode_e mode);
static void Comm_UpdateSelfRightHipPower(bool sr_wait_still, Comm_MotorState motor_state, bool drive_requested);

void Comm_Task(void const *argument)
{
  (void)argument;
  static const float zero_torque[ACTION_DIM] = {0};
  Comm_MotorState motor_state = COMM_MOTORS_OFF;
  TickType_t hips_started = 0;
  TickType_t last_wake = xTaskGetTickCount();
  bool rearm_required = false;
  bool reset_switch_was_active = false;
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
    bool online = false, stable = false;
    const Chassis_Mode_e requested_mode = Comm_ReadRequestedMode(&online, &stable);
    const uint32_t restarted = BSP_FDCAN_Service();
    const uint32_t blocked = BSP_FDCAN_Blocked();
    if (blocked || restarted)
    {
      Comm_SetPolicyState(false, Chassis_Off);
      motor_state = COMM_MOTORS_OFF;
      rearm_required = true;
      if (blocked & ~previous_blocked)
        BSP_FDCAN_CancelDrive();
      Comm_SendWheelCurrent(0, 0);
      if ((blocked & ~previous_blocked) || (restarted & CAN_HIP_MASK))
        Comm_SetHipEnable(Chassis_Off);
      settling = true;
      settle_start = HAL_GetTick();
    }
    previous_blocked = blocked;
    if (settling && HAL_GetTick() - settle_start >= MOTOR_FEEDBACK_TIMEOUT_MS)
      settling = false;

    if (!online && motor_state != COMM_MOTORS_OFF)
      Policy_EmergencyStop();

    if (online && requested_mode != Chassis_Off)
      reset_switch_was_active = true;
    if (motor_state == COMM_MOTORS_OFF && online && requested_mode == Chassis_Off)
    {
      if (reset_switch_was_active && Policy_GetState() == POLICY_EMERGENCY)
        Policy_ResetEmergency();
      reset_switch_was_active = false;
    }

    const Chassis_Mode_e active_mode = comm_policy_armed ? comm_active_mode : Chassis_Off;
    const PolicyState policy_state = Policy_GetState();
    const bool drive_requested = requested_mode != Chassis_Off &&
                                 (policy_state == POLICY_RUNNING || policy_state == POLICY_STOP);
    const uint32_t generation = Policy_GetGeneration();
    const bool start_changed = motor_state == COMM_MOTORS_STARTING &&
                               (!stable || requested_mode != active_mode);
    const bool torque_valid = drive_requested && !start_changed &&
                              Control_ReadLatestTorque(torque, &hip_kd);
    const bool waiting_for_feedback = motor_state == COMM_MOTORS_STARTING &&
                                      xTaskGetTickCount() - hips_started < pdMS_TO_TICKS(MOTOR_START_TIMEOUT_MS);
    const bool sr_wait_still = Control_SelfRightActive() &&
                               Control_SelfRightStage() == SR_WAIT_STILL;

    if (!settling && online && stable && requested_mode == Chassis_Off)
      rearm_required = false;

    if (settling)
    {
      /* Remain disarmed until pre-restart samples have expired. */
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
      motor_state = COMM_MOTORS_ACTIVE;
      Comm_SetPolicyState(true, requested_mode);
      taskENTER_CRITICAL();
      if (generation == Policy_GetGeneration() && Policy_GetState() == POLICY_RUNNING)
        Comm_SendMotorCmd(torque, hip_kd, !sr_wait_still);
      taskEXIT_CRITICAL();
    }
    else if (drive_requested && !start_changed && waiting_for_feedback)
    {
      Comm_SetPolicyState(true, requested_mode);
      taskENTER_CRITICAL();
      if (Policy_GetState() != POLICY_EMERGENCY)
        Comm_SendMotorCmd(zero_torque, 0.0f, !sr_wait_still);
      taskEXIT_CRITICAL();
    }
    else
    {
      Comm_SetPolicyState(false, Chassis_Off);
      Comm_SendWheelCurrent(0, 0);
      Comm_SetHipEnable(Chassis_Off);
      if (drive_requested && !start_changed && motor_state == COMM_MOTORS_STARTING)
        Comm_RecordStartTimeout(hip_rx_start, wheel_rx_start);
      motor_state = COMM_MOTORS_OFF;
      if (drive_requested || !online)
        Policy_EmergencyStop();
      rearm_required = requested_mode != Chassis_Off || !online;
      last_wake = xTaskGetTickCount();
    }

    /* 自救 SR_WAIT_STILL 髋失能、下一状态重新使能（对应参考 CAN_Update_Power 10 ms 重发）。
     * 全部在本任务发送，避免与 Comm_SendMotorCmd 跨线程并发写 CAN FIFO。 */
    Comm_UpdateSelfRightHipPower(sr_wait_still, motor_state, drive_requested);

    Comm_Info.CAN_Blocked_Mask = (uint8_t)BSP_FDCAN_Blocked();
    if (Comm_Info.CAN_Blocked_Mask)
    {
      Comm_SetPolicyState(false, Chassis_Off);
      motor_state = COMM_MOTORS_OFF;
      rearm_required = true;
    }
    Comm_Info.Last_Chassis_Mode = Comm_Info.Chassis_Mode;
    Comm_Info.Chassis_Mode = motor_state == COMM_MOTORS_ACTIVE ? requested_mode : Chassis_Off;
    Comm_Info.Motor_State = motor_state;
    Comm_Info.Requested_Mode = requested_mode;
    Comm_Info.Rearm_Required = rearm_required;

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(COMM_PERIOD_MS));
  }
}

static void Comm_RecordStartTimeout(uint32_t hip_rx_start, uint32_t wheel_rx_start)
{
  taskENTER_CRITICAL();
  const uint32_t now = HAL_GetTick();
  uint8_t stale = 0, fault = 0;
  for (unsigned i = 0; i < 4; ++i)
  {
    if (!Hip_Motor[i].Data.Initlized || now - Hip_Motor[i].Data.LastFeedbackMs >= MOTOR_FEEDBACK_TIMEOUT_MS)
      stale |= 1U << i;
    if (Hip_Motor[i].Data.State >= 8U)
      fault |= 1U << i;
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

static void Comm_UpdateSelfRightHipPower(bool sr_wait_still, Comm_MotorState motor_state, bool drive_requested)
{
  const uint32_t now_ms = HAL_GetTick();
  if (sr_wait_still && motor_state != COMM_MOTORS_OFF)
  {
    if (sr_hip_state != SR_HIP_DISABLED || now_ms - sr_hip_power_ms >= 10U)
    {
      sr_hip_power_ms = now_ms;
      for (size_t i = 0; i < 4U; ++i)
        DM_Motor_Command(&FDCAN2_TxFrame, &Hip_Motor[i], Motor_Disable);
    }
    sr_hip_state = SR_HIP_DISABLED;
  }
  else if (sr_hip_state != SR_HIP_NORMAL)
  {
    bool hips_enabled = true;
    for (size_t i = 0; i < 4U; ++i)
      if (Hip_Motor[i].Data.State != 1U)
        hips_enabled = false;
    if (motor_state == COMM_MOTORS_OFF || !drive_requested || Policy_GetState() != POLICY_RUNNING)
    {
      /* 掉电/急停/OFF 已由主循环处理失能，不补发使能。 */
      sr_hip_state = SR_HIP_NORMAL;
    }
    else if (sr_hip_state == SR_HIP_DISABLED || (!hips_enabled && now_ms - sr_hip_power_ms >= 10U))
    {
      sr_hip_power_ms = now_ms;
      for (size_t i = 0; i < 4U; ++i)
        DM_Motor_Command(&FDCAN2_TxFrame, &Hip_Motor[i], Motor_Enable);
      sr_hip_state = SR_HIP_ENABLING;
    }
    else if (hips_enabled)
    {
      sr_hip_state = SR_HIP_NORMAL;
    }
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
    *mode = comm_active_mode;
  taskEXIT_CRITICAL();
  return armed;
}

bool Comm_CanResetPolicy(void)
{
  bool online = false, stable = false;
  const Chassis_Mode_e mode = Comm_ReadRequestedMode(&online, &stable);
  (void)stable;
  return !Comm_ReadPolicyState(NULL) && online && mode == Chassis_Off;
}

static Chassis_Mode_e Comm_SelectChassisMode(uint8_t s0, uint8_t s1)
{
  if (s1 == 1U && s0 == 1U)
    return Chassis_Jump;
  if (s1 == 1U && s0 == 3U)
    return Chassis_Spin;
  if (s1 == 3U && s0 == 3U)
    return Chassis_Follow;
  return Chassis_Off;
}

static Chassis_Mode_e Comm_ReadRequestedMode(bool *online, bool *stable)
{
  uint8_t s0, s1;
  taskENTER_CRITICAL();
  *online = !remote_ctrl.rc_lost;
  s0 = remote_ctrl.DT7_rc.s[0];
  s1 = remote_ctrl.DT7_rc.s[1];
  *stable = *online && remote_ctrl.switch_frames >= DT7_ARM_FRAMES &&
            remote_ctrl.switch_last_ms - remote_ctrl.switch_since_ms >= DT7_ARM_STABLE_MS &&
            HAL_GetTick() - remote_ctrl.switch_last_ms <= DT7_SWITCH_GAP_MS;
  taskEXIT_CRITICAL();

  if (!*online)
    return Chassis_Off;
  return Comm_SelectChassisMode(s0, s1);
}

static bool Comm_SetHipEnable(Chassis_Mode_e target)
{
  const bool enable = target != Chassis_Off;
  bool online, stable;
  for (size_t i = 0; i < sizeof Hip_Motor / sizeof Hip_Motor[0]; ++i)
  {
    if (enable && (Policy_GetState() == POLICY_EMERGENCY || BSP_FDCAN_Blocked() ||
                   Comm_ReadRequestedMode(&online, &stable) != target || !stable))
      return false;

    DM_Motor_Command(&FDCAN2_TxFrame, &Hip_Motor[i], enable ? Motor_Enable : Motor_Disable);
    if (enable && (i + 1U < sizeof Hip_Motor / sizeof Hip_Motor[0]))
      osDelay(HIP_ENABLE_SPACING_MS);
  }
  return !enable || (!BSP_FDCAN_Blocked() &&
                     Comm_ReadRequestedMode(&online, &stable) == target && stable);
}

static int16_t Comm_TorqueToC620(float torque_nm)
{
  if (!isfinite(torque_nm))
    return 0;
  const float amps = torque_nm / M3508_OUTPUT_TORQUE_PER_AMP;
  return (int16_t)lroundf(wheelleg_clamp(amps, -20.0f, 20.0f) * C620_COMMANDS_PER_AMP);
}

static void Comm_SendWheelCurrent(int16_t left, int16_t right)
{
  const uint16_t left_bits = (uint16_t)left;
  const uint16_t right_bits = (uint16_t)right;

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

/* 发送超级电容控制帧（FDCAN3，ID = 0x210）：双字节功率上限（高字节在前）+ 固定配置字节。 */
static void Comm_SendSuperCapLimit(int16_t power_limit_w)
{
  const uint16_t bits = (uint16_t)power_limit_w;
  SuperCap_Info.power_limit = power_limit_w;

  FDCAN3_TxFrame.Header.Identifier = 0x210U;
  FDCAN3_TxFrame.Data[0] = (uint8_t)(bits >> 8);
  FDCAN3_TxFrame.Data[1] = (uint8_t)bits;
  FDCAN3_TxFrame.Data[2] = 0U;
  FDCAN3_TxFrame.Data[3] = 1U;
  FDCAN3_TxFrame.Data[4] = 1U;
  FDCAN3_TxFrame.Data[5] = 0U;
  FDCAN3_TxFrame.Data[6] = 0U;
  FDCAN3_TxFrame.Data[7] = 0U;
  USER_FDCAN_AddMessageToTxFifoQ(&FDCAN3_TxFrame);
}

static void Comm_SendMotorCmd(const float torque[ACTION_DIM], float hip_kd, bool send_hips)
{
  if (BSP_FDCAN_Blocked())
    return;
  const float left_wheel_nm = torque[4] * Control_MotorSign[4];
  const float right_wheel_nm = torque[5] * Control_MotorSign[5];
  Comm_SendWheelCurrent(Comm_TorqueToC620(left_wheel_nm), Comm_TorqueToC620(right_wheel_nm));
  Comm_SendSuperCapLimit(40);

  if (!send_hips)
    return;
  for (size_t i = 0; i < sizeof Hip_Motor / sizeof Hip_Motor[0]; ++i)
  {
    if (BSP_FDCAN_Blocked())
      return;
    const float hip_nm = torque[i] * Control_MotorSign[i];
    DM_Motor_CAN_TxMessage(&FDCAN2_TxFrame, &Hip_Motor[i], 0.0f, 0.0f, 0.0f, hip_kd, hip_nm);
  }
}
