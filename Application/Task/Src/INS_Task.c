/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : INS_Task.c
 * @brief          : INS task
 * @author         : GrassFan Wang
 * @date           : 2025/01/22
 * @version        : v1.0
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include <math.h>
#include "cmsis_os.h"
#include "INS_Task.h"
#include "bmi088.h"
#include "lpf.h"
#include "pid.h"
#include "Config.h"
#include "tim.h"
#include "quaternion.h"
#include "bsp_pwm.h"
#include "Task_Config.h"
/**
 * @brief the structure that contains the information for the INS.
 */
INS_Info_Typedef INS_Info;

/**
 * @brief the array that contains the data of LPF2p coefficients.
 */
static float INS_LPF2p_Alpha[3] = {1.929454039488895f, -0.93178349823448126f, 0.002329458745586203f};

/**
 * @brief the structure that contains the Information of accel LPF2p.
 */
LowPassFilter2p_Info_TypeDef INS_AccelPF2p[3];

/**
 * @brief the Initialize data of state transition matrix.
 */
static float QuaternionEKF_A_Data[36] = {
    1, 0, 0, 0, 0, 0,
    0, 1, 0, 0, 0, 0,
    0, 0, 1, 0, 0, 0,
    0, 0, 0, 1, 0, 0,
    0, 0, 0, 0, 1, 0,
    0, 0, 0, 0, 0, 1};

/**
 * @brief the Initialize data of posteriori covariance matrix.
 */
static float QuaternionEKF_P_Data[36] = {
    100000, 0.1, 0.1, 0.1, 0.1, 0.1,
    0.1, 100000, 0.1, 0.1, 0.1, 0.1,
    0.1, 0.1, 100000, 0.1, 0.1, 0.1,
    0.1, 0.1, 0.1, 100000, 0.1, 0.1,
    0.1, 0.1, 0.1, 0.1, 100, 0.1,
    0.1, 0.1, 0.1, 0.1, 0.1, 100};

/**
 * @brief the Initialize data of Temperature Control PID.
 */
static float TemCtrl_PID_Param[PID_PARAMETER_NUM] = {300, 0.1, 0.5, 0, 0, 1000, 2000};

/**
 * @brief the structure that contains the Information of Temperature Control PID.
 */
PID_Info_TypeDef TempCtrl_PID;

/**
 * @brief Initializes the INS_Task.
 */
static void INS_Task_Init(void);
static bool INS_ComputeGravity(const float quat[4], float gravity_out[3]);
static void BMI088_Temp_Control(float temp);

/* USER CODE BEGIN Header_INS_Task */
/**
 * @brief  Function implementing the StartINSTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_INS_Task */
static void INS_RotateVector(const float rotation[3][3], const float input[3], float output[3])
{
  for (unsigned axis = 0; axis < 3; ++axis)
  {
    output[axis] = rotation[axis][0] * input[0] +
                   rotation[axis][1] * input[1] +
                   rotation[axis][2] * input[2];
  }
}

/* Transform the chassis forward axis from INS to world with the EKF quaternion.
 * Align the horizontal world axes with the nominal FLU mounting at EKF startup. */
static bool INS_ComputeChassisYaw(const float quat[4], const float forward[3],
                                  float rfu_to_flu_sign, float *yaw_deg)
{
  const float w = quat[0], x = quat[1], y = quat[2], z = quat[3];
  const float ww = w * w, xx = x * x, yy = y * y, zz = z * z;
  /* Both projected components carry the same quaternion norm squared. */
  const float world_x = (ww + xx - yy - zz) * forward[0]
                        + 2.0f * (x * y - w * z) * forward[1]
                        + 2.0f * (x * z + w * y) * forward[2];
  const float world_y = 2.0f * (x * y + w * z) * forward[0]
                        + (ww - xx + yy - zz) * forward[1]
                        + 2.0f * (y * z - w * x) * forward[2];
  const float min_projection = 1.0e-3f * (ww + xx + yy + zz);
  if (world_x * world_x + world_y * world_y <= min_projection * min_projection)
  {
    return false;
  }

  *yaw_deg = atan2f(-rfu_to_flu_sign * world_x, rfu_to_flu_sign * world_y) * RadiansToDegrees;
  return true;
}

void INS_Task(void const *argument)
{
  /* USER CODE BEGIN INS_Task */

  TickType_t last_wake = xTaskGetTickCount();

  /* Initializes the INS_Task. */
  INS_Task_Init();

  const float sign = POLICY_IMU_RFU_TO_FLU_SIGN;
  const float pitch = POLICY_IMU_PITCH_OFFSET_DEG * DegreesToRadians;
  const float roll = POLICY_IMU_ROLL_OFFSET_DEG * DegreesToRadians;
  const float cp = cosf(pitch), sp = sinf(pitch);
  const float cr = cosf(roll), sr = sinf(roll);
  /* RFU to FLU, followed by pitch and roll mounting trims. */
  const float body_rotation[3][3] = {
    {0.0f,       sign * cp,        sp},
    {-sign * cr,  sign * sr * sp, -sr * cp},
    {-sign * sr, -sign * cr * sp,   cr * cp},
  };

  /* Infinite loop */
  for (;;)
  {
    /* Update the BMI088 measurement */
    BMI088_Info_Update(&BMI088_Info);

    /* INS labels X as pitch and Y as roll: new pitch = old roll, new roll = -old pitch.
     * Compute filtered accel, gyro, and projected gravity into local buffers first,
     * then publish them together in a critical section so Policy_Task never reads
     * torn multi-axis vectors from different 1 kHz ticks. */
    float accel[3];
    float gyro[3];
    float gravity[3];

    accel[0] = LowPassFilter2p_Update(&INS_AccelPF2p[0], BMI088_Info.Accel[1]);
    accel[1] = LowPassFilter2p_Update(&INS_AccelPF2p[1], -BMI088_Info.Accel[0]);
    accel[2] = LowPassFilter2p_Update(&INS_AccelPF2p[2], BMI088_Info.Accel[2]);

    gyro[0] = BMI088_Info.Gyro[1];
    gyro[1] = -BMI088_Info.Gyro[0];
    gyro[2] = BMI088_Info.Gyro[2];

    /* Update the QuaternionEKF */
    QuaternionEKF_Update(&Quaternion_Info, gyro, accel, 0.001f);
    float body_accel[3], body_gyro[3], body_gravity[3];
    const bool gravity_valid = INS_ComputeGravity(Quaternion_Info.quat, gravity);
    INS_RotateVector(body_rotation, accel, body_accel);
    INS_RotateVector(body_rotation, gyro, body_gyro);

    float body_pitch_deg = 0.0f;
    float body_roll_deg = 0.0f;
    if (gravity_valid)
    {
      INS_RotateVector(body_rotation, gravity, body_gravity);
      /* Recover the ZYX pitch and roll from the chassis-frame down vector. */
      const float gx = body_gravity[0];
      const float gy = body_gravity[1];
      const float gz = body_gravity[2];
      body_pitch_deg = atan2f(gx, sqrtf(gy * gy + gz * gz)) * RadiansToDegrees;
      body_roll_deg = atan2f(-gy, -gz) * RadiansToDegrees;
    }

    float body_yaw_deg;
    const bool yaw_valid = gravity_valid &&
        INS_ComputeChassisYaw(Quaternion_Info.quat, body_rotation[0], sign, &body_yaw_deg);

    taskENTER_CRITICAL();
    memcpy(INS_Info.Accel, body_accel, sizeof(INS_Info.Accel));
    memcpy(INS_Info.Gyro, body_gyro, sizeof(INS_Info.Gyro));
    INS_Info.Pitch_Gyro = body_gyro[1] * RadiansToDegrees;
    INS_Info.Yaw_Gyro = body_gyro[2] * RadiansToDegrees;
    INS_Info.Roll_Gyro = body_gyro[0] * RadiansToDegrees;
    if (gravity_valid)
    {
      memcpy(INS_Info.Gravity, body_gravity, sizeof(INS_Info.Gravity));
      INS_Info.Pitch_Angle = body_pitch_deg;
      INS_Info.Roll_Angle = body_roll_deg;
    }
    if (yaw_valid)
    {
      const float yaw_delta = body_yaw_deg - INS_Info.Last_Yaw_Angle;
      if (yaw_delta < -180.0f)
      {
        INS_Info.YawRoundCount++;
      }
      else if (yaw_delta > 180.0f)
      {
        INS_Info.YawRoundCount--;
      }
      INS_Info.Yaw_Angle = body_yaw_deg;
      INS_Info.Last_Yaw_Angle = body_yaw_deg;
      INS_Info.Yaw_TolAngle = body_yaw_deg + INS_Info.YawRoundCount * 360.0f;
    }
    memcpy(INS_Info.Angle, Quaternion_Info.EulerAngle, sizeof(INS_Info.Angle));
    taskEXIT_CRITICAL();

    /* 每 5 ms（200 Hz）执行一次 BMI088 恒温控制（目标 40 °C）。 */
    if (last_wake % 5U == 0U)
    {
      BMI088_Temp_Control(BMI088_Info.Temperature);
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(INS_PERIOD_MS));
  }
  /* USER CODE END INS_Task */
}

static bool INS_ComputeGravity(const float quat[4], float gravity_out[3])
{
  const float w = quat[0];
  const float x = quat[1];
  const float y = quat[2];
  const float z = quat[3];
  const float norm_squared = w * w + x * x + y * y + z * z;
  if (!isfinite(norm_squared) || norm_squared <= 0.0f)
  {
    return false;
  }

  /* Rotate the world down vector (0, 0, -1) into the remapped INS axes. */
  const float inverse_norm_squared = 1.0f / norm_squared;
  gravity_out[0] = 2.0f * (w * y - x * z) * inverse_norm_squared;
  gravity_out[1] = -2.0f * (w * x + y * z) * inverse_norm_squared;
  gravity_out[2] = (x * x + y * y - w * w - z * z) * inverse_norm_squared;
  return true;
}

//------------------------------------------------------------------------------
/**
 * @brief Initializes the INS_Task.
 */
static void INS_Task_Init(void)
{
  /* Initializes the Second order lowpass filter  */
  LowPassFilter2p_Init(&INS_AccelPF2p[0], INS_LPF2p_Alpha);
  LowPassFilter2p_Init(&INS_AccelPF2p[1], INS_LPF2p_Alpha);
  LowPassFilter2p_Init(&INS_AccelPF2p[2], INS_LPF2p_Alpha);

  /* Initializes the Temperature Control PID and keep heater OFF until valid temp arrives. */
  PID_Init(&TempCtrl_PID, PID_POSITION, TemCtrl_PID_Param);
  Heat_Power_Control(0U);

  /* Initializes the Quaternion EKF */
  QuaternionEKF_Init(&Quaternion_Info, 10.f, 0.001f, 1000000.f, QuaternionEKF_A_Data, QuaternionEKF_P_Data);
}

//------------------------------------------------------------------------------
/**
 * @brief  Control the BMI088 temperature
 * @param  temp  measure of the BMI088 temperature
 * @retval none
 */
static void BMI088_Temp_Control(float Temp)
{
  /* 温度尚未就绪或超出器件合法温区时强制关闭加热并清空积分，防止上电初期的
   * 无效温度（0x80 / -105 °C）或 SPI 异常导致温控 PID 积分饱和、持续满功率加热。 */
  if (!BMI088_Info.Temp_Valid || !isfinite(Temp) || Temp < -40.0f || Temp > 85.0f)
  {
    TempCtrl_PID.PID_Calc_Clear(&TempCtrl_PID);
    Heat_Power_Control(0U);
    return;
  }

  PID_Calculate(&TempCtrl_PID, 40.f, Temp);

  VAL_LIMIT(TempCtrl_PID.Output, 0.0f, TempCtrl_PID.Param.LimitOutput);

  Heat_Power_Control((uint16_t)(TempCtrl_PID.Output));
}

//------------------------------------------------------------------------------
