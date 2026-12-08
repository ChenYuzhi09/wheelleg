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
static void INS_ComputeGravity(const float quat[4], float gravity_out[3]);
static void BMI088_Temp_Control(float temp);

/* USER CODE BEGIN Header_INS_Task */
/**
 * @brief  Function implementing the StartINSTask thread.
 * @param  argument: Not used
 * @retval None
 */
/* USER CODE END Header_INS_Task */
void INS_Task(void const *argument)
{
  /* USER CODE BEGIN INS_Task */

  TickType_t last_wake = xTaskGetTickCount();

  /* Initializes the INS_Task. */
  INS_Task_Init();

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
    float gravity[3] = {INS_Info.Gravity[0], INS_Info.Gravity[1], INS_Info.Gravity[2]};

    accel[0] = LowPassFilter2p_Update(&INS_AccelPF2p[0], BMI088_Info.Accel[1]);
    accel[1] = LowPassFilter2p_Update(&INS_AccelPF2p[1], -BMI088_Info.Accel[0]);
    accel[2] = LowPassFilter2p_Update(&INS_AccelPF2p[2], BMI088_Info.Accel[2]);

    gyro[0] = BMI088_Info.Gyro[1];
    gyro[1] = -BMI088_Info.Gyro[0];
    gyro[2] = BMI088_Info.Gyro[2];

    /* Update the QuaternionEKF */
    QuaternionEKF_Update(&Quaternion_Info, gyro, accel, 0.001f);
    INS_ComputeGravity(Quaternion_Info.quat, gravity);

    taskENTER_CRITICAL();
    memcpy(INS_Info.Accel, accel, sizeof(INS_Info.Accel));
    memcpy(INS_Info.Gyro, gyro, sizeof(INS_Info.Gyro));
    memcpy(INS_Info.Gravity, gravity, sizeof(INS_Info.Gravity));
    memcpy(INS_Info.Angle, Quaternion_Info.EulerAngle, sizeof(INS_Info.Angle));
    taskEXIT_CRITICAL();

    /* Update the Euler angle in degrees. */
    INS_Info.Pitch_Angle = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_PITCH] * 57.295779513f;
    INS_Info.Yaw_Angle = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_YAW] * 57.295779513f;
    INS_Info.Roll_Angle = Quaternion_Info.EulerAngle[IMU_ANGLE_INDEX_ROLL] * 57.295779513f;

    /* Update the yaw total angle */
    if (INS_Info.Yaw_Angle - INS_Info.Last_Yaw_Angle < -180.f)
    {
      INS_Info.YawRoundCount++;
    }
    else if (INS_Info.Yaw_Angle - INS_Info.Last_Yaw_Angle > 180.f)
    {
      INS_Info.YawRoundCount--;
    }
    INS_Info.Last_Yaw_Angle = INS_Info.Yaw_Angle;

    INS_Info.Yaw_TolAngle = INS_Info.Yaw_Angle + INS_Info.YawRoundCount * 360.f;

    /* Update the INS gyro in degrees */
    INS_Info.Pitch_Gyro = INS_Info.Gyro[IMU_GYRO_INDEX_PITCH] * RadiansToDegrees;
    INS_Info.Yaw_Gyro = INS_Info.Gyro[IMU_GYRO_INDEX_YAW] * RadiansToDegrees;
    INS_Info.Roll_Gyro = INS_Info.Gyro[IMU_GYRO_INDEX_ROLL] * RadiansToDegrees;

    /* 每 5 ms（200 Hz）执行一次 BMI088 恒温控制（目标 40 °C）。 */
    if (last_wake % 5U == 0U)
    {
      BMI088_Temp_Control(BMI088_Info.Temperature);
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(INS_PERIOD_MS));
  }
  /* USER CODE END INS_Task */
}

static void INS_ComputeGravity(const float quat[4], float gravity_out[3])
{
  const float w = quat[0];
  const float x = quat[1];
  const float y = quat[2];
  const float z = quat[3];
  const float norm_squared = w * w + x * x + y * y + z * z;
  if (!isfinite(norm_squared) || norm_squared <= 0.0f)
  {
    return;
  }

  /* Rotate the world down vector (0, 0, -1) into the remapped INS axes. */
  const float inverse_norm_squared = 1.0f / norm_squared;
  gravity_out[0] = 2.0f * (w * y - x * z) * inverse_norm_squared;
  gravity_out[1] = -2.0f * (w * x + y * z) * inverse_norm_squared;
  gravity_out[2] = (x * x + y * y - w * w - z * z) * inverse_norm_squared;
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
