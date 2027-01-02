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
 *        TIM3 ARR = 20000: KP=4000, KI=2, LimitIntegral=7500 (Iout_max=15000 = 75% duty),
 *        LimitOutput=16000 (80% duty) to eliminate steady-state error at 45 degC.
 */
static float TemCtrl_PID_Param[PID_PARAMETER_NUM] = {500.0f, 0.5f, 0.0f, 0.0f, 0.0f, 500.0f, 4000.0f};

/**
 * @brief the structure that contains the Information of Temperature Control PID.
 */
PID_Info_TypeDef TempCtrl_PID;

static uint32_t ins_last_cyccnt;
static bool ins_dwt_ready;
static uint32_t ins_last_valid_ms;
static bool ins_has_valid_sample;

#if IMU_Calibration_ENABLE
#define INS_CALIB_TEMP_TOL_C 0.25f
#define INS_CALIB_TEMP_SETTLE_TICKS 5000U /* 5 s thermal soak at IMU_TEMP_TARGET_C before bias sampling. */
#define INS_CALIB_STEADY_SAMPLES 20000U   /* 20 s stationary sampling at 1 kHz. */
#define INS_CALIB_SLOPE_MIN_SPAN_C 3.0f   /* Minimum temperature span required to fit temp slope. */
#define INS_CALIB_SLOPE_MIN_SAMPLES 2000U
#define INS_CALIB_SLOPE_MAX_ABS 0.002f /* +/-0.002 rad/s/degC sanity clamp (~0.11 deg/s/degC). */
#define INS_CALIB_STILL_ACCEL_TOL 0.6f /* m/s^2 tolerance around GravityAccel. */
#define INS_CALIB_STILL_GYRO_MAX 0.15f /* rad/s raw gyro norm limit for stillness. */

INS_CalibInfo_Typedef INS_Calib;

typedef struct
{
  uint32_t settle_ticks;
  uint32_t ols_count;
  double ols_sum_x;
  double ols_sum_xx;
  double ols_sum_y[3];
  double ols_sum_xy[3];
  uint32_t steady_count;
  double steady_sum[3];
  double steady_temp_sum;
} INS_CalibAccum_t;

static INS_CalibAccum_t ins_calib_acc;
static void INS_BenchCalib_Init(void);
static void INS_BenchCalib_Update(void);
#endif

/**
 * @brief Initializes the INS_Task.
 */
static void INS_Task_Init(void);
static void INS_DWT_Init(void);
static float INS_GetDt(void);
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
  const float world_x = (ww + xx - yy - zz) * forward[0] + 2.0f * (x * y - w * z) * forward[1] + 2.0f * (x * z + w * y) * forward[2];
  const float world_y = 2.0f * (x * y + w * z) * forward[0] + (ww - xx + yy - zz) * forward[1] + 2.0f * (y * z - w * x) * forward[2];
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
      {0.0f, sign * cp, sp},
      {-sign * cr, sign * sr * sp, -sr * cp},
      {-sign * sr, -sign * cr * sp, cr * cp},
  };

  /* Infinite loop */
  for (;;)
  {
    /* Update the BMI088 measurement */
    BMI088_Info_Update(&BMI088_Info);

#if IMU_Calibration_ENABLE
    INS_BenchCalib_Update();
#endif

    const float dt = INS_GetDt();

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
    QuaternionEKF_Update(&Quaternion_Info, gyro, accel, dt);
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
    if (gravity_valid && BMI088_Info.Gyro_Valid)
    {
      ins_last_valid_ms = HAL_GetTick();
      ins_has_valid_sample = true;
    }
    taskEXIT_CRITICAL();

    /* 每 5 ms（200 Hz）执行一次 BMI088 恒温控制（目标 IMU_TEMP_TARGET_C）。 */
    if (last_wake % 5U == 0U)
    {
      BMI088_Temp_Control(BMI088_Info.Temperature);
    }

    vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(INS_PERIOD_MS));
  }
  /* USER CODE END INS_Task */
}

bool INS_ReadValid(float gyro[3], float gravity[3], float accel[3])
{
  uint32_t last_valid_ms;
  bool has_sample;
  taskENTER_CRITICAL();
  last_valid_ms = ins_last_valid_ms;
  has_sample = ins_has_valid_sample;
  memcpy(gyro, INS_Info.Gyro, sizeof(INS_Info.Gyro));
  memcpy(gravity, INS_Info.Gravity, sizeof(INS_Info.Gravity));
  memcpy(accel, INS_Info.Accel, sizeof(INS_Info.Accel));
  const uint32_t now_ms = HAL_GetTick();
  taskEXIT_CRITICAL();

  const float gravity_sq = gravity[0] * gravity[0] + gravity[1] * gravity[1] + gravity[2] * gravity[2];
  return has_sample && (uint32_t)(now_ms - last_valid_ms) <= 10U &&
         isfinite(gyro[0]) && isfinite(gyro[1]) && isfinite(gyro[2]) &&
         isfinite(gravity[0]) && isfinite(gravity[1]) && isfinite(gravity[2]) &&
         isfinite(accel[0]) && isfinite(accel[1]) && isfinite(accel[2]) &&
         isfinite(gravity_sq) && gravity_sq > 0.5f && gravity_sq < 1.5f;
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

static void INS_DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->LAR = 0xC5ACCE55U;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
  ins_last_cyccnt = DWT->CYCCNT;
  ins_dwt_ready = (SystemCoreClock > 0U);
}

static float INS_GetDt(void)
{
  const float nominal_dt = (float)INS_PERIOD_MS * 0.001f;
  if (!ins_dwt_ready)
  {
    return nominal_dt;
  }

  const uint32_t now = DWT->CYCCNT;
  const uint32_t delta = now - ins_last_cyccnt;
  ins_last_cyccnt = now;
  if (delta == 0U)
  {
    return nominal_dt;
  }

  const float dt = (float)delta / (float)SystemCoreClock;
  if (!isfinite(dt) || dt < 0.0002f || dt > 0.005f)
  {
    return nominal_dt;
  }
  return dt;
}

#if IMU_Calibration_ENABLE
static void INS_BenchCalib_Init(void)
{
  memset(&INS_Calib, 0, sizeof(INS_Calib));
  memset(&ins_calib_acc, 0, sizeof(ins_calib_acc));
  INS_Calib.Stage = INS_CALIB_WARMUP;
  INS_Calib.Min_Temp_C = 1000.0f;
  INS_Calib.Max_Temp_C = -1000.0f;
}

static bool INS_BenchCalib_IsStationary(void)
{
  const float ax = BMI088_Info.Accel[0];
  const float ay = BMI088_Info.Accel[1];
  const float az = BMI088_Info.Accel[2];
  const float acc_norm = sqrtf(ax * ax + ay * ay + az * az);

  const float gx = BMI088_Info.Gyro_Raw[0];
  const float gy = BMI088_Info.Gyro_Raw[1];
  const float gz = BMI088_Info.Gyro_Raw[2];
  const float gyro_norm = sqrtf(gx * gx + gy * gy + gz * gz);

  return (fabsf(acc_norm - GravityAccel) < INS_CALIB_STILL_ACCEL_TOL) &&
         (gyro_norm < INS_CALIB_STILL_GYRO_MAX);
}

static void INS_BenchCalib_AccumulateOLS(float temp_c)
{
  const double x = (double)temp_c - (double)IMU_TEMP_TARGET_C;
  ins_calib_acc.ols_count++;
  ins_calib_acc.ols_sum_x += x;
  ins_calib_acc.ols_sum_xx += x * x;
  for (unsigned axis = 0; axis < 3U; ++axis)
  {
    const double y = (double)BMI088_Info.Gyro_Raw[axis];
    ins_calib_acc.ols_sum_y[axis] += y;
    ins_calib_acc.ols_sum_xy[axis] += x * y;
  }

  if (temp_c < INS_Calib.Min_Temp_C)
  {
    INS_Calib.Min_Temp_C = temp_c;
  }
  if (temp_c > INS_Calib.Max_Temp_C)
  {
    INS_Calib.Max_Temp_C = temp_c;
  }
  INS_Calib.Warmup_Samples = ins_calib_acc.ols_count;
}

static void INS_BenchCalib_Update(void)
{
  if (INS_Calib.Stage == INS_CALIB_DONE)
  {
    return;
  }
  if (!BMI088_Info.Temp_Valid || !BMI088_Info.Gyro_Valid)
  {
    return;
  }

  const float temp_c = BMI088_Info.Temperature;
  const bool temp_at_target = (fabsf(temp_c - IMU_TEMP_TARGET_C) <= INS_CALIB_TEMP_TOL_C);
  const bool stationary = INS_BenchCalib_IsStationary();

  if (INS_Calib.Stage == INS_CALIB_WARMUP)
  {
    if (stationary)
    {
      INS_BenchCalib_AccumulateOLS(temp_c);
    }

    if (temp_at_target)
    {
      ins_calib_acc.settle_ticks++;
      if (ins_calib_acc.settle_ticks >= INS_CALIB_TEMP_SETTLE_TICKS)
      {
        ins_calib_acc.steady_count = 0U;
        ins_calib_acc.steady_sum[0] = 0.0;
        ins_calib_acc.steady_sum[1] = 0.0;
        ins_calib_acc.steady_sum[2] = 0.0;
        ins_calib_acc.steady_temp_sum = 0.0;
        INS_Calib.Steady_Samples = 0U;
        INS_Calib.Stage = INS_CALIB_SAMPLING;
      }
    }
    else
    {
      ins_calib_acc.settle_ticks = 0U;
    }
    return;
  }

  /* INS_CALIB_SAMPLING: collect clean stationary samples at target temperature. */
  if (!stationary)
  {
    if (ins_calib_acc.steady_count > 0U)
    {
      ins_calib_acc.steady_count = 0U;
      ins_calib_acc.steady_sum[0] = 0.0;
      ins_calib_acc.steady_sum[1] = 0.0;
      ins_calib_acc.steady_sum[2] = 0.0;
      ins_calib_acc.steady_temp_sum = 0.0;
      INS_Calib.Steady_Samples = 0U;
      INS_Calib.Motion_Resets++;
    }
    return;
  }

  if (!temp_at_target)
  {
    return;
  }

  INS_BenchCalib_AccumulateOLS(temp_c);
  ins_calib_acc.steady_count++;
  ins_calib_acc.steady_sum[0] += (double)BMI088_Info.Gyro_Raw[0];
  ins_calib_acc.steady_sum[1] += (double)BMI088_Info.Gyro_Raw[1];
  ins_calib_acc.steady_sum[2] += (double)BMI088_Info.Gyro_Raw[2];
  ins_calib_acc.steady_temp_sum += (double)temp_c;
  INS_Calib.Steady_Samples = ins_calib_acc.steady_count;

  if (ins_calib_acc.steady_count < INS_CALIB_STEADY_SAMPLES)
  {
    return;
  }

  const double inv_n = 1.0 / (double)ins_calib_acc.steady_count;
  const float mean_temp = (float)(ins_calib_acc.steady_temp_sum * inv_n);
  const float off_x = (float)(ins_calib_acc.steady_sum[0] * inv_n);
  const float off_y = (float)(ins_calib_acc.steady_sum[1] * inv_n);
  const float off_z = (float)(ins_calib_acc.steady_sum[2] * inv_n);

  float slope[3] = {0.0f, 0.0f, 0.0f};
  bool slope_valid = false;
  const float temp_span = INS_Calib.Max_Temp_C - INS_Calib.Min_Temp_C;
  if (temp_span >= INS_CALIB_SLOPE_MIN_SPAN_C &&
      ins_calib_acc.ols_count >= INS_CALIB_SLOPE_MIN_SAMPLES)
  {
    const double n_ols = (double)ins_calib_acc.ols_count;
    const double denom = n_ols * ins_calib_acc.ols_sum_xx -
                         ins_calib_acc.ols_sum_x * ins_calib_acc.ols_sum_x;
    if (denom > 1.0e-6)
    {
      for (unsigned axis = 0; axis < 3U; ++axis)
      {
        double k = (n_ols * ins_calib_acc.ols_sum_xy[axis] -
                    ins_calib_acc.ols_sum_x * ins_calib_acc.ols_sum_y[axis]) /
                   denom;
        if (k > (double)INS_CALIB_SLOPE_MAX_ABS)
        {
          k = (double)INS_CALIB_SLOPE_MAX_ABS;
        }
        else if (k < -(double)INS_CALIB_SLOPE_MAX_ABS)
        {
          k = -(double)INS_CALIB_SLOPE_MAX_ABS;
        }
        slope[axis] = (float)k;
      }
      slope_valid = true;
    }
  }

  const float temp_err = IMU_TEMP_TARGET_C - mean_temp;
  const float off_ref_x = off_x + slope[0] * temp_err;
  const float off_ref_y = off_y + slope[1] * temp_err;
  const float off_ref_z = off_z + slope[2] * temp_err;

  BMI088_Info.Offsets_Gyro_X = off_ref_x;
  BMI088_Info.Offsets_Gyro_Y = off_ref_y;
  BMI088_Info.Offsets_Gyro_Z = off_ref_z;
  BMI088_Info.Temp_Slope_Gyro_X = slope[0];
  BMI088_Info.Temp_Slope_Gyro_Y = slope[1];
  BMI088_Info.Temp_Slope_Gyro_Z = slope[2];
  BMI088_Info.Temp_Ref = IMU_TEMP_TARGET_C;
  BMI088_Info.Offsets_Init = true;

  INS_Calib.Mean_Steady_Temp_C = mean_temp;
  INS_Calib.Offsets_Gyro[0] = off_ref_x;
  INS_Calib.Offsets_Gyro[1] = off_ref_y;
  INS_Calib.Offsets_Gyro[2] = off_ref_z;
  INS_Calib.Temp_Slope_Gyro[0] = slope[0];
  INS_Calib.Temp_Slope_Gyro[1] = slope[1];
  INS_Calib.Temp_Slope_Gyro[2] = slope[2];
  INS_Calib.Slope_Valid = slope_valid;
  INS_Calib.Stage = INS_CALIB_DONE;
}
#endif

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

  INS_DWT_Init();
#if IMU_Calibration_ENABLE
  INS_BenchCalib_Init();
#endif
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

  const float err = IMU_TEMP_TARGET_C - Temp;
  if (err > 3.0f)
  {
    /* 远离目标温度的快速升温段采用积分分离，避免预热阶段积分饱和引起超调。 */
    TempCtrl_PID.Target = IMU_TEMP_TARGET_C;
    TempCtrl_PID.Measure = Temp;
    TempCtrl_PID.Err[0] = err;
    TempCtrl_PID.Integral = 0.0f;
    TempCtrl_PID.Pout = TempCtrl_PID.Param.KP * err;
    TempCtrl_PID.Iout = 0.0f;
    TempCtrl_PID.Dout = 0.0f;
    TempCtrl_PID.Output = TempCtrl_PID.Pout;
    VAL_LIMIT(TempCtrl_PID.Output, 0.0f, TempCtrl_PID.Param.LimitOutput);
  }
  else
  {
    PID_Calculate(&TempCtrl_PID, IMU_TEMP_TARGET_C, Temp);
    /* 加热器为单向执行器，禁止负积分累积引起降温滞后。 */
    if (TempCtrl_PID.Integral < 0.0f)
    {
      TempCtrl_PID.Integral = 0.0f;
      TempCtrl_PID.Iout = 0.0f;
      TempCtrl_PID.Output = TempCtrl_PID.Pout;
    }
    VAL_LIMIT(TempCtrl_PID.Output, 0.0f, TempCtrl_PID.Param.LimitOutput);
  }

  Heat_Power_Control((uint16_t)(TempCtrl_PID.Output));
}

//------------------------------------------------------------------------------
