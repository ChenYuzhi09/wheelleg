/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : INS_Task.h
  * @brief          : INS task
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef INS_TASK_H
#define INS_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"
#include "Config.h"

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef structure that contains the information for the INS.
 */
typedef struct
{
    float Pitch_Angle; /*!< Chassis FLU ZYX pitch in degrees, nose-down positive. */
    float Yaw_Angle;   /*!< Chassis FLU heading in degrees, wrapped to +/-180, relative to the EKF world frame. */
    float Yaw_TolAngle; /*!< Continuous chassis FLU heading in degrees. */
    float Roll_Angle;  /*!< Chassis FLU ZYX roll in degrees, left side up positive. */

    float Pitch_Gyro;  /*!< Chassis FLU Y-axis angular velocity in degrees/s. */
    float Yaw_Gyro;    /*!< Chassis FLU Z-axis angular velocity in degrees/s. */
    float Roll_Gyro;   /*!< Chassis FLU X-axis angular velocity in degrees/s. */

    float Angle[3];   /*!< EKF Euler angles in the INS frame, ordered yaw, roll, pitch, in rad. */
    float Gyro[3];    /*!< Chassis FLU angular velocity in rad/s, with mounting trim. */
    float Accel[3];   /*!< Chassis FLU specific force in m/s^2, with mounting trim. */
    float Gravity[3]; /*!< Unit down vector in chassis FLU, with mounting trim. */

    float Last_Yaw_Angle;
    int32_t YawRoundCount;
} INS_Info_Typedef;

#if IMU_Calibration_ENABLE
typedef enum
{
    INS_CALIB_WARMUP = 0U,   /*!< Heating to IMU_TEMP_TARGET_C while fitting gyro temp slope. */
    INS_CALIB_SAMPLING = 1U, /*!< Holding at IMU_TEMP_TARGET_C and averaging steady-state bias. */
    INS_CALIB_DONE = 2U,     /*!< Done: copy Offsets_Gyro & Temp_Slope_Gyro back to Config.h. */
} INS_CalibStage_e;

typedef struct
{
    INS_CalibStage_e Stage;
    bool Slope_Valid;
    uint32_t Warmup_Samples;
    uint32_t Steady_Samples;
    uint32_t Motion_Resets;
    float Min_Temp_C;
    float Max_Temp_C;
    float Mean_Steady_Temp_C;
    float Offsets_Gyro[3];
    float Temp_Slope_Gyro[3];
} INS_CalibInfo_Typedef;

extern INS_CalibInfo_Typedef INS_Calib;
#endif

/* Externs---------------------------------------------------------*/
extern INS_Info_Typedef INS_Info;
/* Atomically copy IMU vectors; false when age exceeds 10 ms or values/norm are invalid. */
bool INS_ReadValid(float gyro[3], float gravity[3], float accel[3]);

#endif //INS_TASK_H
