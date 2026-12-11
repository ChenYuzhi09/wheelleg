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

/* Externs---------------------------------------------------------*/
extern INS_Info_Typedef INS_Info;

#endif //INS_TASK_H
