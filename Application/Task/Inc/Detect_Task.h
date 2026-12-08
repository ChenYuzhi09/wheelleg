/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : Detect_Task.h
  * @brief          : Detect task
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : None
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef DETECT_TASK_H
#define DETECT_TASK_H

/* Includes ------------------------------------------------------------------*/
#include "stdint.h"
#include "stdbool.h"

/* 系统检测状态（由 500 Hz Detect_Task 持续更新，电机失能时同样可用于台架验证）。 */
typedef struct
{
    float tilt_deg;       /* 机体相对世界竖直方向的倾斜角 [deg]（已含 IMU 安装偏角补偿） */
    float fall_confirm_s; /* 连续超过跌倒倾角阈值的累计时间 [s] */
    bool fallen;          /* 跌倒确认标志：持续超过 POLICY_FALL_CONFIRM_S 为 true，回正后清零 */
} Detect_Info_Typedef;

extern Detect_Info_Typedef Detect_Info;

/* 线程安全读取跌倒确认标志。 */
bool Detect_IsFallen(void);


#endif //DETECT_TASK_H
