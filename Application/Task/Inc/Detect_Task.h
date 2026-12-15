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
    bool fallen;          /* 跌倒确认标志：持续倾斜、严重倾倒或侧倒置位，回正后清零 */
} Detect_Info_Typedef;

extern Detect_Info_Typedef Detect_Info;

#include "Config.h"
typedef struct {
    bool fallen;
    float tilted_s, severe_s, lateral_s;
} FallGuard;

static inline void FallGuard_Update(FallGuard *g, float tilt, float lateral, float dt)
{
    if (!isfinite(tilt) || !isfinite(lateral) || tilt < POLICY_FALL_CLEAR_DEG) {
        *g = (FallGuard){0};
        return;
    }
    g->tilted_s = tilt >= POLICY_FALL_DETECT_TILT_DEG ? g->tilted_s + dt : 0;
    g->severe_s = tilt >= POLICY_FALL_SEVERE_DEG ? g->severe_s + dt : 0;
    g->lateral_s = fabsf(lateral) >= .8f && g->tilted_s > 0 ? g->lateral_s + dt : 0;
    g->fallen |= g->tilted_s + 1e-6f >= POLICY_FALL_CONFIRM_S ||
                 g->severe_s + 1e-6f >= POLICY_FALL_SEVERE_S ||
                 g->lateral_s + 1e-6f >= POLICY_FALL_LATERAL_S;
}

/* 线程安全读取跌倒确认标志。 */
bool Detect_IsFallen(void);


#endif //DETECT_TASK_H
