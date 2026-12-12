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

/* Includes ------------------------------------------------------------------*/
#include "cmsis_os.h"
#include "Detect_Task.h"
#include "INS_Task.h"
#include "Config.h"
#include "remote_control.h"
#include "Task_Config.h"
#include <math.h>
#include <string.h>

Detect_Info_Typedef Detect_Info;

static void Detect_Fall_Update(float dt_s);
bool Detect_IsFallen(void);

void Detect_Task(void const *argument)
{
    /* USER CODE BEGIN Detect_Task */
    (void)argument;
    memset(&Detect_Info, 0, sizeof(Detect_Info));
    TickType_t last_wake = xTaskGetTickCount();
    const float dt_s = (float)DETECT_PERIOD_MS * 0.001f;

    /* Infinite loop */
    for (;;)
    {
      Remote_Message_Moniter(&remote_ctrl);
      Detect_Fall_Update(dt_s);

      vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(DETECT_PERIOD_MS));
    }
    /* USER CODE END Detect_Task */
}

static void Detect_Fall_Update(float dt_s)
{
    static float confirm_s = 0.0f;
    static bool fallen = false;
    float ins_gravity[3];

    taskENTER_CRITICAL();
    memcpy(ins_gravity, INS_Info.Gravity, sizeof(ins_gravity));
    taskEXIT_CRITICAL();

    const float norm_sq = ins_gravity[0] * ins_gravity[0] +
                          ins_gravity[1] * ins_gravity[1] +
                          ins_gravity[2] * ins_gravity[2];
    if (!isfinite(norm_sq) || norm_sq < 0.5f || norm_sq > 1.5f)
    {
        return;
    }

    float cos_tilt = -ins_gravity[2] / sqrtf(norm_sq);
    VAL_LIMIT(cos_tilt, -1.0f, 1.0f);
    const float tilt_deg = acosf(cos_tilt) * RadiansToDegrees;

    if (!fallen)
    {
        if (tilt_deg >= POLICY_FALL_DETECT_TILT_DEG)
        {
            confirm_s += dt_s;
            if (confirm_s >= POLICY_FALL_CONFIRM_S - 1.0e-5f)
            {
                confirm_s = POLICY_FALL_CONFIRM_S;
                fallen = true;
            }
        }
        else
        {
            confirm_s = 0.0f;
        }
    }
    else
    {
        const float clear_deg = POLICY_FALL_DETECT_TILT_DEG;
        if (tilt_deg <= clear_deg)
        {
            fallen = false;
            confirm_s = 0.0f;
        }
    }

    taskENTER_CRITICAL();
    Detect_Info.tilt_deg = tilt_deg;
    Detect_Info.fall_confirm_s = confirm_s;
    Detect_Info.fallen = fallen;
    taskEXIT_CRITICAL();
}

bool Detect_IsFallen(void)
{
    taskENTER_CRITICAL();
    const bool fallen = Detect_Info.fallen;
    taskEXIT_CRITICAL();
    return fallen;
}