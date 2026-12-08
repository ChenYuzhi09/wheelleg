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

/* 跌倒回正迟滞角 [deg]：进入跌倒使用 POLICY_FALL_DETECT_TILT_DEG (45°)，
 * 回正至 40° 以内才清除 fallen 标志，避免在临界倾角附近抖动。 */
#define DETECT_FALL_CLEAR_HYSTERESIS_DEG 5.0f

Detect_Info_Typedef Detect_Info;

static void Detect_ApplyImuMountTrim(float vec[3])
{
    const float pitch_rad = POLICY_IMU_PITCH_OFFSET_DEG * DegreesToRadians;
    const float roll_rad = POLICY_IMU_ROLL_OFFSET_DEG * DegreesToRadians;

    if (pitch_rad != 0.0f)
    {
        const float cp = cosf(pitch_rad);
        const float sp = sinf(pitch_rad);
        const float x = vec[0];
        const float z = vec[2];
        vec[0] = cp * x + sp * z;
        vec[2] = -sp * x + cp * z;
    }

    if (roll_rad != 0.0f)
    {
        const float cr = cosf(roll_rad);
        const float sr = sinf(roll_rad);
        const float y = vec[1];
        const float z = vec[2];
        vec[1] = cr * y - sr * z;
        vec[2] = sr * y + cr * z;
    }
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

    /* 与 Policy_Task 使用完全一致的 FLU 坐标变换和 IMU 安装偏角补偿。 */
    float body_gravity[3] = {
        POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[1],
        -POLICY_IMU_RFU_TO_FLU_SIGN * ins_gravity[0],
        ins_gravity[2],
    };
    Detect_ApplyImuMountTrim(body_gravity);

    float cos_tilt = -body_gravity[2] / sqrtf(norm_sq);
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
        const float clear_deg = POLICY_FALL_DETECT_TILT_DEG - DETECT_FALL_CLEAR_HYSTERESIS_DEG;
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

void Detect_Task(void const* argument)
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
