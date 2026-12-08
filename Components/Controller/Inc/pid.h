/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : pid.h
  * @brief          : pid functions 
  * @author         : Yan Yuanbin
  * @date           : 2023/04/27
  * @version        : v1.0
  ******************************************************************************
  * @attention      : To be perfected
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef CONTROLLER_PID_H
#define CONTROLLER_PID_H

/* Includes ------------------------------------------------------------------*/
#include "config.h"
#include "lpf.h"
/* Exported defines -----------------------------------------------------------*/
/**
 * @brief macro definition of the VAL_LIMIT that restricts the value of the specified variable.
 * @param x: the specified variable
 * @param min: the minimum value of the specified variable
 * @param max: the maximum value of the specified variable
 * @retval none
 */
#define VAL_LIMIT(x,min,max)  do{ \
                                    if ((x) > (max)) {(x) = (max);} \
                                    else if ((x) < (min)) {(x) = (min);} \
                                }while(0U)

/**
 * @brief macro definition of the number of pid parameters
*/
#ifndef PID_PARAMETER_NUM
#define PID_PARAMETER_NUM 7
#endif

/* Exported types ------------------------------------------------------------*/
/**
 * @brief typedef enum that contains the Error status for the pid controller.
 */
typedef enum
{
    PID_ERROR_NONE = 0x00U, /*!< No error */
    PID_FAILED_INIT = 0x01U, /*!< Initialization failed */
    PID_CALC_NANINF = 0x02U, /*!< Not-a-number (NaN) or infinity is generated */
    PID_Status_NUM,
} PID_Status_e;

/**
 * @brief typedef enum that contains the type for the pid controller.
 */
typedef enum
{
    PID_Type_None = 0x00U, /*!< No Type */
    PID_POSITION = 0x01U, /*!< position pid */
    PID_VELOCITY = 0x02U, /*!< velocity pid */
    PID_TYPE_NUM,
} PID_Type_e;

/**
 * @brief typedef structure that contains the information for the pid Error handler.
 */
typedef struct
{
    uint16_t ErrorCount; /*!< Error status judgment count */
    PID_Status_e Status; /*!< Error Status */
} PID_ErrorHandler_Typedef;

/**
 * @brief typedef structure that contains the parameters for the pid controller.
 */
typedef struct
{
    float KP; // Proportional gain.
    float KI; // Integral gain.
    float KD; // Derivative gain.
    float Alpha; // First-order low-pass filter coefficient for the derivative output.
    float Deadband; // Output is held while the absolute error is below this threshold.
    float LimitIntegral; // Absolute limit of the accumulated error.
    float LimitOutput; // Absolute limit of the controller output.
} PID_Parameter_Typedef;

/**
 * @brief typedef structure that contains the information for the pid controller.
 */
typedef struct _PID_TypeDef
{
    PID_Type_e Type; // PID mode: position form or incremental (velocity) form.

    float Target; // Controller setpoint.
    float Measure; // Measured feedback value.

    float Err[3]; // Target minus measurement: current error and the two previous errors.
    float Integral; // Accumulated error for position-form PID.
    float Pout; // Proportional output term.
    float Iout; // Integral output term.
    float Dout; // Derivative output term.
    float Output; // Controller output, clamped to the configured limits.

    LowPassFilter1p_Info_TypeDef Dout_LPF; // First-order low-pass filter for the derivative output.


    PID_Parameter_Typedef Param; // PID gains, filter coefficient, deadband, and limits.
    PID_ErrorHandler_Typedef ERRORHandler; // PID error status and counter.

    /**
     * @brief Function pointer for initializing the PID parameters.
     * @param PID Pointer to the PID controller state and configuration.
     * @param Param Array containing the PID gains, filter coefficient, deadband, and limits.
     * @return PID_ERROR_NONE on success, or PID_FAILED_INIT on initialization failure.
     */
    PID_Status_e (*PID_Param_Init)(struct _PID_TypeDef* PID, float* Param);

    /**
     * @brief Function pointer for clearing error history, the integral accumulator, and output terms.
     * @param PID Pointer to the PID controller state and configuration.
     * @return None.
     */
    void (*PID_Calc_Clear)(struct _PID_TypeDef* PID);
} PID_Info_TypeDef;


/* Exported functions prototypes ---------------------------------------------*/
/**
 * @brief Initializes the PID Controller.
 */
extern void PID_Init(PID_Info_TypeDef* Pid, PID_Type_e type, float para[PID_PARAMETER_NUM]);
/**
  * @brief Calculate the PID controller output.
  */
extern float PID_Calculate(PID_Info_TypeDef* PID, float Target, float Measure);

#endif //CONTROLLER_PID_H
