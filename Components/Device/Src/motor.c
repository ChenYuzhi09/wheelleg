/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : motor.c
 * @brief          : Motor interfaces functions
 * @author         : GrassFan Wang
 * @date           : 2025/01/22
 * @version        : v1.0
 ******************************************************************************
 * @attention      : None
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "motor.h"

/**
 * @brief The structure that contains the Information of yaw motor.Use DJI GM6020 motor.
 */
DJI_Motor_Info_Typedef Wheel_Motor[2] =
    {

        [0] = {
            .Type = Wheel_M3508,
            .FDCANFrame = {
                .TxIdentifier = 0x200,
                .RxIdentifier = 0x201,
            }},
        [1] = {.Type = Wheel_M3508, 
            .FDCANFrame = {              
                .TxIdentifier = 0x200,              
                .RxIdentifier = 0x202,
            }},

};
//------------------------------------------------------------------------------
/**
 * @brief 髋关节 DM8009 电机表，严格按策略关节顺序排列：
 *        [0]=L_f (左前, 0x02/0x12), [1]=L_r (左后, 0x01/0x11),
 *        [2]=R_r (右后, 0x04/0x14), [3]=R_f (右前, 0x03/0x13)。
 *        已通过台架压腿/前摆实测验证：收腿时 L_f/R_f 变负、L_r/R_r 变正，
 *        轮子前摆时同侧前后髋均变负。
 */
DM_Motor_Info_Typedef Hip_Motor[4] = {

    /* [0] Left Front (L_f) */
    [0] = {
        .Control_Mode = MIT,
        .Param_Range = {
            .P_MAX = 3.141593f,
            .V_MAX = 45.f,
            .T_MAX = 54.f},
        .FDCANFrame = {
            .TxIdentifier = 0x02,
            .RxIdentifier = 0x12,
        },
    },

    /* [1] Left Rear (L_r) */
    [1] = {
        .Control_Mode = MIT,
        .Param_Range = {
            .P_MAX = 3.141593f,
            .V_MAX = 45.f,
            .T_MAX = 54.f},
        .FDCANFrame = {
            .TxIdentifier = 0x01,
            .RxIdentifier = 0x11,
        },
    },

    /* [2] Right Rear (R_r) */
    [2] = {
        .Control_Mode = MIT,
        .Param_Range = {
            .P_MAX = 3.141593f,
            .V_MAX = 45.f,
            .T_MAX = 54.f},
        .FDCANFrame = {
            .TxIdentifier = 0x04,
            .RxIdentifier = 0x14,
        },
    },

    /* [3] Right Front (R_f) */
    [3] = {
        .Control_Mode = MIT,
        .Param_Range = {
            .P_MAX = 3.141593f,
            .V_MAX = 45.f,
            .T_MAX = 54.f},
        .FDCANFrame = {
            .TxIdentifier = 0x03,
            .RxIdentifier = 0x13,
        },
    },

};
//------------------------------------------------------------------------------

/**
 * @brief  ������ֵת��Ϊ�Ƕ�(�ۼ� ���float���ֵ)
 */
/* Reserved for unwrapped wheel odometry if PARKING_FEEDBACK is enabled. */
static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_Data_Typedef *, float, uint16_t) __attribute__((unused));
/**
 * @brief  ������ֵת��Ϊ�Ƕ�(��Χ ����180��)
 */
static float DJI_Motor_Encoder_To_Angle(DJI_Motor_Data_Typedef *, float, uint16_t);

float F_Loop_Constrain(float Input, float Min_Value, float Max_Value);

static float uint_to_float(int X_int, float X_min, float X_max, int Bits);

static int float_to_uint(float x, float x_min, float x_max, int bits);

//------------------------------------------------------------------------------

/**
 * @brief  Update the DJI motor Information
 * @param  Identifier  pointer to the specifies the standard identifier.
 * @param  Rx_Buf  pointer to the can receive data
 * @param  DJI_Motor pointer to a DJI_Motor_Info_t structure
 *         that contains the information of DJI motor
 * @retval None
 */
void DJI_Motor_Info_Update(uint32_t *Identifier, uint8_t *Rx_Buf, DJI_Motor_Info_Typedef *DJI_Motor)
{
    /* check the Identifier */
    if (*Identifier != DJI_Motor->FDCANFrame.RxIdentifier)
        return;

    /* decode the motor feedback */
    DJI_Motor->Data.Temperature = Rx_Buf[6];
    DJI_Motor->Data.Encoder = ((int16_t)Rx_Buf[0] << 8 | (int16_t)Rx_Buf[1]);
    DJI_Motor->Data.Current = ((int16_t)Rx_Buf[4] << 8 | (int16_t)Rx_Buf[5]);
    const int16_t motor_rpm = (int16_t)(((uint16_t)Rx_Buf[2] << 8) | Rx_Buf[3]);

    /* select the reduction ratio for both angle and speed */
    float reduction_ratio;
    switch (DJI_Motor->Type)
    {
    case DJI_GM6020:
        reduction_ratio = 1.f;
        break;

    case DJI_M3508:
        reduction_ratio = 3591.f / 187.f;
        break;

    case Wheel_M3508:
        reduction_ratio = 268.f / 17.f;
        break;

    case DJI_M2006:
        reduction_ratio = 36.f;
        break;

    default:
        DJI_Motor->Data.Velocity = motor_rpm;
        return;
    }

    DJI_Motor->Data.Angle = DJI_Motor_Encoder_To_Angle(&DJI_Motor->Data, reduction_ratio, 8192);
    DJI_Motor->Data.Velocity = (float)motor_rpm / reduction_ratio;
    DJI_Motor->Data.LastFeedbackMs = HAL_GetTick();
}

//------------------------------------------------------------------------------

/**
 * @brief  float loop constrain
 * @param  Input    the specified variables
 * @param  minValue minimum number of the specified variables
 * @param  maxValue maximum number of the specified variables
 * @retval variables
 */
float F_Loop_Constrain(float Input, float Min_Value, float Max_Value)
{
    if (Max_Value < Min_Value)
    {
        return Input;
    }

    float len = Max_Value - Min_Value;

    if (Input > Max_Value)
    {
        do
        {
            Input -= len;
        } while (Input > Max_Value);
    }
    else if (Input < Min_Value)
    {
        do
        {
            Input += len;
        } while (Input < Min_Value);
    }
    return Input;
}

//------------------------------------------------------------------------------

/**
 * @brief  transform the Encoder(0-8192) to anglesum(3.4E38)
 * @param  *Info        pointer to a Motor_Data_Typedef structure that
 *					             contains the infomation for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXEncoder   the specified motor max Encoder number
 * @retval anglesum
 */
static float DJI_Motor_Encoder_To_Anglesum(DJI_Motor_Data_Typedef *Data, float Torque_Ratio, uint16_t MAXEncoder)
{
    float res1 = 0, res2 = 0;

    if (Data == NULL)
        return 0;

    /* Judge the motor Initlized */
    if (Data->Initlized != true)
    {
        /* update the last Encoder */
        Data->Last_Encoder = Data->Encoder;

        /* reset the angle */
        Data->Angle = 0;

        /* Set the init flag */
        Data->Initlized = true;
    }

    /* get the possiable min Encoder err */
    if (Data->Encoder < Data->Last_Encoder)
    {
        res1 = Data->Encoder - Data->Last_Encoder + MAXEncoder;
    }
    else if (Data->Encoder > Data->Last_Encoder)
    {
        res1 = Data->Encoder - Data->Last_Encoder - MAXEncoder;
    }
    res2 = Data->Encoder - Data->Last_Encoder;

    /* update the last Encoder */
    Data->Last_Encoder = Data->Encoder;

    /* transforms the Encoder data to tolangle */
    if (fabsf(res1) > fabsf(res2))
    {
        Data->Angle += (float)res2 / (MAXEncoder * Torque_Ratio) * 360.f;
    }
    else
    {
        Data->Angle += (float)res1 / (MAXEncoder * Torque_Ratio) * 360.f;
    }

    return Data->Angle;
}

//------------------------------------------------------------------------------

/**
 * @brief  transform the Encoder(0-8192) to angle(-180-180)
 * @param  *Data        pointer to a Motor_Data_Typedef structure that
 *					             contains the Data for the specified motor
 * @param  torque_ratio the specified motor torque ratio
 * @param  MAXEncoder   the specified motor max Encoder number
 * @retval angle
 */
float DJI_Motor_Encoder_To_Angle(DJI_Motor_Data_Typedef *Data, float torque_ratio, uint16_t MAXEncoder)
{
    float Encoder_Err = 0.f;

    /* check the motor init */
    if (Data->Initlized != true)
    {
        /* update the last Encoder */
        Data->Last_Encoder = Data->Encoder;

        /* reset the angle */
        Data->Angle = Data->Encoder / (MAXEncoder * torque_ratio) * 360.f;

        /* config the init flag */
        Data->Initlized = true;
    }

    Encoder_Err = Data->Encoder - Data->Last_Encoder;

    /* 0 -> MAXEncoder */
    if (Encoder_Err > MAXEncoder * 0.5f)
    {
        Data->Angle += (float)(Encoder_Err - MAXEncoder) / (MAXEncoder * torque_ratio) * 360.f;
    }
    /* MAXEncoder-> 0 */
    else if (Encoder_Err < -MAXEncoder * 0.5f)
    {
        Data->Angle += (float)(Encoder_Err + MAXEncoder) / (MAXEncoder * torque_ratio) * 360.f;
    }
    else
    {
        Data->Angle += (float)(Encoder_Err) / (MAXEncoder * torque_ratio) * 360.f;
    }

    /* update the last Encoder */
    Data->Last_Encoder = Data->Encoder;

    /* loop constrain */
    Data->Angle = F_Loop_Constrain(Data->Angle, -180.f, 180.f);

    return Data->Angle;
}

/**
 * @brief  Transmit enable disable save zero position Command to DM motor
 * @param  *FDCAN_TxFrame��pointer to the FDCAN_TxFrame_TypeDef.
 * @param  *DM_Motor��pointer to the DM_Motor
 * @param  CMD��Transmit Command  (DJI_Motor_Type_e)
 * @retval None
 */
void DM_Motor_Command(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame, DM_Motor_Info_Typedef *DM_Motor, uint8_t CMD)
{
    FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier;

    FDCAN_TxFrame->Data[0] = 0xFF;
    FDCAN_TxFrame->Data[1] = 0xFF;
    FDCAN_TxFrame->Data[2] = 0xFF;
    FDCAN_TxFrame->Data[3] = 0xFF;
    FDCAN_TxFrame->Data[4] = 0xFF;
    FDCAN_TxFrame->Data[5] = 0xFF;
    FDCAN_TxFrame->Data[6] = 0xFF;

    switch (CMD)
    {
    case Motor_Enable:
        FDCAN_TxFrame->Data[7] = 0xFC;
        break;

    case Motor_Disable:
        FDCAN_TxFrame->Data[7] = 0xFD;
        break;

    case Motor_Save_Zero_Position:
        FDCAN_TxFrame->Data[7] = 0xFE;
        break;

    default:
        break;
    }

    USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
}

/**
 * @brief  CAN Transmit DM motor Information
 * @param  *FDCAN_TxFrame  pointer to the FDCAN_TxFrame_TypeDef.
 * @param  *DM_Motor  pointer to the DM_Motor
 * @param  Postion Velocity KP KD Torgue: Target
 * @retval None
 */
void DM_Motor_CAN_TxMessage(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame, DM_Motor_Info_Typedef *DM_Motor, float Postion,
                            float Velocity, float KP, float KD, float Torque)
{
    if (DM_Motor->Control_Mode == MIT)
    {
        uint16_t Postion_Tmp, Velocity_Tmp, Torque_Tmp, KP_Tmp, KD_Tmp;

        Postion_Tmp = float_to_uint(Postion, -DM_Motor->Param_Range.P_MAX, DM_Motor->Param_Range.P_MAX, 16);
        Velocity_Tmp = float_to_uint(Velocity, -DM_Motor->Param_Range.V_MAX, DM_Motor->Param_Range.V_MAX, 12);
        Torque_Tmp = float_to_uint(Torque, -DM_Motor->Param_Range.T_MAX, DM_Motor->Param_Range.T_MAX, 12);
        KP_Tmp = float_to_uint(KP, 0, 500, 12);
        KD_Tmp = float_to_uint(KD, 0, 5, 12);

        FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier;

        FDCAN_TxFrame->Data[0] = (uint8_t)(Postion_Tmp >> 8);
        FDCAN_TxFrame->Data[1] = (uint8_t)(Postion_Tmp);
        FDCAN_TxFrame->Data[2] = (uint8_t)(Velocity_Tmp >> 4);
        FDCAN_TxFrame->Data[3] = (uint8_t)((Velocity_Tmp & 0x0F) << 4) | (uint8_t)(KP_Tmp >> 8);
        FDCAN_TxFrame->Data[4] = (uint8_t)(KP_Tmp);
        FDCAN_TxFrame->Data[5] = (uint8_t)(KD_Tmp >> 4);
        FDCAN_TxFrame->Data[6] = (uint8_t)((KD_Tmp & 0x0F) << 4) | (uint8_t)(Torque_Tmp >> 8);
        FDCAN_TxFrame->Data[7] = (uint8_t)(Torque_Tmp);
    }
    else if (DM_Motor->Control_Mode == POSITION_VELOCITY)
    {
        uint8_t *Postion_Tmp, *Velocity_Tmp;

        Postion_Tmp = (uint8_t *)&Postion;
        Velocity_Tmp = (uint8_t *)&Velocity;

        FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x100;

        FDCAN_TxFrame->Data[0] = *(Postion_Tmp);
        FDCAN_TxFrame->Data[1] = *(Postion_Tmp + 1);
        FDCAN_TxFrame->Data[2] = *(Postion_Tmp + 2);
        FDCAN_TxFrame->Data[3] = *(Postion_Tmp + 3);
        FDCAN_TxFrame->Data[4] = *(Velocity_Tmp);
        FDCAN_TxFrame->Data[5] = *(Velocity_Tmp + 1);
        FDCAN_TxFrame->Data[6] = *(Velocity_Tmp + 2);
        FDCAN_TxFrame->Data[7] = *(Velocity_Tmp + 3);
    }
    else if (DM_Motor->Control_Mode == VELOCITY)
    {
        uint8_t *Velocity_Tmp;
        Velocity_Tmp = (uint8_t *)&Velocity;

        FDCAN_TxFrame->Header.Identifier = DM_Motor->FDCANFrame.TxIdentifier + 0x200;

        FDCAN_TxFrame->Data[0] = *(Velocity_Tmp);
        FDCAN_TxFrame->Data[1] = *(Velocity_Tmp + 1);
        FDCAN_TxFrame->Data[2] = *(Velocity_Tmp + 2);
        FDCAN_TxFrame->Data[3] = *(Velocity_Tmp + 3);
        FDCAN_TxFrame->Data[4] = 0;
        FDCAN_TxFrame->Data[5] = 0;
        FDCAN_TxFrame->Data[6] = 0;
        FDCAN_TxFrame->Data[7] = 0;
    }

    USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame);
}

//------------------------------------------------------------------------------

/**
 * @brief  Update the DM_Motor Information
 * @param  Identifier:  pointer to the specifies the standard identifier.
 * @param  Rx_Buf:  pointer to the can receive data
 * @param  DM_Motor: pointer to a DM_Motor_Info_Typedef structure that contains the information of DM_Motor
 * @retval None
 */
void DM_Motor_Info_Update(uint32_t *Identifier, uint8_t *Rx_Buf, DM_Motor_Info_Typedef *DM_Motor)
{
    if (*Identifier != DM_Motor->FDCANFrame.RxIdentifier)
        return;

    DM_Motor->Data.State = Rx_Buf[0] >> 4;
    DM_Motor->Data.P_int = ((uint16_t)(Rx_Buf[1]) << 8) | ((uint16_t)(Rx_Buf[2]));
    DM_Motor->Data.V_int = ((uint16_t)(Rx_Buf[3]) << 4) | ((uint16_t)(Rx_Buf[4]) >> 4);
    DM_Motor->Data.T_int = ((uint16_t)(Rx_Buf[4] & 0xF) << 8) | ((uint16_t)(Rx_Buf[5]));
    DM_Motor->Data.Torque = uint_to_float(DM_Motor->Data.T_int, -DM_Motor->Param_Range.T_MAX,
                                          DM_Motor->Param_Range.T_MAX, 12);
    DM_Motor->Data.Position = uint_to_float(DM_Motor->Data.P_int, -DM_Motor->Param_Range.P_MAX,
                                            DM_Motor->Param_Range.P_MAX, 16);
    DM_Motor->Data.Velocity = uint_to_float(DM_Motor->Data.V_int, -DM_Motor->Param_Range.V_MAX,
                                            DM_Motor->Param_Range.V_MAX, 12);
    DM_Motor->Data.Angle = DM_Motor->Data.Position * Rad_to_angle;
    DM_Motor->Data.Temperature_MOS = (float)(Rx_Buf[6]);
    DM_Motor->Data.Temperature_Rotor = (float)(Rx_Buf[7]);
    DM_Motor->Data.LastFeedbackMs = HAL_GetTick();
    DM_Motor->Data.Initlized = true;
}

//------------------------------------------------------------------------------

static float uint_to_float(int X_int, float X_min, float X_max, int Bits)
{
    float span = X_max - X_min;
    float offset = X_min;
    return ((float)X_int) * span / ((float)((1 << Bits) - 1)) + offset;
}

static int float_to_uint(float x, float x_min, float x_max, int bits)
{
    /* Guard NaN/Inf and clamp to [x_min, x_max] before integer quantization so
     * out-of-range inputs can never wrap modulo 2^bits to opposite full-scale
     * torque or corrupt adjacent packed fields in the MIT CAN frame. */
    if (!isfinite(x))
    {
        x = 0.0f;
    }
    if (x < x_min)
    {
        x = x_min;
    }
    else if (x > x_max)
    {
        x = x_max;
    }

    const float span = x_max - x_min;
    const float offset = x_min;
    const int max_int = (1 << bits) - 1;
    int result = (int)((x - offset) * ((float)max_int) / span);
    if (result < 0)
    {
        result = 0;
    }
    else if (result > max_int)
    {
        result = max_int;
    }
    return result;
}
