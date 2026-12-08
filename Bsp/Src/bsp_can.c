/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : bsp_can.c
 * @brief          : bsp can functions
 * @author         : GrassFan Wang
 * @date           : 2025/01/22
 * @version        : v1.0
 ******************************************************************************
 * @attention      : Pay attention to enable the fdcan filter
 ******************************************************************************
 */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include <string.h>
#include "fdcan.h"
#include "bsp_can.h"
#include "motor.h"
#include "remote_control.h"

/**
 * @brief The structure that contains the Information of FDCAN1 and FDCAN2 Receive.
 */
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO0Frame;
FDCAN_RxFrame_TypeDef FDCAN_RxFIFO1Frame;
volatile BSP_FDCAN_RxStats_TypeDef BSP_FDCAN_RxStats[3];

/**
 * @brief The structure that contains the Information of FDCAN1 Transmit(CLASSIC_CAN).
 */
FDCAN_TxFrame_TypeDef FDCAN1_TxFrame = {
    .hcan = &hfdcan1,
    .Header.IdType = FDCAN_STANDARD_ID,
    .Header.TxFrameType = FDCAN_DATA_FRAME,
    .Header.DataLength = 8,
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .Header.BitRateSwitch = FDCAN_BRS_OFF,
    .Header.FDFormat = FDCAN_CLASSIC_CAN,
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .Header.MessageMarker = 0,
};

/**
 * @brief The structure that contains the Information of FDCAN2 Transmit(CLASSIS_CAN).
 */
FDCAN_TxFrame_TypeDef FDCAN2_TxFrame = {
    .hcan = &hfdcan2,
    .Header.IdType = FDCAN_STANDARD_ID,
    .Header.TxFrameType = FDCAN_DATA_FRAME,
    .Header.DataLength = 8,
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .Header.BitRateSwitch = FDCAN_BRS_OFF,
    .Header.FDFormat = FDCAN_CLASSIC_CAN,
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .Header.MessageMarker = 0,
};

/**
 * @brief The structure that contains the Information of FDCAN3 Transmit (CLASSIC_CAN for C620 wheels).
 */
FDCAN_TxFrame_TypeDef FDCAN3_TxFrame = {
    .hcan = &hfdcan3,
    .Header.IdType = FDCAN_STANDARD_ID,
    .Header.TxFrameType = FDCAN_DATA_FRAME,
    .Header.DataLength = FDCAN_DLC_BYTES_8,
    .Header.ErrorStateIndicator = FDCAN_ESI_ACTIVE,
    .Header.BitRateSwitch = FDCAN_BRS_OFF,
    .Header.FDFormat = FDCAN_CLASSIC_CAN,
    .Header.TxEventFifoControl = FDCAN_NO_TX_EVENTS,
    .Header.MessageMarker = 0,
};

/**
  * @brief  Configures the FDCAN Filter.
            FDCAN1:CLASSIC_CAN  FDCAN2:CLASSIC_CAN  FDCAN3:FDCAN
  * @param  None
  * @retval None
  */
void BSP_FDCAN_Init(void)
{
  FDCAN_FilterTypeDef FDCAN1_FilterConfig;

  FDCAN1_FilterConfig.IdType = FDCAN_STANDARD_ID;     // ����ID����ѡ�� ��׼ID
  FDCAN1_FilterConfig.FilterIndex = 0;                // ��ǰFDCAN��������ţ��������ö�����������˲�ͬ��ID ��������0��1��2....
  FDCAN1_FilterConfig.FilterType = FDCAN_FILTER_MASK; // ������Maskģʽ �غ�������ID1��ID2������
  FDCAN1_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  // ѡ���ĸ�FIFO�����գ�����CubeMX����������FIFO1�͸ĳ�FDCAN_FILTER_TO_RXFIFO1
  FDCAN1_FilterConfig.FilterID1 = 0x00000000; // ������У�ֻҪID2����0x00000000�Ͳ�����˵��κ�ID
  FDCAN1_FilterConfig.FilterID2 = 0x00000000; // ��������

  HAL_FDCAN_ConfigFilter(&hfdcan1, &FDCAN1_FilterConfig); // ���������õ�CAN1

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan1, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);
  // ����CAN1��ȫ�ֹ��ˣ����ǿ���������

  HAL_FDCAN_ActivateNotification(&hfdcan1, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0); // ��FIFO0���������ݽ����ж�

  HAL_FDCAN_Start(&hfdcan1); // ʹ��CAN1

  FDCAN_FilterTypeDef FDCAN2_FilterConfig;

  FDCAN2_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN2_FilterConfig.FilterIndex = 0;
  FDCAN2_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN2_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO0;
  FDCAN2_FilterConfig.FilterID1 = 0x00000000;
  FDCAN2_FilterConfig.FilterID2 = 0x00000000;

  HAL_FDCAN_ConfigFilter(&hfdcan2, &FDCAN2_FilterConfig);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan2, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

  HAL_FDCAN_ActivateNotification(&hfdcan2, FDCAN_IT_RX_FIFO0_NEW_MESSAGE, 0);

  HAL_FDCAN_Start(&hfdcan2);

  FDCAN_FilterTypeDef FDCAN3_FilterConfig;
  FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN3_FilterConfig.FilterIndex = 0;
  FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  FDCAN3_FilterConfig.FilterID1 = 0x00000000;
  FDCAN3_FilterConfig.FilterID2 = 0x00000000;

  HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

  HAL_FDCAN_ActivateNotification(&hfdcan3, FDCAN_IT_RX_FIFO1_NEW_MESSAGE, 0);

  /* FDCAN3 runs Classic CAN at 1 Mbps for C620 wheels; TDC is FD-BRS only. */
  // HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3); // ����FDCAN�ķ����ӳٲ���

  // HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3, 14, 14); // ���ò���ʱ�� ����2�Ͳ���3��ΪTimeSeg1��ֵ

  HAL_FDCAN_Start(&hfdcan3);
}

/**
 * @brief  Function to transmit the FDCAN message.
 * @param  *FDCAN_TxFrame :the structure that contains the Information of FDCAN
 * @retval None
 */
void USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame)
{
  HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame->hcan, &FDCAN_TxFrame->Header, FDCAN_TxFrame->Data);
}

/**
 * @brief  Function to converting the FDCAN1 received message to Fifo0.
 * @param  Identifier: Received the identifier.
 * @param  Data: Array that contains the received massage.
 * @retval None
 */
static void FDCAN1_RxFifo0RxHandler(uint32_t *Identifier, uint8_t Data[8])
{
}

/**
 * @brief  Function to converting the FDCAN2 received message to Fifo1.
 * @param  Identifier: Received the identifier.
 * @param  Data: Array that contains the received massage.
 * @retval None
 */
static void FDCAN2_RxFifo0RxHandler(uint32_t *Identifier, uint8_t Data[8])
{
  DM_Motor_Info_Update(Identifier, Data, &Hip_Motor[0]);
  DM_Motor_Info_Update(Identifier, Data, &Hip_Motor[1]);
  DM_Motor_Info_Update(Identifier, Data, &Hip_Motor[2]);
  DM_Motor_Info_Update(Identifier, Data, &Hip_Motor[3]);
}

/**
 * @brief  Function to converting the FDCAN3 received message to Fifo0.
 * @param  Identifier: Received the identifier.
 * @param  Data: Array that contains the received massage.
 * @retval None
 */
static void FDCAN3_RxFifo1RxHandler(uint32_t *Identifier, uint8_t *Data)
{
  DJI_Motor_Info_Update(Identifier, Data, &Wheel_Motor[0]);
  DJI_Motor_Info_Update(Identifier, Data, &Wheel_Motor[1]);
}

/**
 * @brief  Rx FIFO 0 callback.
 * @param  hfdcan pointer to an FDCAN_HandleTypeDef structure that contains
 *         the configuration information for the specified FDCAN.
 * @param  RxFifo0ITs indicates which Rx FIFO 0 interrupts are signaled.
 *         This parameter can be any combination of @arg FDCAN_Rx_Fifo0_Interrupts.
 * @retval None
 */
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo0ITs)
{
  if ((RxFifo0ITs & FDCAN_IT_RX_FIFO0_NEW_MESSAGE) == 0U ||
      (hfdcan != &hfdcan1 && hfdcan != &hfdcan2))
  {
    return;
  }

  const uint32_t bus = (hfdcan == &hfdcan1) ? 0U : 1U;
  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO0) != 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO0, &FDCAN_RxFIFO0Frame.Header,
                               FDCAN_RxFIFO0Frame.CAN_RX_Buffer) != HAL_OK)
    {
      break;
    }

    FDCAN_RxHeaderTypeDef *header = &FDCAN_RxFIFO0Frame.Header;
    BSP_FDCAN_RxStats[bus].last_identifier = header->Identifier;
    ++BSP_FDCAN_RxStats[bus].received_count;

    if (header->IdType != FDCAN_STANDARD_ID || header->RxFrameType != FDCAN_DATA_FRAME ||
        header->DataLength != FDCAN_DLC_BYTES_8)
    {
      continue;
    }

    memcpy(FDCAN_RxFIFO0Frame.Data, FDCAN_RxFIFO0Frame.CAN_RX_Buffer, sizeof FDCAN_RxFIFO0Frame.Data);
    if (bus == 0U)
    {
      FDCAN1_RxFifo0RxHandler(&header->Identifier, FDCAN_RxFIFO0Frame.Data);
    }
    else
    {
      FDCAN2_RxFifo0RxHandler(&header->Identifier, FDCAN_RxFIFO0Frame.Data);
    }
  }
}

/**
 * @brief  Rx FIFO 1 callback.
 */
void HAL_FDCAN_RxFifo1Callback(FDCAN_HandleTypeDef *hfdcan, uint32_t RxFifo1ITs)
{
  if (hfdcan != &hfdcan3 || (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U)
  {
    return;
  }

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) != 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN_RxFIFO1Frame.Header,
                               FDCAN_RxFIFO1Frame.CAN_RX_Buffer) != HAL_OK)
    {
      break;
    }

    BSP_FDCAN_RxStats[2].last_identifier = FDCAN_RxFIFO1Frame.Header.Identifier;
    ++BSP_FDCAN_RxStats[2].received_count;
    FDCAN_RxHeaderTypeDef *header = &FDCAN_RxFIFO1Frame.Header;
    if (header->IdType == FDCAN_STANDARD_ID && header->RxFrameType == FDCAN_DATA_FRAME &&
        header->DataLength == FDCAN_DLC_BYTES_8)
    {
      /* Copy validated 8-byte Classic CAN payload before dispatching wheel decode. */
      memcpy(FDCAN_RxFIFO1Frame.Data, FDCAN_RxFIFO1Frame.CAN_RX_Buffer, sizeof FDCAN_RxFIFO1Frame.Data);
      FDCAN3_RxFifo1RxHandler(&header->Identifier, FDCAN_RxFIFO1Frame.Data);
    }
  }
}
