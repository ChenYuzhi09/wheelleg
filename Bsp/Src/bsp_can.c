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
#include "Control_Task.h"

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

/* FDCAN2 and FDCAN3 have independent state. Only Comm_Task restarts a
 * controller. Never reset the shared FDCAN clock or touch FDCAN1. */
volatile BSP_FDCAN_DiagType BSP_FDCAN_Diag[3];
#define MOTOR_CAN_ERRORS (FDCAN_IT_BUS_OFF | FDCAN_IT_ERROR_WARNING | FDCAN_IT_ERROR_PASSIVE)
#define HIP_EVENTS (MOTOR_CAN_ERRORS | FDCAN_IT_RX_FIFO0_NEW_MESSAGE | FDCAN_IT_RX_FIFO0_MESSAGE_LOST)
#define WHEEL_EVENTS (MOTOR_CAN_ERRORS | FDCAN_IT_RX_FIFO1_NEW_MESSAGE | FDCAN_IT_RX_FIFO1_MESSAGE_LOST)
enum
{
  FAULT_BO = 1,
  FAULT_TX = 2,
  FAULT_SILENT = 4,
  FAULT_INIT = 8
};
static volatile uint32_t bo_edges[3];
static uint32_t handled_edges[3], pending[3], since_ms[3];

static FDCAN_HandleTypeDef *MotorCAN(unsigned i)
{
  return i == 1U ? &hfdcan2 : &hfdcan3;
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *h, uint32_t events)
{
  if (h != &hfdcan2 && h != &hfdcan3)
    return;
  const unsigned i = h == &hfdcan2 ? 1U : 2U;
  if (events & FDCAN_IT_ERROR_WARNING)
    ++BSP_FDCAN_Diag[i].warning_edges;
  if (events & FDCAN_IT_ERROR_PASSIVE)
    ++BSP_FDCAN_Diag[i].passive_edges;
  /* BO interrupt fires on both edges. Ignore the return to normal. */
  if ((events & FDCAN_IT_BUS_OFF) && (h->Instance->CCCR & FDCAN_CCCR_INIT))
    ++bo_edges[i];
}

static uint32_t MotorCANBlocked(unsigned i)
{
  return pending[i] || BSP_FDCAN_Diag[i].phase || bo_edges[i] != handled_edges[i] ||
         (MotorCAN(i)->Instance->CCCR & FDCAN_CCCR_INIT);
}

uint32_t BSP_FDCAN_Blocked(void)
{
  return MotorCANBlocked(1) | (MotorCANBlocked(2) << 1);
}

void BSP_FDCAN_SilentStart(uint32_t mask)
{
  for (unsigned i = 1; i <= 2; ++i)
    if (mask & (1U << (i - 1U)))
    {
      ++BSP_FDCAN_Diag[i].silent_starts;
      pending[i] |= FAULT_SILENT;
    }
}

void BSP_FDCAN_CancelDrive(void)
{
  for (unsigned i = 1; i <= 2; ++i)
  {
    FDCAN_HandleTypeDef *h = MotorCAN(i);
    uint32_t queued = h->Instance->TXBRP;
    if (queued && h->State == HAL_FDCAN_STATE_BUSY &&
        HAL_FDCAN_AbortTxRequest(h, queued) != HAL_OK)
      pending[i] |= FAULT_TX;
  }
}

/* Return the buses that just left recovery. This does not certify that any
 * motor is online. Comm must send safe commands and require a new OFF. */
uint32_t BSP_FDCAN_Service(void)
{
  uint32_t restarted = 0;
  const uint32_t now = HAL_GetTick();
  for (unsigned i = 1; i <= 2; ++i)
  {
    FDCAN_HandleTypeDef *h = MotorCAN(i);
    volatile BSP_FDCAN_DiagType *d = &BSP_FDCAN_Diag[i];
    const uint32_t edge = bo_edges[i];
    const uint32_t psr = h->Instance->PSR;
    /* Reading PSR can clear LEC. Keep the latest actual protocol error. */
    if ((psr & 7U) > 0U && (psr & 7U) < 7U)
      d->last_error_code = psr & 7U;
    const uint32_t init = h->Instance->CCCR & FDCAN_CCCR_INIT;
    if (d->phase == 0U)
    {
      if ((psr & FDCAN_PSR_BO) || edge != handled_edges[i])
      {
        pending[i] |= FAULT_BO;
        ++d->bus_off_count;
      }
      if (init)
        pending[i] |= FAULT_INIT;
      if (!pending[i])
        continue;
      d->fault_ms = now;
      d->reason = pending[i];
      d->psr = psr;
      d->ecr = h->Instance->ECR;
      d->tec = d->ecr & 255U;
      d->rec = (d->ecr >> 8) & 127U;
      d->cccr = h->Instance->CCCR;
      d->txfqs = h->Instance->TXFQS;
      d->txbrp = h->Instance->TXBRP;
      d->rxf = i == 1U ? h->Instance->RXF0S : h->Instance->RXF1S;
      d->hal_error = h->ErrorCode;
      d->phase = 1U;
      since_ms[i] = now;
    }
    else if (d->phase == 1U)
    {
      if (now - since_ms[i] < 100U)
        continue;
      ++d->attempts;
      since_ms[i] = now;
      /* Stop enters INIT+CCE. Never restart with an outstanding command. */
      if ((h->State != HAL_FDCAN_STATE_READY && HAL_FDCAN_Stop(h) != HAL_OK) ||
          h->Instance->TXBRP != 0U ||
          HAL_FDCAN_ActivateNotification(h, i == 1U ? HIP_EVENTS : WHEEL_EVENTS, 0) != HAL_OK ||
          HAL_FDCAN_Start(h) != HAL_OK)
      {
        ++d->failed_attempts;
        continue;
      }
      handled_edges[i] = edge;
      pending[i] = 0;
      d->phase = 2U;
    }
    else if (!init && !(psr & FDCAN_PSR_BO) && edge == handled_edges[i] && !pending[i])
    {
      ++d->restarts;
      d->last_restart_ms = now;
      d->phase = 0;
      restarted |= 1U << (i - 1U);
    }
    else if (now - since_ms[i] >= 500U)
    {
      ++d->failed_attempts;
      d->phase = 1U;
      since_ms[i] = now;
    }
  }
  return restarted;
}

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

  if (HAL_FDCAN_ActivateNotification(&hfdcan2, HIP_EVENTS, 0) != HAL_OK)
    pending[1] |= FAULT_INIT;

  if (HAL_FDCAN_Start(&hfdcan2) != HAL_OK)
    pending[1] |= FAULT_INIT;

  FDCAN_FilterTypeDef FDCAN3_FilterConfig;
  FDCAN3_FilterConfig.IdType = FDCAN_STANDARD_ID;
  FDCAN3_FilterConfig.FilterIndex = 0;
  FDCAN3_FilterConfig.FilterType = FDCAN_FILTER_MASK;
  FDCAN3_FilterConfig.FilterConfig = FDCAN_FILTER_TO_RXFIFO1;
  FDCAN3_FilterConfig.FilterID1 = 0x00000000;
  FDCAN3_FilterConfig.FilterID2 = 0x00000000;

  HAL_FDCAN_ConfigFilter(&hfdcan3, &FDCAN3_FilterConfig);

  HAL_FDCAN_ConfigGlobalFilter(&hfdcan3, FDCAN_REJECT, FDCAN_REJECT, FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE);

  if (HAL_FDCAN_ActivateNotification(&hfdcan3, WHEEL_EVENTS, 0) != HAL_OK)
    pending[2] |= FAULT_INIT;

  /* FDCAN3 runs Classic CAN at 1 Mbps for C620 wheels; TDC is FD-BRS only. */
  // HAL_FDCAN_EnableTxDelayCompensation(&hfdcan3); // ����FDCAN�ķ����ӳٲ���

  // HAL_FDCAN_ConfigTxDelayCompensation(&hfdcan3, 14, 14); // ���ò���ʱ�� ����2�Ͳ���3��ΪTimeSeg1��ֵ

  if (HAL_FDCAN_Start(&hfdcan3) != HAL_OK)
    pending[2] |= FAULT_INIT;
}

/**
 * @brief  Function to transmit the FDCAN message.
 * @param  *FDCAN_TxFrame :the structure that contains the Information of FDCAN
 * @retval None
 */
void USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame_TypeDef *FDCAN_TxFrame)
{
  FDCAN_HandleTypeDef *h = FDCAN_TxFrame->hcan;
  const unsigned i = h == &hfdcan2 ? 1U : h == &hfdcan3 ? 2U
                                                        : 0U;
  if (i && MotorCANBlocked(i))
    return;
  if (HAL_FDCAN_AddMessageToTxFifoQ(h, &FDCAN_TxFrame->Header, FDCAN_TxFrame->Data) != HAL_OK && i)
  {
    ++BSP_FDCAN_Diag[i].tx_failures;
    if (h->Instance->TXFQS & FDCAN_TXFQS_TFQF)
      ++BSP_FDCAN_Diag[i].tx_full;
    pending[i] |= FAULT_TX;
  }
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
  if (*Identifier == 0x211)
  {
    SupperCap_Info.Power = (int16_t)((int16_t)Data[2] << 8 | (int16_t)Data[3]) / 100.f;
    const uint32_t now = HAL_GetTick();
    bool fresh = true;
    for (unsigned i = 0; i < 2; ++i)
    {
      SupperCap_Info.current_raw[i] = Wheel_Motor[i].Data.Current;
      SupperCap_Info.wheel_rpm[i] = Wheel_Motor[i].Data.Velocity;
      fresh = fresh && Wheel_Motor[i].Data.Initlized &&
              now - Wheel_Motor[i].Data.LastFeedbackMs <= POWER_METER_MAX_AGE_MS;
    }
    SupperCap_Info.wheels_fresh = fresh;
    SupperCap_Info.received_ms = now;
    ++SupperCap_Info.sequence;
  }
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
  if (hfdcan == &hfdcan2 && (RxFifo0ITs & FDCAN_IT_RX_FIFO0_MESSAGE_LOST))
    ++BSP_FDCAN_Diag[1].fifo_lost;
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
      ++BSP_FDCAN_Diag[bus].rx_failures;
      break;
    }

    FDCAN_RxHeaderTypeDef *header = &FDCAN_RxFIFO0Frame.Header;
    BSP_FDCAN_RxStats[bus].last_identifier = header->Identifier;
    ++BSP_FDCAN_RxStats[bus].received_count;
    BSP_FDCAN_Diag[bus].last_rx_ms = HAL_GetTick();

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
  if (hfdcan == &hfdcan3 && (RxFifo1ITs & FDCAN_IT_RX_FIFO1_MESSAGE_LOST))
    ++BSP_FDCAN_Diag[2].fifo_lost;
  if (hfdcan != &hfdcan3 || (RxFifo1ITs & FDCAN_IT_RX_FIFO1_NEW_MESSAGE) == 0U)
  {
    return;
  }

  while (HAL_FDCAN_GetRxFifoFillLevel(hfdcan, FDCAN_RX_FIFO1) != 0U)
  {
    if (HAL_FDCAN_GetRxMessage(hfdcan, FDCAN_RX_FIFO1, &FDCAN_RxFIFO1Frame.Header,
                               FDCAN_RxFIFO1Frame.CAN_RX_Buffer) != HAL_OK)
    {
      ++BSP_FDCAN_Diag[2].rx_failures;
      break;
    }

    BSP_FDCAN_RxStats[2].last_identifier = FDCAN_RxFIFO1Frame.Header.Identifier;
    ++BSP_FDCAN_RxStats[2].received_count;
    BSP_FDCAN_Diag[2].last_rx_ms = HAL_GetTick();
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
