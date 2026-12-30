/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : bsp_can.h
  * @brief          : The header file of bsp_can.c 
  * @author         : GrassFan Wang
  * @date           : 2025/01/22
  * @version        : v1.0
  ******************************************************************************
  * @attention      : Pay attention to extern the functions and structure
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef BSP_CAN_H
#define BSP_CAN_H

#ifdef __cplusplus
extern "C" {

#endif


/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx.h"

/**
 * @brief The structure that contains the Information of FDCAN Transmit.
 */
typedef struct
{
    FDCAN_HandleTypeDef* hcan;
    FDCAN_TxHeaderTypeDef Header;
    uint8_t Data[8];
    uint8_t CAN_TX_Buffer[64];
} FDCAN_TxFrame_TypeDef;

/**
 * @brief The structure that contains the Information of FDCAN Receive.
 */
typedef struct
{
    FDCAN_HandleTypeDef* hcan;
    FDCAN_RxHeaderTypeDef Header;
    uint8_t Data[8];
    uint8_t CAN_RX_Buffer[64];
} FDCAN_RxFrame_TypeDef;

typedef struct
{
    uint32_t received_count;
    uint32_t last_identifier;
} BSP_FDCAN_RxStats_TypeDef;

/* Array indices 0, 1 and 2 correspond to FDCAN1, FDCAN2 and FDCAN3. */
extern volatile BSP_FDCAN_RxStats_TypeDef BSP_FDCAN_RxStats[3];

/* Indices match BSP_FDCAN_RxStats. Last fault registers survive restart. */
typedef struct
{
    uint32_t bus_off_count, warning_edges, passive_edges, fifo_lost;
    uint32_t tx_failures, tx_full, rx_failures, silent_starts, last_rx_ms;
    uint32_t attempts, failed_attempts, restarts, last_restart_ms;
    uint32_t fault_ms, reason, psr, ecr, cccr, txfqs, txbrp, rxf, hal_error;
    uint32_t tec, rec, last_error_code;
    uint32_t phase; /* 0 running, 1 backoff, 2 waiting for controller */
} BSP_FDCAN_DiagType;
extern volatile BSP_FDCAN_DiagType BSP_FDCAN_Diag[3];
#define CAN_HIP_MASK  1U
#define CAN_WHEEL_MASK 2U
uint32_t BSP_FDCAN_Blocked(void);
uint32_t BSP_FDCAN_Service(void);
void BSP_FDCAN_SilentStart(uint32_t mask);
void BSP_FDCAN_CancelDrive(void);

/* Externs ------------------------------------------------------------------*/
extern FDCAN_TxFrame_TypeDef FDCAN1_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN2_TxFrame;
extern FDCAN_TxFrame_TypeDef FDCAN3_TxFrame;
extern void USER_FDCAN_AddMessageToTxFifoQ(FDCAN_TxFrame_TypeDef* FDCAN_TxFrame);
extern void BSP_FDCAN_Init(void);


#endif
