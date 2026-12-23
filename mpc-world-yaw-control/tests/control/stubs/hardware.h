#ifndef TEST_HARDWARE_H
#define TEST_HARDWARE_H
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include "robot_typedef.h"
typedef enum {HAL_OK,HAL_ERROR,HAL_BUSY,HAL_TIMEOUT} HAL_StatusTypeDef;
typedef struct {uint32_t SR,DR,CR3;} UART_Regs;
typedef struct {uint32_t CR,NDTR;} DMA_Regs;
typedef struct {UART_Regs *Instance;} UART_HandleTypeDef;
typedef struct {DMA_Regs *Instance;} DMA_HandleTypeDef;
typedef struct { uint32_t ESR; } CAN_Regs;
typedef struct { CAN_Regs *Instance; } CAN_HandleTypeDef;
#define CAN_ESR_BOFF 4U
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC,TransmitGlobalTime;} CAN_TxHeaderTypeDef;
typedef struct {uint32_t StdId,ExtId,IDE,RTR,DLC;} CAN_RxHeaderTypeDef;
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef *,uint32_t,CAN_RxHeaderTypeDef *,uint8_t *);
typedef struct {uint32_t FilterActivation,FilterMode,FilterScale,FilterIdHigh,FilterIdLow,FilterMaskIdHigh,FilterMaskIdLow,FilterBank,FilterFIFOAssignment,SlaveStartFilterBank;} CAN_FilterTypeDef;
extern UART_HandleTypeDef huart3;
extern DMA_HandleTypeDef hdma_usart3_rx;
extern CAN_HandleTypeDef hcan1,hcan2;
#define DMA_SxCR_EN 1U
#define DMA_SxCR_CT 2U
#define UART_FLAG_PE 1U
#define UART_FLAG_FE 2U
#define UART_FLAG_NE 4U
#define UART_FLAG_ORE 8U
#define UART_FLAG_IDLE 16U
#define UART_FLAG_RXNE 32U
#define __HAL_DMA_DISABLE(h) ((h)->Instance->CR &= ~DMA_SxCR_EN)
#define __HAL_DMA_ENABLE(h) ((h)->Instance->CR |= DMA_SxCR_EN)
#define __HAL_UART_CLEAR_PEFLAG(h) ((h)->Instance->SR=0U)
#define CAN_ID_EXT 4U
#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 1U
#define CAN_RX_FIFO0 0U
#define CAN_IT_RX_FIFO0_MSG_PENDING 2U
#define ENABLE 1U
uint32_t HAL_GetTick(void);
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *,CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *,uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *,CAN_TxHeaderTypeDef *,uint8_t *,uint32_t *);
#endif
