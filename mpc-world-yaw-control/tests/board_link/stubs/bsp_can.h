#ifndef TEST_BSP_CAN_H
#define TEST_BSP_CAN_H
#define BSP_CAN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY } HAL_StatusTypeDef;
typedef struct { unsigned unused; } CAN_HandleTypeDef;
typedef struct {
    uint32_t IDE, RTR, DLC, StdId;
} CAN_TxHeaderTypeDef;
typedef struct {
    CAN_HandleTypeDef *hcan;
    CAN_TxHeaderTypeDef tx_header;
    uint8_t tx_data[8];
} CanCtrlData_s;
extern CAN_HandleTypeDef hcan2;
extern CAN_HandleTypeDef hcan1;
typedef struct {
    uint32_t SlaveStartFilterBank, FilterActivation, FilterMode, FilterScale;
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterBank, FilterFIFOAssignment;
} CAN_FilterTypeDef;
#define ENABLE 1U
#define CAN_FILTERMODE_IDMASK 0U
#define CAN_FILTERSCALE_32BIT 0U
#define CAN_RX_FIFO0 0U
#define CAN_IT_RX_FIFO0_MSG_PENDING 1U
#define CAN_ID_STD 0U
#define CAN_RTR_DATA 0U
uint32_t HAL_GetTick(void);
HAL_StatusTypeDef CAN_SendTxMessage(CanCtrlData_s *packet);
void CAN1_ServiceTx(void);
void CAN2_ServiceTx(void);
extern volatile uint32_t can1_tx_expired;
extern volatile uint32_t can2_tx_expired;
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *, CAN_FilterTypeDef *);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *, uint32_t);
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *, uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *, CAN_TxHeaderTypeDef *, uint8_t *, uint32_t *);
static inline uint32_t __get_PRIMASK(void) { return 0U; }
static inline void __disable_irq(void) {}
static inline void __set_PRIMASK(uint32_t mask) { (void)mask; }
#endif
