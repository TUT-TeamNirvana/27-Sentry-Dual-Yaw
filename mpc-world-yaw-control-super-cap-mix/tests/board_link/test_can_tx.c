#include <assert.h>
#include <stdio.h>
#include "bsp_can.h"
#include "../../bsp/boards/bsp_can.c"

CAN_HandleTypeDef hcan1, hcan2;
static uint32_t now_ms, pending, pending_can1;
uint32_t HAL_GetTick(void) { return now_ms; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef *h, CAN_FilterTypeDef *f)
{ (void)h; (void)f; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef *h) { (void)h; return HAL_OK; }
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef *h, uint32_t n)
{ (void)h; (void)n; return HAL_OK; }
uint32_t HAL_CAN_IsTxMessagePending(CAN_HandleTypeDef *h, uint32_t m)
{ return (h == &hcan1 ? pending_can1 : pending) & m; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *h, uint32_t m)
{ if (h == &hcan1) pending_can1 &= ~m; else pending &= ~m; return HAL_OK; }
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(CAN_HandleTypeDef *h)
{
    const uint32_t p = h == &hcan1 ? pending_can1 : pending;
    return 3U - !!(p & 1U) - !!(p & 2U) - !!(p & 4U);
}
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *h, CAN_TxHeaderTypeDef *header,
                                      uint8_t *data, uint32_t *mailbox)
{
    (void)header; (void)data;
    uint32_t *p = h == &hcan1 ? &pending_can1 : &pending;
    for (unsigned i = 0; i < 3; ++i) {
        if (!(*p & (1U << i))) {
            *mailbox = 1U << i; *p |= *mailbox; return HAL_OK;
        }
    }
    return HAL_BUSY;
}

int main(void)
{
    CanCtrlData_s packet = {.hcan = &hcan2};
    now_ms = 100U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 110U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_BUSY);
    now_ms = 119U; CAN2_ServiceTx(); assert(pending == 7U);
    now_ms = 120U; CAN2_ServiceTx(); assert(pending == 6U && can2_tx_expired == 1U);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 130U; CAN2_ServiceTx(); assert(pending == 1U && can2_tx_expired == 3U);
    pending = 0U;
    now_ms = UINT32_MAX - 9U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 9U; CAN2_ServiceTx(); assert(pending == 1U);
    now_ms = 10U; CAN2_ServiceTx(); assert(pending == 0U);

    /* CAN1 soft reclaim at 5 ms so Pitch Ext frames are not starved by DJI retries. */
    packet.hcan = &hcan1;
    can1_tx_expired = 0U;
    now_ms = 200U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 204U;
    assert(CAN_SendTxMessage(&packet) == HAL_BUSY);
    now_ms = 205U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(pending_can1 == 1U && can1_tx_expired >= 3U);

    /* Hard service path still clears at 20 ms. */
    pending_can1 = 0U;
    can1_tx_expired = 0U;
    now_ms = 300U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 319U; CAN1_ServiceTx(); assert(pending_can1 == 7U && can1_tx_expired == 0U);
    now_ms = 320U; CAN1_ServiceTx(); assert(pending_can1 == 0U && can1_tx_expired == 3U);

    /* Unsigned wrap: age from UINT32_MAX-9 to 9 is 19 ms >= soft 5 ms. */
    pending_can1 = 0U;
    now_ms = UINT32_MAX - 9U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK);
    now_ms = 9U;
    assert(CAN_SendTxMessage(&packet) == HAL_OK && pending_can1 == 1U);

    puts("PASS CAN1/CAN2: mailbox budget, soft/hard expire, fresh replacement, clock wrap");
    return 0;
}
