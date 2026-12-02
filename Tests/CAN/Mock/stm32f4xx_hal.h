#ifndef TEST_CAN_HAL_H
#define TEST_CAN_HAL_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif

typedef struct { uint32_t IER; } CAN_TypeDef;
extern CAN_TypeDef testCan1;
extern CAN_TypeDef testCan2;
#define CAN1 (&testCan1)
#define CAN2 (&testCan2)
typedef enum { HAL_OK, HAL_ERROR, HAL_BUSY, HAL_TIMEOUT } HAL_StatusTypeDef;
typedef enum { HAL_CAN_STATE_RESET, HAL_CAN_STATE_READY, HAL_CAN_STATE_LISTENING,
               HAL_CAN_STATE_ERROR } HAL_CAN_StateTypeDef;
typedef struct {
    CAN_TypeDef* Instance;
    HAL_CAN_StateTypeDef State;
    uint32_t ErrorCode;
} CAN_HandleTypeDef;
typedef struct {
    uint32_t StdId, ExtId, IDE, RTR, DLC, TransmitGlobalTime;
} CAN_TxHeaderTypeDef;
typedef struct { uint32_t StdId, ExtId, IDE, RTR, DLC; } CAN_RxHeaderTypeDef;
typedef struct {
    uint32_t FilterIdHigh, FilterIdLow, FilterMaskIdHigh, FilterMaskIdLow;
    uint32_t FilterFIFOAssignment, FilterBank, FilterMode, FilterScale;
    uint32_t FilterActivation, SlaveStartFilterBank;
} CAN_FilterTypeDef;
#define ENABLE 1u
#define DISABLE 0u
#define HAL_CAN_ERROR_NONE 0u
#define HAL_CAN_ERROR_RX_FOV0 0x200u
#define HAL_CAN_ERROR_BOF 0x4u
#define CAN_ID_STD 0u
#define CAN_ID_EXT 4u
#define CAN_RTR_DATA 0u
#define CAN_RTR_REMOTE 2u
#define CAN_RX_FIFO0 0u
#define CAN_RX_FIFO1 1u
#define CAN_FILTER_FIFO0 0u
#define CAN_FILTER_FIFO1 1u
#define CAN_FILTERMODE_IDMASK 0u
#define CAN_FILTERSCALE_32BIT 1u
// Match the STM32F4 HAL bit positions used by the production implementation.
#define CAN_IT_RX_FIFO0_MSG_PENDING 0x2u
#define CAN_IT_RX_FIFO0_OVERRUN 0x8u
#define CAN_IT_RX_FIFO1_MSG_PENDING 0x10u
#define CAN_IT_RX_FIFO1_OVERRUN 0x40u
#define CAN_IT_ERROR_WARNING 0x100u
#define CAN_IT_ERROR_PASSIVE 0x200u
#define CAN_IT_BUSOFF 0x400u
#define CAN_IT_LAST_ERROR_CODE 0x800u
#define CAN_IT_ERROR 0x8000u
#define __HAL_CAN_DISABLE_IT(h, bits) ((h)->Instance->IER &= ~(bits))

uint32_t __get_PRIMASK(void);
uint32_t __get_BASEPRI(void);
uint32_t __get_IPSR(void);
void __disable_irq(void);
void __set_PRIMASK(uint32_t mask);
HAL_CAN_StateTypeDef HAL_CAN_GetState(const CAN_HandleTypeDef* handle);
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef* handle);
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef*);
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef*, uint32_t);
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*);
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef*,
                                     const uint8_t*, uint32_t*);
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef*, uint32_t);
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef*, uint32_t,
                                     CAN_RxHeaderTypeDef*, uint8_t*);
void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef*);
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef*);
void HAL_CAN_ErrorCallback(CAN_HandleTypeDef*);
#ifdef __cplusplus
}
#endif
#endif
