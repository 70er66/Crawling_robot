#include "BSP_CAN.h"

// If an application already defines these HAL callbacks, set this macro to 0
// for this file and forward those callbacks to CanBus::onRxPending/onError.
#ifndef BSP_CAN_DEFINE_HAL_CALLBACKS
#define BSP_CAN_DEFINE_HAL_CALLBACKS 1
#endif

#if BSP_CAN_DEFINE_HAL_CALLBACKS
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* handle)
{
    bsp::CanBus::onRxPending(handle, CAN_RX_FIFO0);
}

extern "C" void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef* handle)
{
    bsp::CanBus::onRxPending(handle, CAN_RX_FIFO1);
}

extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* handle)
{
    bsp::CanBus::onError(handle);
}
#endif
