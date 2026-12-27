/**
 * @file Setup_ConfigInit.h
 * @brief 启动文件，包含所有控制器和电机的实例化声明
 */

#ifndef SETUP_CONFIGINIT_H
#define SETUP_CONFIGINIT_H

#ifdef __cplusplus
#pragma once

extern "C" {
    #include "stm32f4xx_hal.h"
    #include "cmsis_os.h"
    #include "FreeRTOS.h"
    #include "task.h"
    #include "queue.h"
    #include "semphr.h"
    #include "usart.h"
    void ALL_Setup_ConfigInit(void);
}

#ifdef __cplusplus

#include "BSP_TimeStamp.h"
#include "BSP_CAN.h"
#include "Motor_DM.h"
#include "Module_Elrs.h"

/*==============Controller===============*/

#include "TestDemo.h"







#endif // __cplusplus

#endif


#endif
