#include "BSP_CAN.h"

static CANbus* g_can_bus_map[2] = {nullptr,nullptr};

volatile CanDiagSnapshot g_can_diag[2] = {};

static int can_diag_bus_index(CAN_HandleTypeDef* hcan)
{
	if (hcan == &hcan1)
        return 0;
    if (hcan == &hcan2)
        return 1;
    return -1;
}

static void can_diag_capture(CAN_HandleTypeDef* hcan, uint32_t errorStatusITs)
{
    int idx = can_diag_bus_index(hcan);
    if (idx < 0)
        return;

    volatile CanDiagSnapshot& s = g_can_diag[idx];
    s.snapshot_count++;
    s.last_error_status_its = errorStatusITs;
    s.last_hal_error = HAL_CAN_GetError(hcan);

    s.mcr  = hcan->Instance->MCR;   // 主控制寄存器
	s.msr  = hcan->Instance->MSR;   // 主状态寄存器
	s.tsr  = hcan->Instance->TSR;   // 发送状态寄存器
	s.rf0r = hcan->Instance->RF0R;  // 接收 FIFO0 状态
	s.rf1r = hcan->Instance->RF1R;  // 接收 FIFO1 状态
	s.ier  = hcan->Instance->IER;   // 中断使能
	s.esr  = hcan->Instance->ESR;   // 错误状态及计数
	s.btr  = hcan->Instance->BTR;   // 位时序及测试模式

	// 错误字段：均从保存的 ESR 中解析
	s.lec = (s.esr & CAN_ESR_LEC) >> CAN_ESR_LEC_Pos;
	s.rec = (s.esr & CAN_ESR_REC) >> CAN_ESR_REC_Pos;
	s.tec = (s.esr & CAN_ESR_TEC) >> CAN_ESR_TEC_Pos;

	// 错误状态，结果为 0 或 1
	s.error_warning = (s.esr & CAN_ESR_EWGF) != 0U;
	s.error_passive = (s.esr & CAN_ESR_EPVF) != 0U;
	s.bus_off       = (s.esr & CAN_ESR_BOFF) != 0U;

	// 接收 FIFO 状态
	s.rx_fifo0_pending = (s.rf0r & CAN_RF0R_FMP0)
					  >> CAN_RF0R_FMP0_Pos;
	s.rx_fifo1_pending = (s.rf1r & CAN_RF1R_FMP1)
					  >> CAN_RF1R_FMP1_Pos;

	s.rx_fifo0_full    = (s.rf0r & CAN_RF0R_FULL0) != 0U;
	s.rx_fifo1_full    = (s.rf1r & CAN_RF1R_FULL1) != 0U;
	s.rx_fifo0_overrun = (s.rf0r & CAN_RF0R_FOVR0) != 0U;
	s.rx_fifo1_overrun = (s.rf1r & CAN_RF1R_FOVR1) != 0U;

	// 位时序：寄存器保存的是“实际值减 1”
	s.prescaler = ((s.btr & CAN_BTR_BRP) >> CAN_BTR_BRP_Pos) + 1U;
	s.bs1       = ((s.btr & CAN_BTR_TS1) >> CAN_BTR_TS1_Pos) + 1U;
	s.bs2       = ((s.btr & CAN_BTR_TS2) >> CAN_BTR_TS2_Pos) + 1U;
	s.sjw       = ((s.btr & CAN_BTR_SJW) >> CAN_BTR_SJW_Pos) + 1U;

	// F4 bxCAN 时钟来自 APB1，不使用定时器的时钟倍频规则
	s.can_clk_hz = HAL_RCC_GetPCLK1Freq();

	// 当前配置对应的位速率，单位 bit/s
	s.bitrate = s.can_clk_hz
			  / (s.prescaler * (1U + s.bs1 + s.bs2));
}

void register_can_bus_for_isr(CANbus* bus)
{
	if(!bus)
		return;
	CAN_HandleTypeDef* h = bus->getCANHandle();
	if(h == &hcan1)
	{
		g_can_bus_map[0] = bus;
	}else if(h == &hcan2)
	{
		g_can_bus_map[1] = bus;
	}
}

CANbus::CANbus(CAN_HandleTypeDef* hcan)
    : tx_mutex_(xSemaphoreCreateMutex()),
      schedSem_(xSemaphoreCreateBinary()),
      hcan_(hcan),
      motorList_{},
      rxQueue_(kMaxFrames),
      rxTask_(this),
      schedulerTask_(this)
{
}

//CANbus* CANbus::getInstance(CAN_HandleTypeDef* hcan)
//{
//    if (hcan != &hcan1 && hcan != &hcan2)
//        return nullptr;

//    static CANbus instance1(&hcan1);
//    static CANbus instance2(&hcan2);

//    CANbus* inst = nullptr;
//    if (hcan == &hcan1)
//        inst = &instance1;
//    else if (hcan == &hcan2)
//        inst = &instance2;

//    return inst;
//}

void CANbus::init()
{
	if(can_init_done_)
		return;
	if (hcan_ != &hcan1 && hcan_ != &hcan2)
    {
        Error_Handler();
        return;
    }

    // 所有 ISR/任务使用的资源必须先于硬件通知准备好。
    if (tx_mutex_ == nullptr || schedSem_ == nullptr || rxQueue_.raw() == nullptr)
    {
        Error_Handler();
        return;
    }

	CAN_FilterTypeDef sFilterConfig = {0};
	sFilterConfig.SlaveStartFilterBank = 14;
    // CAN1/CAN2 共用 28 个滤波器组。
    // 这里统一约定：
    // CAN1：bank 0～13
    // CAN2：bank 14～27
    sFilterConfig.FilterBank = (hcan_ == &hcan1) ? 0U : 14U;
	sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    sFilterConfig.FilterActivation = ENABLE;
	
	// 掩码全部为 0：不检查 ID、IDE 和 RTR。
    // 一组滤波器即可接收所有标准帧、扩展帧，
    // 同时也接收数据帧和远程帧
	sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
	
	if (HAL_CAN_ConfigFilter(hcan_, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
        return;
    }
	
	// 先注册映射，保证开启中断后能够找到当前对象
	register_can_bus_for_isr(this);
	
	
	if (HAL_CAN_Start(hcan_) != HAL_OK)
    {
        HAL_CAN_Start_ERROR = 1;
        Error_Handler();
        return;
    }
	
	
	// 在开启接收通知前创建任务，保证任务句柄已有效。
    // 此时尚未启动 FreeRTOS 调度器。
	if (!rxTask_.start(tskIDLE_PRIORITY + 3, 512) ||
        !schedulerTask_.start(tskIDLE_PRIORITY + 4, 512))
    {
        (void)HAL_CAN_Stop(hcan_);
        Error_Handler();
        return;
    }
	// 激活 FIFO0 接收消息中断和 Bus-off 中断。
    // bxCAN 的 Bus-off 中断还需要同时打开总错误中断。
    const uint32_t notifications =
        CAN_IT_RX_FIFO0_MSG_PENDING |
        CAN_IT_BUSOFF |
        CAN_IT_ERROR;
	if (HAL_CAN_ActivateNotification(hcan_, notifications) != HAL_OK)
    {
        HAL_CAN_ActivateNotification_ERROR = 1;
        (void)HAL_CAN_Stop(hcan_);
        Error_Handler();
        return;
    }

    // 保存初始化后的诊断快照
    can_diag_capture(hcan_, 0U);

    can_init_done_ = true;
}

bool CANbus::registerMotor(Motor_Base* m)
{
	if(m == nullptr || m->bus() != this) return false;
	for(std::size_t i = 0;i<MAX_MOTORS;++i)
	{
		if(motorList_[i] == nullptr)
		{
			motorList_[i] = m;
			return true;
		}
	}
	return false;
}

volatile HAL_StatusTypeDef success;
volatile int add_before = 0;
volatile int add_after = 0;
bool CANbus::sendFrame(const CanFrame& cf)
{
	if (tx_mutex_ == nullptr)
		return false;
	if(xSemaphoreTake(tx_mutex_,pdMS_TO_TICKS(1))!=pdTRUE)
		return false;
	if(!hcan_)
	{
		xSemaphoreGive(tx_mutex_);
		return false;
	}
	
	CAN_TxHeaderTypeDef tx_header;
	
	alignas(4) uint8_t aligned_buf[8];
	std::memcpy(aligned_buf,cf.data,8);
	
	tx_header.IDE=cf.isextended ? CAN_ID_EXT : CAN_ID_STD;
	tx_header.StdId = cf.isextended ? 0U : cf.ID;
	tx_header.ExtId = cf.isextended ? cf.ID : 0U;
	tx_header.DLC=8;
	tx_header.RTR=CAN_RTR_DATA;
	tx_header.TransmitGlobalTime = DISABLE;
	uint32_t tx_mailbox = 0U;
	HAL_StatusTypeDef status = HAL_CAN_AddTxMessage(hcan_,&tx_header,aligned_buf,&tx_mailbox);
	xSemaphoreGive(tx_mutex_);
	return status == HAL_OK;
}

bool CANbus::pushRxFromISR(const CanFrame& cf, BaseType_t* pxHigherPriorityTaskWoken) 
{
    return rxQueue_.sendFromISR(cf, pxHigherPriorityTaskWoken);
}


void CANbus::rxTaskbody() 
{
    CanFrame cf;
    for (;;) 
    {
        if (rxQueue_.recv(cf, portMAX_DELAY)) 
        {

            for (std::size_t i = 0; i < MAX_MOTORS; ++i) 
            {
                Motor_Base* m = motorList_[i];

                if (m && m->bus() == this && m->matchesFrame(cf)) 
                   m->updateFeedback(cf);
            }           
         }
     }  
}

void CANbus::schedulerTaskbody()
{
	CanFrame frames_to_send[kMaxFrames];
	for(;;)
	{
		xSemaphoreTake(schedSem_, portMAX_DELAY);
		if(bus_off_flag_)
		{
			HAL_CAN_Stop(hcan_);
			HAL_CAN_Start(hcan_);
			HAL_CAN_ActivateNotification(hcan_,CAN_IT_RX_FIFO0_MSG_PENDING |CAN_IT_BUSOFF | CAN_IT_ERROR);
			bus_off_flag_ = false;
		}
		for (std::size_t i=0 ; i<MAX_MOTORS;++i)
		{
			Motor_Base* m = motorList_[i];
			if (m && (m->get_controlCnt() + 1u) >= static_cast<uint16_t>(1000/m->get_controlFrequency()))
			{
				m->update();
			}
		}
		std::size_t frameCnt = 0;
		for (std::size_t i = 0;i<MAX_MOTORS;++i)
		{
			Motor_Base* m=motorList_[i];
			if(!m)
			continue;
			bool m_send = false;
			if(m)
			{
				if(m->get_controlFrequency()!=1000)
				{
					uint16_t div = 1000/m->get_controlFrequency();
					if(m->get_controlCnt()+1u>=div)
						m_send = true;
					else
						m->increment_controlCnt();
				}
				else
				{
					m_send = true;
				}
			}
			if (m_send)
			{
				frameCnt += m->packCommand(&frames_to_send[frameCnt],(sizeof(frames_to_send)/sizeof(frames_to_send[0])) - frameCnt);
			}
			
			 if (frameCnt >= (sizeof(frames_to_send)/sizeof(frames_to_send[0]))) 
                break;
		}
		
	}
	
}

bool CANbus::matchesFrameDefault(const CanFrame& cf, uint32_t targetId, bool isExt) {
    return (cf.isextended == isExt) && (cf.ID == targetId);
}


// --- RxTask / SchedTask 构造函数 ---
CANbus::RxTask::RxTask(CANbus* parent) 
    : RtosTask("CAN_Rx", 0), parent_(parent) {}

CANbus::SchedTask::SchedTask(CANbus* parent) 
    : RtosTask("CAN_Sched", 0), parent_(parent) {}

// --- RxTask / SchedTask run ---
void CANbus::RxTask::run() 
{
    parent_->rxTaskbody();
}

void CANbus::SchedTask::run() 
{
    parent_->schedulerTaskbody();
}



/**
 * @brief 全局 CAN FIFO0 接收中断处理函数
 * @param hcan 触发中断的 CAN 句柄
 */
extern "C" void can_global_rx_isr(CAN_HandleTypeDef* hcan)
{
    if (hcan == nullptr)
        return;

    CANbus* target_bus = nullptr;
    for (int i = 0; i < 2; ++i)
    {
        if (g_can_bus_map[i] && g_can_bus_map[i]->getCANHandle() == hcan) 
        {
            target_bus = g_can_bus_map[i];
            break;
        }
    }

    if (!target_bus) 
        return;

    const int idx = can_diag_bus_index(hcan);
    CanFrame rx_frame = {};
    CAN_RxHeaderTypeDef rx_header = {};
    BaseType_t higher_priority_task_woken = pdFALSE;

    // 循环读取直到 FIFO 为空，防止高负载下数据积压
    while (HAL_CAN_GetRxFifoFillLevel(hcan, CAN_RX_FIFO0) > 0)
    {
        if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, rx_frame.data) == HAL_OK) 
        {
            // 当前 CanFrame 用于电机数据帧，不表示远程帧。
            if (rx_header.RTR != CAN_RTR_DATA || rx_header.DLC > 8U)
                continue;

			rx_frame.isextended = (rx_header.IDE == CAN_ID_EXT);
            rx_frame.ID = rx_frame.isextended? rx_header.ExtId:rx_header.StdId;
            rx_frame.DLC = static_cast<uint8_t>(rx_header.DLC);
            
            BaseType_t current_woken = pdFALSE;
            if (!target_bus->pushRxFromISR(rx_frame, &current_woken) && idx >= 0)
                g_can_diag[idx].rx_queue_drop_count++;
            
            if(current_woken == pdTRUE)
            {
                higher_priority_task_woken = pdTRUE;
            }
        }
        else
        {
            break; // 读取失败或 FIFO 空
        }
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}

/**
 * @brief 重写 bxCAN 错误回调：记录诊断，通知调度任务处理 Bus-off。
 * @note HAL_CAN_GetError() 返回累计错误位，当前 Bus-off 状态以 ESR.BOFF 为准。
 */
extern "C" void HAL_CAN_ErrorCallback(CAN_HandleTypeDef* hcan)
{
    if (hcan == nullptr)
        return;

    const int idx = can_diag_bus_index(hcan);
    const uint32_t esr = hcan->Instance->ESR;

    if (idx >= 0)
    {
        g_can_diag[idx].error_status_cb_count++;
        // bxCAN 没有 ErrorStatusITs；HAL 错误码由快照函数内部读取。
        can_diag_capture(hcan, 0U);
    }

    if ((esr & CAN_ESR_BOFF) != 0U)
    {
        if (idx >= 0)
            g_can_diag[idx].bus_off_count++;

        for (int i = 0; i < 2; ++i)
        {
            CANbus* bus = g_can_bus_map[i];
            if (bus != nullptr && bus->getCANHandle() == hcan)
            {
                bus->setBusOffFlag();

                BaseType_t higher_priority_task_woken = pdFALSE;
                if (bus->schedSem_ != nullptr)
                    xSemaphoreGiveFromISR(bus->schedSem_, &higher_priority_task_woken);

                portYIELD_FROM_ISR(higher_priority_task_woken);
                break;
            }
        }
    }
}

/**
 * @brief 重写 bxCAN FIFO0 消息待处理回调。
 * @note HAL_CAN_IRQHandler() 已判断消息待处理标志，回调没有额外 ITs 参数。
 */
extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef* hcan)
{
    if (hcan == nullptr)
        return;

    const int idx = can_diag_bus_index(hcan);
    if (idx >= 0)
    {
        g_can_diag[idx].rx_fifo0_cb_count++;
        can_diag_capture(hcan, 0U);
    }

    can_global_rx_isr(hcan);
}



CANbus* CANbus::getInstance(CAN_HandleTypeDef* hcan)
{

    static CANbus instance1(&hcan1);
    static CANbus instance2(&hcan2);


    
    CANbus* inst = nullptr;
    if(hcan == &hcan1) 
        inst = &instance1;
    else if(hcan == &hcan2) 
        inst = &instance2;
    else 
        return nullptr;

    if(inst)
    {
        if(hcan == &hcan1 && g_can_bus_map[0] != inst) 
        {
            g_can_bus_map[0] = inst;


        }
        if(hcan == &hcan2 && g_can_bus_map[1] != inst)
        {
            g_can_bus_map[1] = inst;


        }
    }

    return inst;
}


