#ifndef BSP_CAN_H
#define BSP_CAN_H

#pragma once

#ifdef __cplusplus
extern "C" 
{
    #include "can.h"
    #include "stm32f4xx_hal.h"
    #include "cmsis_os.h"
    #include "BSP_CanFrame.h"

    // 由 1 ms 定时器中断调用，每条已初始化的 CAN 总线每轮只通知一次。
    void can_global_scheduler_tick_isr(void);
}
#endif

#include "main.h"
#include "BSP_Rtos.h"
#include <cstring>
#include "Motor_Base.h"

struct CanDiagSnapshot
{
    // 快照次数及 HAL 累计错误位
    uint32_t snapshot_count = 0;
    uint32_t last_hal_error = 0;
    uint32_t error_status_cb_count = 0; // bxCAN 的 HAL_CAN_ErrorCallback 次数
    uint32_t rx_fifo0_cb_count = 0;
    uint32_t bus_off_count = 0;         // 回调中检测到 ESR.BOFF 的次数
    uint32_t rx_queue_drop_count = 0;   // 接收帧未能放入软件队列的次数
    uint32_t tx_submit_count = 0;       // 成功提交到硬件邮箱的帧数，不代表收到 ACK
    uint32_t tx_failed_count = 0;       // sendFrame 返回失败的次数
    uint32_t tx_mailbox_timeout_count = 0; // 等待发送邮箱超时的次数
    uint32_t tx_batch_drop_count = 0;   // 本轮发送失败后舍弃的剩余帧数
    uint32_t last_tx_status = HAL_OK;
    uint32_t tx_complete_count = 0;     // 正常模式下发送成功的完成回调次数

    // 接收链路：硬件 FIFO -> 软件队列 -> 电机匹配。
    uint32_t rx_frame_count = 0;        // 从硬件 FIFO 成功读出的帧数，含后续被丢弃的帧
    uint32_t rx_queue_push_count = 0;   // 成功进入软件队列的帧数
    uint32_t rx_task_frame_count = 0;   // 接收任务成功取出的帧数
    uint32_t rx_matched_frame_count = 0; // 至少匹配一个电机并调用反馈解析的帧数
    uint32_t rx_unmatched_frame_count = 0;
    uint32_t rx_read_error_count = 0;
    uint32_t rx_remote_drop_count = 0;
    uint32_t rx_invalid_dlc_count = 0;
    uint32_t last_rx_rtr = 0;
    CanFrame last_rx_frame = {};       // 匹配前记录，可直接观察真实 Master_ID 和数据
    CanFrame last_unmatched_frame = {};

    // 原始寄存器
    uint32_t mcr  = 0;
    uint32_t msr  = 0;
    uint32_t tsr  = 0;
    uint32_t rf0r = 0;
    uint32_t rf1r = 0;
    uint32_t ier  = 0;
    uint32_t esr  = 0;
    uint32_t btr  = 0;

    // ESR 错误字段
    uint32_t lec = 0;  // 最近一次错误码
    uint32_t rec = 0;  // 接收错误计数
    uint32_t tec = 0;  // 发送错误计数低 8 位

    // 错误状态：0 或 1
    uint32_t error_warning = 0;
    uint32_t error_passive = 0;
    uint32_t bus_off       = 0;

    // 接收 FIFO 状态
    uint32_t rx_fifo0_pending = 0;  // 待处理报文数：0～3
    uint32_t rx_fifo1_pending = 0;

    uint32_t rx_fifo0_full    = 0;
    uint32_t rx_fifo1_full    = 0;
    uint32_t rx_fifo0_overrun = 0;
    uint32_t rx_fifo1_overrun = 0;

    // 位时序：解码后的实际值
    uint32_t prescaler = 0;
    uint32_t bs1       = 0;
    uint32_t bs2       = 0;
    uint32_t sjw       = 0;
	
    // 时钟与位速率
    uint32_t can_clk_hz = 0;  // APB1 时钟，Hz
    uint32_t bitrate    = 0;  // CAN 位速率，bit/s
	uint32_t last_error_status_its = 0; // 兼容字段；bxCAN 无此回调参数，固定记录 0
};
extern volatile CanDiagSnapshot g_can_diag[2];
class CANbus
{
private:
	friend void can_global_scheduler_tick_isr(void);
	CANbus(CAN_HandleTypeDef* hcan);
	~CANbus() = default;
	
	CANbus(const CANbus&) = delete;
	CANbus& operator =(const CANbus&) = delete;
public:
	// 获取软件实例；MX_CANx_Init() 后仍需显式调用 init() 启动硬件和任务。
	static CANbus* getInstance(CAN_HandleTypeDef* hcan);
	
	void setBusOffFlag(){bus_off_flag_ = true;}
	
	static constexpr size_t MAX_MOTORS  = 10; /*最大电机数量*/
	static constexpr std::size_t kMaxFrames = MAX_MOTORS * 2;

	void init();
	
	bool registerMotor(Motor_Base* m);
	
	// 仅在任务中调用；邮箱满时最多等待 2ms，true 表示已提交到邮箱。
	bool sendFrame(const CanFrame& cf);
	
	bool pushRxFromISR(const CanFrame& cf, BaseType_t* pxHigherPiorityTaskWoken);
	CAN_HandleTypeDef* getCANHandle() const{return hcan_;}
	
	SemaphoreHandle_t tx_mutex_; //发送互斥锁
	SemaphoreHandle_t schedSem_; //调度任务信号量
	
	

protected:
	CAN_HandleTypeDef* hcan_;
	
	void rxTaskbody();
	void schedulerTaskbody();


	// 默认匹配函数（子类或 motor 可 override motor.matchesFrame）
    static bool matchesFrameDefault(const CanFrame& cf, uint32_t targetId, bool isExt);
	Motor_Base * motorList_[MAX_MOTORS];// 电机列表
	

	RtosQueue<CanFrame> rxQueue_;
	
	class RxTask : public RtosTask{
	public:
		explicit RxTask(CANbus* parent);
	protected:
		virtual void run() override;
	private:
		CANbus* parent_;
	};
	
	
	 class SchedTask : public RtosTask {
    public:
        explicit SchedTask(CANbus* parent);
    protected:
       virtual void run() override;
    private:
        CANbus* parent_;
    };
	 
	
	RxTask rxTask_;
    SchedTask schedulerTask_;

    int HAL_CAN_Start_ERROR = 0; // 记录 HAL_FDCAN_Start 是否成功

    int HAL_CAN_ActivateNotification_ERROR = 0; // 记录 HAL_FDCAN_ActivateNotification 是否成功

    bool can_init_done_ = false; // 标记 init() 是否已成功调用

    volatile bool bus_off_flag_ = false; // Bus Off 标志位
};
	



#endif // BSP_CAN_H
