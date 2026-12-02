/**
 * CAN 通信层接入示例；未加入 Keil 编译列表，不会自动启动总线或发送指令。
 *
 * 1. 将本文件加入工程，或将对应代码移入 User/Setup。
 * 2. 在 MX_CAN1_Init()/MX_CAN2_Init() 之后、任务调度启动之前，
 *    调用 CAN_Example_Init()，例如在 ALL_Setup_ConfigInit() 内调用。
 * 3. 在一个 FreeRTOS 任务中周期调用 CAN_Example_Process()。
 *    可在 StartDefaultTask() 的 osDelay(1) 之前调用；C 文件通过下述
 *    extern 声明接入：void CAN_Example_Process(void);
 * 4. 按实际节点协议构造 CanFrame，调用 CanBus::send()；示例不会自动发送。
 *
 * 当前 APB1 = 45 MHz，Prescaler = 16，BS1 = 1，BS2 = 1：
 * 波特率 = 45 MHz / [16 * (1 + 1 + 1)] = 937.5 kbit/s。
 * 若需 1 Mbit/s，可在 CubeMX 设置 Prescaler = 3，BS1 = 12 TQ，
 * BS2 = 2 TQ，SJW = 1 TQ（采样点约 86.7%）；需双方波特率一致。
 * 本库沿用 CubeMX 配置，不改波特率、AutoBusOff、AutoRetransmission。
 *
 * 中断链路已接入：CANx_RX0/RX1/SCE_IRQHandler -> HAL_CAN_IRQHandler
 * -> BSP_CAN_Callbacks.cpp -> CanBus 内部队列。
 * NVIC 配置和 IRQ 入口放在 CubeMX 文件的 USER CODE 区域；如以后在 CubeMX
 * 中开启自动生成同名 IRQ 入口，需移除本次手写入口，避免重复定义。
 * process() 才调用业务回调，可在回调里按 id 分发给后续协议模块。
 * 若已有自己的 HAL CAN 回调，禁用本库默认桥接并手动转发，避免重复定义。
 * USE_HAL_CAN_REGISTER_CALLBACKS=1 时，HAL 初始化后的默认弱回调仍会被
 * 本库桥接覆盖；不要再用 HAL_CAN_RegisterCallback 替换这三个回调。
 *
 * 滤波器：固定 CAN2SB = 14，CAN1 独占 bank 0..13，CAN2 独占 14..27。
 * 每次 start() 重设本路的全部 14 个 bank；不能与其他驱动共用本路滤波器。
 * 两路滤波寄存器共用 FINIT，建议在总线业务开始前依次启动两路。
 * 调用 start()/stop() 时需要中断开启，且不在 RTOS 临界区内；HAL 可能等待 tick。
 * 调用 stop()/析构之前，先停止其他任务对该对象的访问。
 * stop() 清空接收队列；HAL 超时后需先修复硬件状态并重新 MX_CANx_Init()。
 * 对象和 CAN 句柄生命周期覆盖整个收发阶段；不能在中断里析构。
 *
 * receive() 与 process() 二选一作为本路队列消费者；process() 没有回调
 * 时不消耗报文。32 帧缓存满时丢弃新帧，rxDropped 统计软件丢帧。
 * 硬件 FIFO overrun 通过 lastHalError 的 HAL_CAN_ERROR_RX_FOV0/FOV1 查看；
 * 它不等于丢帧数。halErrorEvents 是事件次数，lastHalError 是最近一次 HAL
 * 累积错误位快照。本库对 Bus-off 只上报，不执行软件重试；硬件恢复与
 * 自动重发行为由 CubeMX 的 AutoBusOff/AutoRetransmission 配置决定。
 * send() 返回 Ok 仅表示已放入硬件邮箱，不能代表对端已收到或执行；
 * Busy 表示三个邮箱全满，本库不缓存、不阻塞重试，调用方决定处理方式。
 * 中断只做搬运；发送采用短临界区，可由任务/普通 IRQ 调用，不用于 NMI。
 *
 * 本库面向 STM32F4 双 bxCAN，不支持 CAN FD；单路/不同 bank 数芯片需调整。
 * 上板先用内部 loopback 检查收发，再用正常模式和另一个节点验证 ACK。
 * 正常模式需外接 CAN 收发器，CAN_H/CAN_L 总线两端各接 120 欧姆终端。
 *
 * HAL 使用依据：
 * https://www.st.com/resource/en/user_manual/dm00105879-description-of-stm32f4-hal-and-lowlayer-drivers-stmicroelectronics.pdf
 */
#include "BSP_CAN.h"
#include "can.h"

namespace {

bsp::CanBus can1(hcan1);
bsp::CanBus can2(hcan2);

void onFrame(const bsp::CanFrame& frame, void* context)
{
    // 这里位于调用 process() 的任务上下文。按需改为协议分发/用户缓存。
    // frame 只在本次回调内有效，需要保留时复制整个帧。
    (void)frame;
    (void)context;
}

} // namespace

extern "C" void CAN_Example_Init(void)
{
    can1.setReceiveCallback(onFrame);
    can2.setReceiveCallback(onFrame);
    if (can1.start() != bsp::CanStatus::Ok || can2.start() != bsp::CanStatus::Ok) {
        Error_Handler();
    }

    // 若只需标准数据帧 ID 0x200..0x20F，
    // 用下列配置替换上面的 can1.start()：
    // bsp::CanFilter filter;
    // filter.id = 0x200;
    // filter.mask = 0x7F0;
    // can1.start(&filter, 1);
    // 精确匹配单个标准 ID 用 mask = 0x7FF；扩展 ID 用 0x1FFFFFFF。
}

extern "C" void CAN_Example_Process(void)
{
    can1.process(16);
    can2.process(16);
}

// 仅演示发送 API，不会被初始化或轮询函数调用。按实际协议自行调用。
bsp::CanStatus CAN_Example_Send(uint32_t id, const uint8_t* data, uint8_t length)
{
    if (length > 8 || (length != 0 && data == nullptr)) {
        return bsp::CanStatus::InvalidArgument;
    }
    bsp::CanFrame frame;
    frame.id = id;
    frame.dlc = length;
    for (uint8_t i = 0; i < length; ++i) { frame.data[i] = data[i]; }
    return can1.send(frame);
}
