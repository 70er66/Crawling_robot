# 爬行机器人 CAN 工作流程与函数索引

当前 Keil 目标使用 STM32F427 的 bxCAN。**控制任务写入电机目标，TIM8 每 1 ms 通知一次已启动的总线，CAN_Sched 负责打包和发送，CAN_Rx 负责解析反馈。** 这几个环节各自运行，靠电机对象、信号量和队列交换信息。

[上电与初始化](#boot) · [控制任务](#control) · [定时唤醒](#tick) · [调度与发送](#tx) · [接收反馈](#rx) · [故障恢复](#error) · [断点与变量](#debug)

```mermaid
flowchart TD
    A["DMMotorTestDemo::loop()"] --> H1["检查五台反馈，启动时按需请求使能"]
    H1 --> B["Manual() / Stop() → update()"]
    B --> C["setMIT() / setTargetRPM()"]
    C --> E["各电机最新目标、待打包使能请求"]
    C --> D["可选支撑电机测试，默认关闭"]
    D --> E
    T["TIM8 更新中断"] --> I["can_global_scheduler_tick_isr()"]
    I -->|"schedSem_ 二值信号量"| S["CAN_Sched<br/>schedulerTaskbody()"]
    E -.->|"到期时读取"| P["DM_Motor::update() → packCommand()"]
    S -->|"检查频率"| P
    P -->|"有帧"| F["sendFrame() → HAL_CAN_AddTxMessage()"]
    F --> CAN["CAN1 硬件"]
    CAN -->|"发送成功"| X["邮箱完成回调 → tx_complete_count"]
    CAN -->|"FIFO0 收到报文"| R["can_global_rx_isr()"]
    R -->|"rxQueue_ 帧队列"| Q["CAN_Rx<br/>rxTaskbody()"]
    Q --> M["receiveFeedback() → matchesFrame() → updateFeedback()"]
    M -.->|"更新状态、计数与时间"| H1
    M -.->|"更新 Error_num"| P
    CAN -->|"Bus-off"| H["HAL_CAN_ErrorCallback()"]
    H -->|"设置标志并唤醒"| S
```

图中实线表示调用或事件传递，虚线表示数据依赖。下文的函数链接指向当前源码。入口以 [Keil 工程文件](../MDK-ARM/Crawling_robot.uvprojx#L399) 选中的 [MDK-ARM/main.cpp](../MDK-ARM/main.cpp#L76) 为准。CAN 回调实现位于 [BSP_CAN.cpp](../MDK-ARM/Crawling_robot.uvprojx#L729)，同目录的 `BSP_CAN_Callbacks.cpp` 未加入这个目标。

<a id="boot"></a>
## 1　上电与初始化

### 1.1　进入 main() 之前

[Setup_ConfigInit.cpp](../User/Setup/Src/Setup_ConfigInit.cpp#L3) 定义了两个总线指针、五个电机对象和一个控制任务对象。C++ 全局对象初始化时依次完成以下工作。

| 步骤 | 调用关系 | 结果 |
|---|---|---|
| 获取总线 | [`CANbus::getInstance()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L623) → [`CANbus::CANbus()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L100) | 首次调用构造两个静态实例，按 `&hcan1`、`&hcan2` 返回对应地址并登记到 `g_can_bus_map[0/1]`。 |
| 分配同步资源 | [`xSemaphoreCreateMutex()`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L716)、[`xSemaphoreCreateBinary()`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L162) | `tx_mutex_` 用于互斥访问发送邮箱，`schedSem_` 用于唤醒发送任务。 |
| 建立接收队列 | [`RtosQueue::RtosQueue()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L304) → [`xQueueCreate()`](../Middlewares/Third_Party/FreeRTOS/Source/include/queue.h#L146) | 每条总线有独立的 `rxQueue_`，容量为 [20 个](../LIB/BSP_Driver/Inc/BSP_CAN.h#L109) [CanFrame](../LIB/BSP_Driver/Inc/BSP_CanFrame.h#L5)。 |
| 构造任务对象 | [`CANbus::RxTask::RxTask()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L415)、[`CANbus::SchedTask::SchedTask()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L418) → [`RtosTask::RtosTask()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L54) | 两个任务的周期参数均为 0，启动后进入各自的 `run()`。 |
| 绑定电机 | [`DM_Motor::DM_Motor()`](../LIB/Motor/Src/Motor_DM.cpp#L3) → [`Motor_Base::Motor_Base()`](../LIB/Motor/Inc/Motor_Base.h#L15) | 保存总线指针、控制 ID 和反馈 ID，稍后由 `registerMotor()` 加入总线列表。 |
| 构造控制任务 | [`DMMotorTestDemo::DMMotorTestDemo()`](../User/Control/Src/TestDemo.cpp#L3) → `RtosTask("DMMotorTestDemo", 1)` | 周期为 1 个 FreeRTOS Tick。此时尚未开始循环。 |

### 1.2　main() 中的启动顺序

| 顺序 | 函数与源码 | 工作 |
|---|---|---|
| 1 | [`main()`](../MDK-ARM/main.cpp#L76) → [`HAL_Init()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c#L157) → [`HAL_InitTick()`](../Core/Src/stm32f4xx_hal_timebase_tim.c#L41) | [`HAL_TIM_Base_Init()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c#L266)、[`HAL_TIM_Base_Start_IT()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c#L459) 启动 TIM8 时基。 |
| 2 | [`SystemClock_Config()`](../MDK-ARM/main.cpp#L132) → [`HAL_RCC_ClockConfig()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c#L591) | 配置系统时钟，按新时钟重新调用 `HAL_InitTick()`。 |
| 3 | [`MX_GPIO_Init()`](../Core/Src/gpio.c#L42) → [`MX_CAN1_Init()`](../Core/Src/can.c#L31) → [`MX_CAN2_Init()`](../Core/Src/can.c#L63) → [`MX_TIM4_Init()`](../Core/Src/tim.c#L30) | 两路 CAN 分别调用 [`HAL_CAN_Init()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L275) → [`HAL_CAN_MspInit()`](../Core/Src/can.c#L97)，打开外设时钟，调用 `HAL_GPIO_Init()`、`HAL_NVIC_SetPriority()` 和 `HAL_NVIC_EnableIRQ()`。 |
| 4 | [`osKernelInitialize()`](../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c#L198) → [`MX_FREERTOS_Init()`](../Core/Src/freertos.c#L72) | 初始化内核，`osThreadNew()` 创建默认任务。 |
| 5 | [`ALL_Setup_ConfigInit()`](../User/Setup/Src/Setup_ConfigInit.cpp#L26) | 依次初始化时间戳、CAN、电机和控制任务，详见下表。 |
| 6 | [`osKernelStart()`](../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c#L265) → [`vTaskStartScheduler()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L1975) | FreeRTOS 开始调度，控制、发送和接收任务从 [`RtosTask::taskEntry()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L176) 进入各自的执行路径。 |

两路硬件都配置为正常模式，标称位速率为 [45 MHz](../Crawling_robot.ioc#L134) ÷ [3 × (1 + 12 + 2)](../Core/Src/can.c#L42) = **1 Mbit/s**。CAN1 的 RX/TX 为 PD0/PD1，CAN2 为 PB5/PB6。当前 [CAN_Motor_Init()](../User/Setup/Src/Setup_ConfigInit.cpp#L14) 只调用 `CAN1_Bus->init()`，因此 **CAN2 已配置外设，收发任务尚未启动**。

### 1.3　ALL_Setup_ConfigInit() 内部

| 顺序 | 函数 | 作用 |
|---|---|---|
| 1 | [`TimeStamp::getInstance()`](../LIB/BSP_Driver/Src/BSP_TimeStamp.cpp#L14) → [`TimeStamp::init(&htim4)`](../LIB/BSP_Driver/Src/BSP_TimeStamp.cpp#L21) | 启动 TIM4 时间戳。 |
| 2 | [`CAN_Motor_Init()`](../User/Setup/Src/Setup_ConfigInit.cpp#L14) → 5 次 [`CANbus::registerMotor()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L208) | 用 [`Motor_Base::bus()`](../LIB/Motor/Inc/Motor_Base.h#L80) 检查归属，去重后写入 `motorList_`。每条总线最多 10 台电机。 |
| 3 | [`CANbus::init()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L128) → [`RtosQueue::raw()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L357) → [`HAL_CAN_ConfigFilter()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L840) | 检查总线句柄、互斥锁、信号量和队列，配置全零掩码，将报文导入 FIFO0。CAN1 用滤波器组 0，CAN2 初始化时用组 14。 |
| 4 | [`register_can_bus_for_isr()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L86) → [`CANbus::getCANHandle()`](../LIB/BSP_Driver/Inc/BSP_CAN.h#L120)，随后 [`HAL_CAN_Start()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1036) | 确保中断能按硬件句柄找到总线，再启动 CAN。 |
| 5 | `rxTask_.start()`、`schedulerTask_.start()` → [`RtosTask::start()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L72) → [`xTaskCreate()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L733) | 创建 `CAN_Rx` 和 `CAN_Sched`，优先级分别为 3 和 4，栈深度各 512 字。 |
| 6 | [`HAL_CAN_ActivateNotification()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1663) → [`can_diag_capture()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L31) | 开启 [FIFO0、发送邮箱和错误通知](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L26)，保存诊断快照，最后置 `can_init_done_ = true`。 |
| 7 | [`DMMotorTestDemo::registerMotors()`](../User/Control/Inc/TestDemo.h#L47) → [`DMMotorTestDemo::init()`](../User/Control/Inc/TestDemo.h#L37) | 把五个电机指针交给控制任务。用 [`RtosTask::handle()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L87) 检查重复启动，再调用 `start(osPriorityAboveNormal, 256)`。 |

`registerMotor()` 决定总线收发时遍历哪些电机。`registerMotors()` 决定测试任务能修改哪些电机。两处使用同一批对象。

<a id="control"></a>
## 2　控制任务如何修改五台电机

[周期任务入口](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L176) 首次调用 [`ensureDWTReady()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L248)，循环执行 [`DMMotorTestDemo::loop()`](../User/Control/Src/TestDemo.cpp#L26)，用 [`cyclesToUs()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L260) 统计耗时，再用 [`vTaskDelayUntil()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L1257) 等待下一周期。当前周期为 [1 Tick，即 1 ms](../Core/Inc/FreeRTOSConfig.h#L68)。

**启动时能单独观察任意一台电机，五台全部就绪后进入手动控制。** [控制任务](../User/Control/Src/TestDemo.cpp#L26)每 1 ms 检查各电机状态，然后通过 `update()` 写入五台目标。[CAN1 调度器](../User/Setup/Src/Setup_ConfigInit.cpp#L22)按每台 500 Hz 打包。五台共用 CAN1，每轮依次发送各自的帧。

| 电机及型号 | 工作模式 | 使能及控制 ID | 反馈 Master ID | 反馈首字节低四位 |
|---|---|---|---|---|
| 左爪 `ClawLeft_Motor` · J4310 | MIT | `0x001` | `0x001` | 1 |
| 右爪 `ClawRight_Motor` · J4310 | MIT | `0x002` | `0x002` | 2 |
| 左轮 `WheelLeft_Motor` · M3519 | 速度 | `0x203` | `0x003` | 3 |
| 右轮 `WheelRight_Motor` · M3519 | 速度 | `0x204` | `0x004` | 4 |
| 支撑 `Support_Motor` · J4340 | MIT | `0x005` | `0x005` | 5 |

1. [启动检查](../User/Control/Src/TestDemo.cpp#L87)首次及之后每隔 100 ms 向状态为 0 的电机请求使能。未收到反馈的电机初值也为 0。已使能电机保持通信，故障电机不会自动清错。
2. 驱动保留待发送的使能请求。连续刷新目标不会覆盖它，`packCommand()` 打包一次末字节为 `FC` 的帧后恢复控制模式。只有电机的实际回传能确认使能。双轮速度模式控制 ID 加 `0x200`，反馈 ID 不加偏移。
3. 五台都有 100 ms 内的有效反馈且状态均为 1 时，`testdemo.state_flag_.is_motor_enable` 为真。首次全部就绪后，`is_calibrate` 置位，进入手动模式。任一电机状态异常、反馈超时或遥控离线时，正常手动控制将轮速和 MIT 增益、前馈置零。这不等同于机械制动或保持支撑力。全部反馈和遥控恢复后可继续控制，运行中失能的电机不会自动重新使能。
4. [手动模式](../User/Control/Src/TestDemo.cpp#L118)使用右摇杆纵向控制前进，横向控制转向，左摇杆横向联动双爪。支撑角取旋钮相对进入手动控制时的正向偏移。轮速沿用原驱动换算，底盘解算输出再乘 `π/180`，实车速度需要单独校准。

[单机调试开关](../User/Control/Inc/TestDemo.h#L178) `test_num_` 默认为 `0xFF`。正常联动时保持该值。显式选 0 会反复写入支撑电机零点，选 1 会重复请求支撑使能，选 2 在五台就绪时覆盖支撑目标。

<a id="tick"></a>
## 3　TIM8 如何唤醒 CAN_Sched

| 顺序 | 执行位置 | 调用关系与条件 |
|---|---|---|
| 1 | TIM8 更新中断 | [`TIM8_UP_TIM13_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L239) → [`HAL_TIM_IRQHandler(&htim8)`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_tim.c#L3823) → [`HAL_TIM_PeriodElapsedCallback()`](../MDK-ARM/main.cpp#L192)。 |
| 2 | HAL 的 TIM8 分支 | 先调用 [`HAL_IncTick()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal.c#L312)，再进入 [`can_global_scheduler_tick_isr()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L434)。 |
| 3 | BSP 中断函数 | [`xTaskGetSchedulerState()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L3986) 必须返回 `taskSCHEDULER_RUNNING`。遍历 `g_can_bus_map`，跳过空指针、尚未完成 `init()` 的总线和空信号量。 |
| 4 | 给出信号量 | 每条符合条件的总线调用一次 [`xSemaphoreGiveFromISR()`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L624) → [`xQueueGiveFromISR()`](../Middlewares/Third_Party/FreeRTOS/Source/queue.c#L1112)。遍历完成后统一执行 [`portYIELD_FROM_ISR()`](../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/portmacro.h#L93)，按需请求任务切换。 |
| 5 | CAN_Sched 任务 | [`CANbus::SchedTask::run()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L427) 进入 [`CANbus::schedulerTaskbody()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L341)，调用 [`xSemaphoreTake(schedSem_, portMAX_DELAY)`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L289) 等待，取到后开始一轮调度。 |

**控制任务与 TIM8 没有固定的先后关系。** FreeRTOS 的 [SysTick_Handler()](../Middlewares/Third_Party/FreeRTOS/Source/CMSIS_RTOS_V2/cmsis_os2.c#L159) → [`xPortSysTickHandler()`](../Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F/port.c#L488) → [`xTaskIncrementTick()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L2707) 推进任务时钟。TIM8 独立产生 CAN 调度通知。控制任务若暂停，调度任务仍可能使用最近保存的指令。

- `schedSem_` 是二值信号量。五台电机共用 CAN1，每轮只给 CAN1 释放一次信号量。上一轮的信号未被取走时，新通知不会累加成多次待发送任务。
- [TIM4_IRQHandler()](../Core/Src/stm32f4xx_it.c#L225) 也进入 HAL 定时器回调，但 TIM4 分支只调用 [`TimeStamp::overflowCallback()`](../LIB/BSP_Driver/Src/BSP_TimeStamp.cpp#L32)。若调用 [`HAL_SuspendTick()`](../Core/Src/stm32f4xx_hal_timebase_tim.c#L111)，TIM8 更新中断和定时通知同时暂停，[`HAL_ResumeTick()`](../Core/Src/stm32f4xx_hal_timebase_tim.c#L123) 恢复它们。
- [TIM8 中断优先级为 15](../Core/Inc/stm32f4xx_hal_conf.h#L151)，[CAN 中断优先级为 5](../Core/Src/can.c#L125)，工程的 [FreeRTOS 中断调用阈值为 5](../Core/Inc/FreeRTOSConfig.h#L142)。

<a id="tx"></a>
## 4　从调度到发送完成

### 4.1　每台电机何时生成一帧

1. [取信号量](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L349)后先检查 `bus_off_flag_`。若置位，先走[恢复流程](#error)。
2. 调用 [`xTaskGetTickCount()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L2304)，算出距上次调度的 `elapsed_ticks`，遍历 `motorList_`。每台电机计算 `phase = 上次余数 + elapsed_ticks × get_controlFrequency()`。当 `phase >= configTICK_RATE_HZ`（当前为 1000）时，该电机到期。
3. [未到期](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L373)时保存余数，有新 Tick 则调用 [`increment_controlCnt()`](../LIB/Motor/Inc/Motor_Base.h#L113) 并跳过该电机。到期时保留 `phase % configTICK_RATE_HZ`，调用 [`reset_controlCnt()`](../LIB/Motor/Inc/Motor_Base.h#L112)。调度依据是 `phase`，[`get_controlCnt()`](../LIB/Motor/Inc/Motor_Base.h#L111) 可供观察。
4. [临界区内](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L388)依次执行 `taskENTER_CRITICAL()` → [`DM_Motor::update()`](../LIB/Motor/Src/Motor_DM.cpp#L279) → [`DM_Motor::packCommand()`](../LIB/Motor/Src/Motor_DM.cpp#L130) → `taskEXIT_CRITICAL()`。这里的 `DM_Motor::update()` 当前为空，实际编码在 `packCommand()` 中完成。
5. `packCommand()` 成功返回 1，将帧计入 `frames_to_send`。返回 0 时跳过该帧。遍历完电机后，再逐帧调用 [`CANbus::sendFrame()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L227)。

五台电机都通过 [`reset_controlFrequency(500)`](../User/Setup/Src/Setup_ConfigInit.cpp#L22) 把默认 1000 Hz 改为 500 Hz。若任务落后，每次遍历每台电机最多打包一帧，不补发积压的历史指令。

### 4.2　packCommand() 的分支

`control_mode_` 选择控制 ID 偏移，`dm_mode_` 选择载荷。常规控制要求 `Error_num == 0x01` 且目标参数为有限数值。旧程序只在首轮设置使能，1 ms 后的目标更新可能先于 2 ms 的 CAN 打包覆盖使能。此时普通控制帧又被状态检查拦下，只有支撑电机的默认置零分支持续发帧。当前驱动通过 [`selectControlMode()`](../LIB/Motor/Inc/Motor_DM.h#L107) 保留使能请求，默认关闭支撑测试。

| 设置函数 | 编码方式 | 本轮测试是否使用 |
|---|---|---|
| [`setMIT()`](../LIB/Motor/Src/Motor_DM.cpp#L80) | `DM_Id`，8 字节。[`float_to_uint()`](../LIB/Motor/Src/Motor_DM.cpp#L118) 先限幅，再将位置编码为 16 位，速度、Kp、Kd、前馈扭矩各编码为 12 位。 | 双爪、支撑 |
| [`setTargetTotalAngle()`](../LIB/Motor/Src/Motor_DM.cpp#L66) | `DM_Id + 0x100`，8 字节。参数顺序为速度、角度，载荷顺序为位置、速度，各 4 字节。 | 未调用 |
| [`setTargetRPM()`](../LIB/Motor/Src/Motor_DM.cpp#L74) | `DM_Id + 0x200`，4 字节速度。 | 双轮 |
| [`setFORCEPOS()`](../LIB/Motor/Src/Motor_DM.cpp#L90) | `DM_Id + 0x300`，4 字节位置、2 字节速度、2 字节电流。设置函数只处理 J4310、J4340。 | 未调用 |
| [`motorEnable()`](../LIB/Motor/Inc/Motor_DM.h#L85)、[`motorDisable()`](../LIB/Motor/Inc/Motor_DM.h#L86)、[`motorSetZero()`](../LIB/Motor/Inc/Motor_DM.h#L87)、[`motorClearErr()`](../LIB/Motor/Inc/Motor_DM.h#L88) | 特殊命令沿用最近的 `control_mode_` 偏移，无需通过 `Error_num == 0x01` 检查。前 7 字节均为 `FF`，末字节依次为 `FC`、`FD`、`FE`、`FB`。 | 五台启动使能，另有支撑单机调试分支 |

### 4.3　提交邮箱与发送完成

| 阶段 | 函数调用顺序 | 结果 |
|---|---|---|
| 校验、加锁 | [`CANbus::sendFrame()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L227) → `pdMS_TO_TICKS(2)` → [`xSemaphoreTake(tx_mutex_, wait_ticks)`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L289) | 检查初始化状态、DLC 和 ID 范围，等待发送互斥锁。用 `std::memcpy()` 复制载荷并填写报文头。 |
| 等待空邮箱 | [`xTaskGetTickCount()`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L2304) → [`HAL_CAN_GetState()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L2378) → [`HAL_CAN_GetTxMailboxesFreeLevel()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1401) | 仅在监听状态且没有 Bus-off 时尝试提交。3 个邮箱全满时调用 [`vTaskDelay(1)`](../Middlewares/Third_Party/FreeRTOS/Source/tasks.c#L1341)。等待邮箱的 2 Tick 超时从取得锁后另行计时。 |
| 提交帧 | [`HAL_CAN_AddTxMessage()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1252) → [`xSemaphoreGive(tx_mutex_)`](../Middlewares/Third_Party/FreeRTOS/Source/include/semphr.h#L447) | HAL 接受后 `tx_submit_count` 加一，随后释放互斥锁。返回 `true` 只能说明已提交到邮箱。 |
| 硬件发送成功 | [`CAN1_TX_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L169) → [`HAL_CAN_IRQHandler()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1727) → [`HAL_CAN_TxMailbox0CompleteCallback()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L545)、[`HAL_CAN_TxMailbox1CompleteCallback()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L550)、[`HAL_CAN_TxMailbox2CompleteCallback()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L555) 中的一个 | 按实际完成的邮箱进入 [`can_tx_complete_isr()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L538)，对应总线的 `tx_complete_count` 加一。电机状态还需通过接收路径确认。 |

若 `sendFrame()` 返回 `false`，[本轮发送循环](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L398) 会停止，把失败帧及其后尚未提交的帧计入 `tx_batch_drop_count`。下一轮重新读取电机对象并打包。当前 [自动重传已关闭](../Core/Src/can.c#L50)。

<a id="rx"></a>
## 5　从 FIFO0 到电机反馈

| 顺序 | 执行位置 | 调用关系与数据变化 |
|---|---|---|
| 1 | 接收中断 | [`CAN1_RX0_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L183) → [`HAL_CAN_IRQHandler()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1727) → [`HAL_CAN_RxFifo0MsgPendingCallback()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L606)。回调增加 `rx_fifo0_cb_count`，调用 `can_diag_capture()`。 |
| 2 | 接收中断 | [`can_global_rx_isr()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L458) → [`CANbus::getCANHandle()`](../LIB/BSP_Driver/Inc/BSP_CAN.h#L120)。在 `g_can_bus_map` 中找到本次中断所属的总线。 |
| 3 | 接收中断 | 循环调用 [`HAL_CAN_GetRxFifoFillLevel()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1610) 和 [`HAL_CAN_GetRxMessage()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1510)，读取 FIFO0。填入 `CanFrame` 的 ID、帧格式、DLC 和载荷，用 `std::memset()` 清零有效长度之外的字节。 |
| 4 | 接收中断 | [`can_diag_store_frame()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L16) 保存 `last_rx_frame`。远程帧、DLC 大于 8 的帧在入队前丢弃。读取出错则记录 `rx_read_error_count` 并退出本次循环。 |
| 5 | 中断交给任务 | [`CANbus::pushRxFromISR()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L299) → [`RtosQueue::sendFromISR()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L332) → [`xQueueSendFromISR()`](../Middlewares/Third_Party/FreeRTOS/Source/include/queue.h#L1216)。队列满时记录丢帧，处理完本轮后调用 `portYIELD_FROM_ISR()`。 |
| 6 | CAN_Rx 任务 | [`CANbus::RxTask::run()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L422) → [`CANbus::rxTaskbody()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L305) → [`RtosQueue::recv()`](../LIB/BSP_Driver/Inc/BSP_Rtos.h#L346) → [`xQueueReceive()`](../Middlewares/Third_Party/FreeRTOS/Source/queue.c#L1277)。无报文时以 `portMAX_DELAY` 阻塞。 |
| 7 | CAN_Rx 任务 | 遍历同总线电机，调用 [`receiveFeedback()`](../LIB/Motor/Inc/Motor_Base.h#L73)。只有 [`matchesFrame()`](../LIB/Motor/Inc/Motor_DM.h#L68) 匹配时才调用 [`updateFeedback()`](../LIB/Motor/Src/Motor_DM.cpp#L9)，更新该电机的 `last_feedback_tick_` 和 `feedback_count_`。 |
| 8 | 电机反馈解析 | `updateFeedback()` 再次校验匹配条件，提取状态、位置、速度、扭矩和两路温度，用 [`uint_to_float()`](../LIB/Motor/Src/Motor_DM.cpp#L108) 还原位置、速度和扭矩。解析结果保存在电机对象中。 |

**只接右爪时**，在 Keil Watch 展开 `testdemo.claw_r_motor_` 或 `ClawRight_Motor`。先看基类的 `feedback_count_` 是否递增，再看 `p_int`、`v_int`、`angle`、`speed` 和 `Error_num`。`claw_r_motor_param_` 保存控制目标，静止时反馈值也可能一直相同。

- `g_can_diag[0].rx_frame_count` 不增长时，先确认 CAN1 上有发给右爪的使能帧，以及电机的 Slave ID、控制模式和波特率。
- 若收到帧但右爪计数不增长，查看 `last_rx_frame` 和 `last_unmatched_frame`。右爪要求标准数据帧、ID 为 `0x002`、DLC 为 8，首字节低四位为 2。`0x02` 和 `0x12` 都会更新位置，只有后者报告已使能。实际 Master ID 若不同，应核对[构造参数](../User/Setup/Src/Setup_ConfigInit.cpp#L7)和电机配置。
- 五台一起接入时，逐台检查计数和状态。总线的 `rx_matched_frame_count` 汇总所有电机，不能证明五台都在应答。

<a id="error"></a>
## 6　错误处理与 Bus-off 恢复

1. **发现错误。** [`CAN1_SCE_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L211) → [`HAL_CAN_IRQHandler()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1727) → [`HAL_CAN_ErrorCallback()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L564)。其他 CAN 中断中检测到的错误也可能进入该回调。`can_diag_capture()` 读取 [`HAL_CAN_GetError()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L2413)、[`HAL_RCC_GetPCLK1Freq()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_rcc.c#L954) 和寄存器，保存错误与位时序信息。
2. **确认 Bus-off。** 检查当前 `ESR.BOFF` 位。置位时调用 [`CANbus::setBusOffFlag()`](../LIB/BSP_Driver/Inc/BSP_CAN.h#L107)，再用 `xSemaphoreGiveFromISR()` 提前唤醒故障总线的调度任务，最后执行 `portYIELD_FROM_ISR()`。其他错误只更新诊断。
3. **在任务中恢复。** `schedulerTaskbody()` 的[恢复分支](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L351) 依次执行 [`HAL_CAN_Stop()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1088) → [`HAL_CAN_Start()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1036) → [`HAL_CAN_ActivateNotification()`](../Drivers/STM32F4xx_HAL_Driver/Src/stm32f4xx_hal_can.c#L1663)。全部成功后清除 `bus_off_flag_` 并继续调度。若有一步失败，记录快照并保留标志，下一次唤醒时重试。
4. **区分初始化失败。** `CANbus::init()` 检查资源、配置滤波器、启动硬件、创建任务或开启通知失败时会进入 [`Error_Handler()`](../MDK-ARM/main.cpp#L214)。该函数调用 `__disable_irq()` 后停在循环中，无法继续周期调度。

### 已定义但当前未参与收发的入口

- [CAN1_RX1_IRQHandler()](../Core/Src/stm32f4xx_it.c#L197) 的 NVIC 已配置，但当前滤波器与通知都使用 FIFO0。接收任务调用电机自己的 `matchesFrame()`，未使用 [`CANbus::matchesFrameDefault()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L409)。
- CAN2 已有 [`CAN2_TX_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L253)、[`CAN2_RX0_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L267)、[`CAN2_RX1_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L281) 和 [`CAN2_SCE_IRQHandler()`](../Core/Src/stm32f4xx_it.c#L295)，都会转交 `HAL_CAN_IRQHandler(&hcan2)`。当前没有调用 `CAN2_Bus->init()`。
- [`HAL_CAN_MspDeInit()`](../Core/Src/can.c#L186) 是外设反初始化入口。当前 Bus-off 恢复沿用现有配置，只执行停止、启动和恢复通知。

<a id="debug"></a>
## 7　Keil 调试时从哪里看

[`can_diag_bus_index()`](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L7) 把 `&hcan1`、`&hcan2` 映射到 [g_can_diag](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L5) 的下标 0、1。下面的字段均在 [CanDiagSnapshot](../LIB/BSP_Driver/Inc/BSP_CAN.h#L24) 中。当前主要观察 `g_can_diag[0]`。计数器按总线汇总，要确认某一台电机，需结合帧 ID 和电机对象判断。

| 想确认的问题 | 建议观察位置 | 变量或判断依据 |
|---|---|---|
| TIM8 有没有通知 CAN1 | [释放信号量](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L449) → [取到信号量后](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L351) | `bus->can_init_done_`、`sem`、`elapsed_ticks`。先确认进入任务，再检查频率。 |
| 为什么有调度却没有控制帧 | [打包返回处](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L392) | `m`、`packed`、`frameCnt`、电机的 `dm_mode_`、`control_mode_`、`Error_num`。 |
| 有没有提交成功、发送成功 | [提交邮箱](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L272) → [完成回调](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L538) | 对比 `tx_submit_count`、`tx_complete_count`，同时看 `last_tx_status`、`tx_failed_count`、`tx_mailbox_timeout_count` 和 `tx_batch_drop_count`。 |
| 收到数据后卡在哪一步 | [FIFO0 回调](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L606) → [读取与入队](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L482) → [接收任务](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L305) | 依次观察 `rx_fifo0_cb_count`、`rx_frame_count`、`rx_queue_push_count`、`rx_task_frame_count`、`rx_matched_frame_count`。一次回调可读出多帧。 |
| 有反馈却找不到电机 | [帧匹配](../LIB/Motor/Inc/Motor_DM.h#L68) | `rx_unmatched_frame_count`、`last_unmatched_frame`、`last_rx_frame`。核对总线、标准帧、反馈 ID、DLC 和首字节低四位。 |
| 是否发生丢帧或总线故障 | [中断筛选](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L499) → [错误快照](../LIB/BSP_Driver/Src/BSP_CAN.cpp#L31) | `rx_remote_drop_count`、`rx_invalid_dlc_count`、`rx_queue_drop_count`、`bus_off_count`、`last_hal_error`、`esr`、`tec`、`rec`。 |

调试 1 ms 周期时，先观察计数器变化。断点会暂停 CPU，反复停在中断里会改变收发时序。

### 主机回归测试

在项目根目录用 PowerShell 编译并运行[五电机测试](../Tests/CAN/test_dm_motors.cpp)。测试只依赖 C++11 编译器，覆盖目标刷新、使能、分发、故障与超时。

```powershell
g++ -std=c++11 -O2 -ILIB/Motor/Inc -ILIB/APP/Inc -ILIB/BSP_Driver/Inc LIB/Motor/Src/Motor_DM.cpp LIB/APP/Src/APP_Math.cpp Tests/CAN/test_dm_motors.cpp -o "$env:TEMP/test_dm_motors.exe"
& "$env:TEMP/test_dm_motors.exe"
```
