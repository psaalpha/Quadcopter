# STM32 双 MCU 四轴飞控工程 · 第一阶段源码审查报告

归档日期为 2026-12-03。下文完整保留第一阶段审查答复，包括当时的候选实践、文档规划和验证边界。第二阶段采用 [CHAT_HANDOFF.md](CHAT_HANDOFF.md) 作为交接入口。第一项实践留待用户与 ChatGPT 复核本报告后决定。

已通过 GitHub 核对你的仓库。本次审查基线是 **`psaalpha/Quadcopter` 的默认分支 `freertos`，提交 `f8c56f4`**。两颗 MCU 都运行 FreeRTOS。主控的 500 Hz 角速度环和 100 Hz 姿态角环在同一个 `control` 任务内顺序执行，四路电机 PWM 配置为 50 Hz。[云端仓库](https://github.com/psaalpha/Quadcopter) · [本次审查的固定版本](https://github.com/psaalpha/Quadcopter/tree/f8c56f4e2b5bc0de68953e4486f68c1c70649398)

**建议优先解决主控喂狗判断的一个盲区。** 如果 TIM2 停止推进业务时间，而串口中断仍能唤醒 `control`，控制任务可以继续循环、刷新心跳并喂狗，此时 2 ms 的 IMU 工作却已停止发布。代码可以确认这条路径。板上是否发生过、发生后多久进入安全输出，目前没有实测证据。[控制任务与喂狗](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L102-L128) · [TIM2 时间来源](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L170-L179) · [串口中断唤醒](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/crsf.c#L183-L204)

## 1. 工程概况与审查边界

| 项目 | 核实结果 |
|---|---|
| Git 版本 | 云端 `HEAD → freertos`，完整提交 `f8c56f4e2b5bc0de68953e4486f68c1c70649398`，提交日期 2026-10-28。另有 `baremetal` 分支，头提交 `6c21e9c`。本报告未混用两个分支。 |
| 工作区状态 | 当前聊天目录没有源码。我用本机已有的 `freertos` 工作树读取源码，核实其 HEAD 与云端一致。审查前后 `git status` 均为 `## freertos...origin/freertos`，无已跟踪改动或未跟踪文件。 |
| 芯片和存储 | 两个 Keil 目标均为 **STM32F103C8、Cortex-M3**。工程按每颗 20 KiB RAM、62 KiB 应用 Flash 构建，末尾两个 1 KiB 页用于配置存储。[主控工程](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Project.uvprojx#L11-L19) · [从控工程](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/Project.uvprojx#L10-L18) · [存储布局](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/docs/BUILD.md#L17-L24) |
| 构建环境 | Keil µVision 工程指定 ARMCC 5.06 update 7 build 960、STM32F1xx DFP 2.4.1。GNU 构建脚本读取同一份工程清单并选择 GCC 的 Cortex-M3 移植层。两工程均定义 `USE_STDPERIPH_DRIVER` 和 `QUADCOPTER_FREERTOS`，实际依赖 CMSIS、SPL 和 FreeRTOS-Kernel V11.1.0，未发现 HAL 参与这两个固件目标。[主控宏](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Project.uvprojx#L339) · [从控宏](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/Project.uvprojx#L338) · [GNU 构建脚本](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/tools/build_gcc.py#L12-L40) · [内核版本](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Kernel/include/task.h#L56) |
| 目录职责 | `Master_MCU` 有 `Core / App / BSP / Drivers / Control`。`Slave_MCU` 有 `Core / App / BSP / Drivers`。跨板复用的 DMA、周期调度和协议在 `Shared`，芯片库、RTOS 和系统支撑在 `Platform`。[版本目录树](https://github.com/psaalpha/Quadcopter/tree/f8c56f4) |
| 既有规范 | 该提交未发现入库的 `AGENTS.md`。已有 `README.md`、`CHANGELOG.md`，以及 `docs/` 下的架构、构建、引脚、协议、安全和测试文档，另有 GitHub Actions 质量检查。本次未创建或覆盖文档。[现有文档](https://github.com/psaalpha/Quadcopter/tree/f8c56f4/docs) · [质量检查](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/.github/workflows/quality.yml) |
| 验证状态 | 此提交的 GitHub Actions 显示成功。仓库 10 月 28 日的记录列出 `freertos` 分支 Linux 主机测试 15/15、两个 GNU 固件链接成功，主控/从控 Flash 映像分别为 45,364 B、36,440 B。本次只做静态审查，未重新编译、运行测试、烧录或上板。不能从这些结果推导出 2 ms 截止期已经满足。[该提交的 CI](https://github.com/psaalpha/Quadcopter/actions/runs/40636483759) · [仓库验证记录](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/docs/TESTING.md#L3-L21) |

背景清单中有两处值得修正。主控 MPU6050 走**软件 I²C**，姿态估计使用横滚、俯仰卡尔曼滤波。从控 BMP390 走硬件 SPI1，CV-0850 通过 UART 提供光流与距离。源码可以确认距离字段的解析、有效性检查和过期处理，无法据此确认模块内部的测距原理。当前固件也未找到投入使用的硬件 I²C 业务链或 Modbus RTU 协议栈；双 MCU 链路使用自定义 53 字节帧和 CRC16-CCITT。[MPU6050 驱动](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Sensors/mpu6050.c#L10-L23) · [姿态估计](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Control/attitude_estimator.c#L88-L125) · [BMP390 总线](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/Drivers/Sensors/BMP390/bmp390.c#L11-L46) · [距离解析](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Protocol/cv0850.c#L46-L70) · [主从协议](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/docs/PROTOCOL.md#L7-L44)

## 2. 启动、任务和中断

**主控启动。** 复位入口调用 `SystemInit`，再进入 C 运行库和 `main`。主控 `main` 再配置 HSE/PLL、更新系统时钟、设置 NVIC 分组、初始化业务调度器。`flight_controller_init()` 加载参数，初始化安全状态、LED、IMU、滤波器、CRSF、从控链路和电机 PWM，并写安全输出。随后初始化蓝牙、IWDG，保存并清除 RCC 复位标志，静态创建三个队列和两个业务任务。**TIM2 在 `control_task` 已经运行后才启动**，避免定时通知先于消费者建立。[复位入口](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/STM32F1/CMSIS/startup_stm32f10x_md.s#L129-L136) · [主控 main](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L132-L145) · [flight_controller_init](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_controller.c#L74-L82) · [control_task](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L102-L109)

**从控启动。** `main` 先调用 `slave_app_init()`，初始化中断、调度器、BMP390 SPI、光流串口、主控链路、OSD、OLED、气压计、磁力计和板级外设；板级初始化包括舵机、ADC、蜂鸣器、外部输入和 IWDG。`slave_rtos_start()` 再创建显示邮箱及两个业务任务；`service_task` 开始执行后启动从控 TIM2。[从控 main](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/Core/main.c#L3-L7) · [slave_app_init](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L108-L125) · [slave_board_init](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/BSP/slave_board.c#L155-L164) · [slave_rtos_start](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L71-L83)

### 实际任务及优先级

FreeRTOS 使用抢占调度，关闭同优先级时间片，SysTick 配置为 **1 ms**。两颗 MCU 各自调度，表中任务优先级仅在同一颗 MCU 内比较。栈深度单位为 32 位栈字。[FreeRTOS 配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L11-L35)

| MCU | 任务名 / 入口 | 优先级 | 静态栈 | 唤醒和实际工作 |
|---|---|---:|---:|---|
| 主 | `control` / `control_task` | 5 | 1024 字 | 等 TIM2 或 I/O 位通知。IMU/角速度环每 2 ms 到期，RC 服务每 5 ms，角度环每 10 ms，遥测每 100 ms。还处理主从解析和参数命令。一次唤醒不保证完成了一次 IMU 采样。[任务体](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L102-L129) · [周期常量](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/BSP/board_config.h#L5-L11) |
| 主 | `bluetooth` / `background_task` | 2 | 640 字 | 每轮维护 TX、处理响应或遥测、收命令，再 `vTaskDelay(1 tick)`。这是相对延时轮询，执行间隔会受工作量和抢占影响。[任务体](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L79-L100) |
| 从 | `sensors` / `service_task` | 4 | 1024 字 | 等 TIM2 或 I/O 通知。处理光流、输入、ADC 和链路；传感器业务及发包每 50 ms 到期，显示快照每 200 ms 到期。[任务体](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L39-L64) · [业务入口](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L337-L359) · [周期常量](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/BSP/slave_board.h#L4-L5) |
| 从 | `display` / `display_task` | 1 | 640 字 | 零等待取最新快照，分步刷新 OSD/OLED，然后相对延时 1 tick。200 ms 是快照发布周期，显示任务在两次发布之间仍会推进刷新。[任务体](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L18-L37) · [显示步骤](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L332-L336) |
| 各一 | 内核 Idle | 0 | 配置 128 字 | 无业务任务就绪时运行。软件定时器关闭，没有 Timer Service 任务。当前也没有独立 LogTask 或健康监测任务。[内核配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L15-L35) |

**中断优先级。** 两板使用 `NVIC_PriorityGroup_4`，4 位抢占优先级。中断数值越小越紧急，允许调用 FreeRTOS `FromISR` API 的业务 IRQ 数值须 ≥5。实际 TIM2 为 **6**；主控 CRSF、从控链路的 USART/DMA 为 **7**，蓝牙 USART/DMA 为 **8**；从控光流 USART/DMA、上行 DMA 为 **7**，按键与控制线 EXTI 为 **8**。PendSV、SysTick 为最低有效优先级 **15**。已查业务 ISR 都在允许范围。蓝牙接收 ISR 只置驱动标志，由后台任务轮询；CRSF 等链路会调用 `xTaskNotifyFromISR(..., eSetBits, ...)` 并请求切换。[内核边界](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L48-L59) · [主控 TIM2](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/BSP/control_timers.c#L11-L22) · [蓝牙 IRQ](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L101-L118) · [从控 EXTI](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/BSP/board_inputs.c#L18-L38) · [FromISR 封装](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/rtos_support.c#L13-L25)

## 3. 架构与实际数据流

```mermaid
flowchart TB
  subgraph S["从 MCU · STM32F103C8"]
    SIn["CV-0850 UART/DMA、BMP390 SPI、QMC5883P、ADC、EXTI"] --> ST["sensors · 优先级 4"]
    STI["TIM2 周期发布 / I/O 通知"] --> ST
    ST -->|200 ms 完整快照，长度 1 覆盖| SD["display · 优先级 1 → OSD/OLED"]
    ST -->|50 ms 发布| SU["USART2 TX DMA · 53 字节传感器帧"]
  end
  subgraph M["主 MCU · STM32F103C8"]
    RC["CRSF → USART2 RX DMA"] --> CT["control · 优先级 5"]
    IMU["MPU6050 · 软件 I²C"] --> CT
    MT["TIM2 周期发布 / I/O 通知"] --> CT
    SL["USART3 RX DMA → 帧解析"] --> CT
    CT -->|姿态估计、串级 PID、安全门控| PWM["TIM4 四路 PWM · 50 Hz"]
    BT["bluetooth · 优先级 2"] -->|命令 FIFO，深度 4| CT
    CT -->|响应 FIFO 深度 4 / 遥测邮箱深度 1| BT
    BT --> UART["USART1 TX DMA → 调参端"]
  end
  SU -->|序号、源时间戳、状态位、CRC16| SL
  CT -->|PA0 / PA5 离散控制线| SIn
```

三处细节直接影响后续设计。

- **内外环共享同一执行上下文。** `flight_controller_step()` 在同一轮先执行到期的 RC 服务，再执行 IMU/角速度环，再执行角度环。两个环同轮到期时，这次角速度环使用此前发布的外环目标，新目标供后续内环使用。当前没有跨任务 PID 结构体竞争，也没有内环等待外环队列的问题。[flight_controller_step](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_controller.c#L216-L225)
- **通知传递“有事可做”，数据另有存储。** DMA 字节留在接收环，ISR 置标志，任务按批次读取。命令和响应使用 FIFO；响应队列没有空位时，控制侧暂不取命令。遥测和显示使用长度 1 的覆盖邮箱，消费者调用 `xQueueReceive`。两个邮箱各有一个消费者，当前没有引入 `Peek` 或 Mutex 的必要。[DMA 读取](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/dma_rx.c#L52-L103) · [命令与响应](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L85-L119) · [显示邮箱](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L18-L36)
- **两板之间有两种物理路径。** 从控通过 USART2 TX 向主控 USART3 RX 发传感器帧。主控向从控发送的舵机档位和校准请求走 GPIO/EXTI。帧内的 `timestamp_ms` 是从控组包时间，主控另记本地接收时间；单帧内各异步传感器并不共享同一个采样瞬间。[publish_packet](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L172-L204) · [refresh_slave](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_controller.c#L164-L179) · [接线定义](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/docs/PINOUT.md#L16-L26)

## 4. 重要发现与源码证据

| 分类 | 发现 | 源码证据与判断边界 |
|---|---|---|
| **必须修复** | **TIM2 停摆可以绕过主控健康检查。** `system_time_ms` 由 TIM2 推进，10 ms 停滞检查也在 TIM2 ISR。若 TIM2 单独失效、SysTick 和串口 IRQ 仍工作，串口可以反复唤醒 `control`。任务即使没有取到新的 IMU 周期，也会更新 `control_progress_ms`；两个心跳用同一个冻结的 `now` 算年龄，仍可能允许喂狗。从控服务与显示心跳也有同类时基依赖。 | 这是有明确前提的代码路径。正常遥控断链有单独的失联保护，不应将两者混为同一个故障。现有健康测试覆盖超时、边界和计数回绕，未覆盖“业务时钟冻结但 I/O 仍在唤醒”。[主控 control_task / TIM2_IRQHandler](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L102-L178) · [task_health_all_fresh](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Scheduling/task_health.c#L2-L7) · [从控 service_task](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L39-L57) · [现有测试](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/tests/host/test_task_health.c#L8-L15) |
| **必须修复** | **蓝牙 TX 接口接受的长度与超时不匹配。** 串口 38,400 baud、8N1，接口接受 128 B。128 B 满线发送约需 `128 × 10 / 38400 = 33.3 ms`，而后台超时门限是 20 ms。正常持续调度下，合法长包可能在 DMA 完成前被终止。 | 长度与时间预算的矛盾可由源码确认。当前遥测实际达到过多少字节、是否已经截断，需抓包。更改前应明确超时监测的是 DMA 完成还是最后一位发完。[波特率与格式](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L80-L87) · [缓冲长度](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L32-L39) · [bluetooth_serial_try_send / service_tx](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L395-L407) |
| **建议优化** | **主控保存 Flash 与 DMA 圈数记账之间存在盲区。** `flash_config_save()` 在整次日志页保存期间设置 PRIMASK。DMA 仍可接收，但一个 TC 标志只能表示至少一次回卷。CRSF 为 420,000 baud、512 B，按 8N1 满线约 **12.2 ms/圈**。如果屏蔽期间跨过多次未处理的 TC，软件无法恢复真实生产字节数。 | 保存只允许在停机、低油门条件下执行，降低了影响。关中断区间是否足以跨过多次 TC、当前流量下是否丢帧，属于硬件测量项。从控保存校准前已有暂停并恢复光流接收的处理，可作设计对照。[flash_config_save](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/STM32F1/System/flash_config.c#L27-L32) · [dma_rx_produced](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/dma_rx.c#L23-L49) · [CRSF 环大小](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/crsf.h#L20) · [保存条件](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_controller.c#L265-L272) · [从控校准保存](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L155-L169) |
| **建议优化** | **启动阶段存在未受应用看门狗覆盖的等待。** 主控 HSE 启动失败会反复重试，随后等待 PLL 就绪与时钟切换也没有最终退出条件；应用代码在这些步骤之后才初始化 PWM 和 IWDG。 | 等待顺序可以确认。实际板卡在复位到 PWM 初始化之间的引脚电平、ESC 行为，以及硬件选项字节是否已启用 IWDG，不能从这段 C 代码判断。[system_clock_configure](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L20-L63) · [main 初始化顺序](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L132-L137) |
| **建议优化** | **现有 DWT 最大值不能回答“IMU 服务晚了多久”。** `master_max_step_cycles` 从任务已唤醒后开始计时，覆盖控制、命令、遥测等整轮工作，也可能包含中断抢占。`periodic_tasks_advance()` 能统计到期事件积压，但不能直接给出每次释放至实际开始的延迟。 | 源码已能区分“积压”和“单轮耗时”，还缺少发布、任务开始、IMU 完成三个观察点。仅凭当前两个指标，无法确认 2 ms 截止期的余量。[control_task](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L107-L128) · [periodic_tasks_advance](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Scheduling/periodic_tasks.c#L13-L27) |
| **建议优化** | **HardFault 有安全动作，缺少故障现场。** 两板 `HardFault_Handler()` 进入 `rtos_fault_stop()`，关中断、调用板级安全输出、停止执行。主控记录了 RCC 复位标志，但这一链路没有保存异常栈中的 PC/LR、EXC_RETURN、MSP/PSP 或 SCB 故障寄存器。 | 发生 IWDG 复位后，复位标志有助于识别复位来源，无法据此还原最初出错的指令。后续诊断应保留现有安全动作的时序。[主控 HardFault_Handler](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/stm32f10x_it.c#L57-L63) · [从控 HardFault_Handler](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/Core/stm32f10x_it.c#L57-L63) · [rtos_fault_stop](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/rtos_support.c#L27-L40) |

## 5. 九项优化清单评估

| 项目 | 当前实现与取舍 | 分类 |
|---|---|---|
| **01 UART DMA** | 已有循环 DMA、HT/TC/IDLE、CNDTR、回卷计数、分批读取及复制后覆盖复检。CRSF 做长度、类型和 CRC8 检查，主从帧做 CRC16 与重新同步。CRSF 和光流有硬件错误恢复，蓝牙 RX 和主控从机 RX 的错误处理覆盖不同。优先验证 Flash 保存、错帧以及连续无 IDLE 输入下的行为，保留现有公共接收层。[公共接收层](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/dma_rx.c#L36-L103) · [CRSF 恢复](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/crsf.c#L156-L203) · [主从重新同步](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/slave_link.c#L185-L225) | **建议优化** |
| **02 调度与实时性** | TIM2 驱动业务周期，按已过去的毫秒数保留周期相位，积压合并并计数。IMU 积压可触发停机。后台的相对延时会影响轮询周期，但内外环没有这种累计漂移。RC 每次最多读 256 B，主从链路每次最多 64 B；与此同时，控制任务也承担 `snprintf`、命令处理和停机维护。先测分项耗时，再决定是否移动工作。[周期调度](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Scheduling/periodic_tasks.c#L13-L35) · [控制工作量](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L108-L127) | **建议优化**测量；**暂不采用**拆 PID 任务或统一切换 `DelayUntil` |
| **03 共享数据与通信** | 控制状态由 `control` 持有，显示取完整结构体副本，命令和响应有背压，遥测允许覆盖。适合保留当前所有权。后续若对数据新鲜度提出要求，应区分传感器采样时间、从控发布时刻和主控接收时刻；若要核算丢弃率，再给允许覆盖的通道加计数。[主控队列](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L113-L142) · [从控显示快照](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.h#L11-L18) | **暂不采用**通用 Mutex、PID 邮箱；**建议优化**需要追踪的新鲜度指标 |
| **04 性能测量** | 已有 CYCCNT、任务整轮最大耗时和栈高水位，Run Time Stats 关闭。先用 Keil Watch 取已有计数，再用 GPIO/逻辑分析仪量发布至开始、开始至完成的时间；可用 Registers/Disassembly 核对异常或热点现场。运行占用比例不能替代截止期测量。[DWT 时钟](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/millisecond_clock.c#L10-L30) · [统计配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L39-L45) | **建议优化**分段测量；Run Time Stats **暂不采用** |
| **05 日志** | 已有低优先级蓝牙任务、静态 TX DMA 缓冲、遥测限频和优先发送响应的策略；实时任务仍负责格式化。驱动含阻塞式调试函数，所查控制主路径使用的是 `try_send`。先处理 TX 时间预算并记录丢弃或错误，再看是否确需日志等级和独立 FIFO。[TX 缓冲复制](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L295-L316) · [后台发送](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L83-L99) | TX 超时 **必须修复**；独立 LogTask **暂不采用** |
| **06 IWDG 与健康监测** | 两板都有硬件 IWDG。主控任务新鲜度门限 100 ms，另有 TIM2 ISR 的 10 ms 进度检查；从控任务门限 250 ms。主控 IWDG 配置为 `/8, reload=499`，从控为 `/64, reload=625`。应分别验证关键工作进度、监测时间基准和硬件实际超时。RC 无有效数据应走失联策略，不应仅因此判任务失活。[主控 IWDG](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/BSP/watchdog.c#L4-L10) · [从控 IWDG](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/BSP/slave_board.c#L8-L35) | 健康判定盲区 **必须修复**；独立监测任务的必要性 **证据不足** |
| **07 失联与保护** | 已有启动锁定、解除武装、活动、失联、恢复锁定、传感器故障状态。只有通过类型、长度和 CRC 的 RC 通道帧才刷新链路；记录的是服务处理时刻。RC 超时为 300 ms，恢复后需重新满足拨杆和预检条件。从控数据过期门限 200 ms，作用于辅助控制。重连后的连续合格 RC 帧数或持续健康窗口未单独实现，是否需要新增应由恢复需求决定。[有效帧条件](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/crsf.c#L250-L281) · [失联状态机](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_safety.c#L17-L67) · [预检条件](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_controller.c#L96-L119) | **建议优化**端到端验证；新增恢复窗口 **证据不足** |
| **08 HardFault 与内存** | 已有 `configASSERT`、栈溢出检查模式 2、溢出钩子和栈高水位。任务、队列均静态分配，动态 FreeRTOS heap 已关闭，增加 malloc-failed hook 或最小历史剩余 heap 对当前内核路径收益很低。故障现场保留、最坏负载下的任务栈与 MSP 余量更值得做。[静态分配配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L24-L45) · [栈溢出钩子](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/rtos_support.c#L27-L40) | 故障现场 **建议优化**；引入动态 heap **暂不采用** |
| **09 功耗** | Tickless 和 Idle hook 均关闭。即使内核省去部分 SysTick，两板仍有业务 TIM2 唤醒；业务毫秒又使用 DWT 周期差计算。若试验 WFI，应同时验证睡眠期间的业务计时、超时判断、串口接收、唤醒延迟及实际电流。[内核配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L15-L33) · [业务毫秒计算](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/millisecond_clock.c#L19-L30) | **独立实验**，排在安全与实时性验证之后 |

## 6. 建议顺序与第一项实践

**第一项实践只解决一个问题：让主控能够识别“任务仍被唤醒，但关键周期工作已经停止”。** 建议从 `tests/host/test_task_health.c` 的现有边界用例出发，先定义判据。这样你可以亲自验证“任务执行过”“周期有进展”“传感器数据有效”三个概念分别由什么证据支持。[现有健康测试](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/tests/host/test_task_health.c#L5-L15)

| 场景 | 应观察到的行为 |
|---|---|
| 正常运行，IMU 周期持续完成 | 关键工作进度前进，允许喂狗。 |
| TIM2 业务时间冻结，I/O 仍唤醒任务 | 唤醒次数可增加，关键周期进度保持不变；在独立观测窗口内识别停滞，进入约定的安全处理，不能无限续喂。 |
| RC 断链，调度和 IMU 服务仍正常 | 进入既有失联锁定，保持最小输出，链路恢复后仍需人工解锁。正常通信故障本身不要求复位。 |
| IMU 周期按时执行，但读数连续失败 | 分别记录“服务已执行”和“样本无效”，验证现有传感器故障策略。避免把传感器断线误判成调度器停摆。 |

设计时，**监测经过多久的依据必须能在 TIM2 单独失效时继续前进**。可以先评估现有 SysTick 与业务进度序号能否覆盖这个故障模型，再决定是否需要新增任务。维护态、刚启动尚未产出首个样本、计数回绕也应有明确判据。第一轮的验收产物应是一组能够区分上述四种情况的测试，以及一张台架时序记录。

其后按以下顺序推进，每次单独验证。

1. **处理蓝牙长帧超时。** 这是边界清楚、可用串口抓包验收的独立缺陷，也能让后续遥测记录更可信。
2. **建立实时性和 DMA 基线。** 先测正常负载，再测通信高负载和停机保存参数。用数据决定是否调整临界区或搬移遥测格式化。
3. **补故障现场与启动诊断。** 将复位来源、异常 PC/LR 和栈余量对应起来，并核查从上电至应用安全输出建立的空窗。
4. **依据测量决定架构改动。** 当前证据没有支持拆分 PID、增加通用日志任务或替换 SPL 的工程收益。功耗保留为独立实验。

## 7. 必须留给硬件验证的事项

涉及电机输出、控制或故障保护的项目，均按你要求在**拆除螺旋桨的安全台架**进行。以下是待验证项目，没有填入任何实测值。

| 测试 | 测量方法与验收依据 |
|---|---|
| 控制周期与抖动 | 在周期发布、IMU 服务开始、服务结束处分别取时间点。记录发布间隔、唤醒延迟、执行时长和超期次数。覆盖正常运行、蓝牙收发和从控持续上报，报告观测时长、样本数及最大值。 |
| 失联至安全输出 | 同时抓取最后一帧有效 RC 和四路 PWM。从实际有效帧末尾量到安全脉宽出现，区分 300 ms 软件门限、处理相位和引脚响应。验证重连保持锁定。 |
| 500 Hz 控制与 50 Hz 输出 | 同时观察控制更新标记及 TIM4 波形。代码按 72 MHz 定时器时钟配置 `72 MHz / 144 / 10000 = 50 Hz`；正常更新走预装载，紧急最小输出另有直接写入路径，两种响应需分别测。[motor_pwm_init / motor_pwm_set_minimum_output](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/BSP/motor_pwm.c#L20-L78) |
| DMA 与 Flash 保存 | 停机条件下记录保存操作的中断屏蔽时间，同时采集串口、接收计数、CRC 错误和恢复后的首个有效帧。测试含 IDLE 的短帧、无 IDLE 连续流及跨环边界；保存后的新旧数据边界应可解释。 |
| 双板看门狗与启动 | 分开测普通断链、任务停滞和业务时钟停止。记录最后一次有效工作、安全输出时刻、复位时刻、复位原因，以及重启后首段输出。用逻辑分析仪观察启动段，可避免断点改变超时结果。 |
| 串口、内存与诊断 | 在 38,400 baud 下对短包和 128 B 包核对完整字节数、DMA 完成和超时计数。高负载运行后读取四个任务的栈高水位；任务高水位和 MSP 使用量分别记录。 |

## 8. ChatGPT 与 Codex 交接文档规划

| 待确认文档 | 建议保存的内容 |
|---|---|
| `AGENTS.md` | 项目级协作约束：分支纪律、一次一个问题、修改前的依据与验证方案、安全台架要求、证据等级。引用现有 `docs/SAFETY.md` 和 `docs/BUILD.md`。 |
| `PROJECT_CONTEXT.md` | 基线分支和提交、两板职责、任务/IRQ 表、时钟来源、数据所有者与两板物理链路。引脚和协议字段链接到现有文档，避免维护两份定义。 |
| `REFACTOR_PLAN.md` | 每个问题的证据、分类、优先级、影响范围、验收条件和状态。第一条记录 TIM2 停摆时的健康判断。 |
| `EXPERIMENTS.md` | 固件提交、硬件版本、接线、仪器、激励、观察点、原始记录与结论。让另一端对话能够区分“计划测量”和“已经测到”。 |
| `PROGRESS.md` | 按提交记录已接受的决策、实际改动、验证等级、遗留问题和下一步。作为两端交接入口。 |

**第一阶段只读审查已完成。** 业务源码、分支和工作区均未更改；未提交、推送或创建上述五份文档。下一阶段停在“主控健康判定的测试与设计”之前，等待你确认。
