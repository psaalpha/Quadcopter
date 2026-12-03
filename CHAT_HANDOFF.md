# STM32 双 MCU 四轴飞控 · ChatGPT 与 Codex 工程交接

## 当前阶段 · Master CRSF 输入已实现，消费者待设计

2026-12-03，用户选定第一个业务主题。V2 从遥控输入做到任务私有的最新目标。**本版主控按输入台架固件使用。ControlTask 无法通过遥控解锁，舵机、校准、导航等开关仅记录为请求。** 后文的旧版 512 B 接收、5 ms 轮询、控制和解锁描述属于原分支。主控 IMU、角度环、遥测周期沿用基线，从控源码无改动。[源码提交及差异](https://github.com/psaalpha/Quadcopter/commit/94cf4bdd094c3ff209cbc8786309c6a61d143b2c)

### 接收与目标如何产生

1. 主控控制任务优先级 5，CRSF_Task 为 4，蓝牙为 2。静态 CRSF 栈 512 字（2048 B）。主控启动时复制已加载的 Mid、RAIM、PAIM 校准值，创建任务。该任务首次运行时才开放 USART2 与 DMA 中断，避免在内核启动前发送通知。[main.c](Master_MCU/Core/main.c) · [flight_controller.c](Master_MCU/App/flight_controller.c)
2. USART2 PA3 RX，420000 baud，8N1，DMA1_Channel6 Circular，128 B。IRQ 优先级 7。正常仅 USART IDLE 中断；另处理串口 ORE/FE/NE/PE 和 DMA TE。ISR 由 CNDTR 计算写位置与模 128 增量，独占 write_total、last_write_pos。每个非空批次记录长度、TIM2 业务毫秒和 DWT 周期计数，使用 vTaskNotifyGiveFromISR 和 portYIELD_FROM_ISR 通知任务。
3. ulTaskNotifyTake(pdFALSE, portMAX_DELAY) 每次消费一次计数。任务独占 read_total，依据无符号写读差与模 128 下标复制一个批次。复制前后均复查最新的 ISR 位置、尚未 IDLE 的 DMA 进度及错误状态。积压等于 128 B 可容纳，大于 128 B 才判覆盖。硬件错误或圈数歧义时 ISR 重启 DMA 并切换接收代次，任务观察新代次后自行复位读游标与解析器。覆盖会丢弃不确定批次并重置半帧。
4. 保留原 CRSF 状态机、CRC8 DVB-S2、16 × 11 bit 解包及 1000–2000 通道映射。通过完整长度、类型 0x16 和 CRC 检查后，才更新私有 latest_target。valid 表示曾收到有效帧，不能单凭此位判断链路仍健康。sequence 是本地有效帧计数，可无符号回绕。valid_frame_ms 取 CRC 字节所在批次的 IDLE ISR 时间。同一批内多帧共用时间戳，序号逐帧增加。
5. Roll/Pitch 单位为度，保留原量化、启动校准和限幅。Yaw 单位为 0.1°/s，范围 ±900；死区和航向积分属于后续消费逻辑。油门为 0–100%，CH5/6/7 为舵机、磁校准和导航请求，CH8 为关 0、开 1、中间 2。运行期修改校准值需保存并重启才能影响当前 CRSF 映射。接入消费者时应避免重复加角度偏移。

关键位置见 [crsf.c](Master_MCU/Drivers/Communication/crsf.c) 的 sample_progress（195）、USART2_IRQHandler（241）、unread_intact（270）、consume_span（289）、CRSF_Task（341）、update_target（373）。没有目标队列、邮箱、共享读取接口或控制侧通知。原分支的控制回归保留在非 FreeRTOS 主机路径。

### 128 B 的成立条件和台架验收

- 250 Hz、4 ms 是用户给定的 ELRS 预期。26 B 的通道帧按 8N1 占线约 0.619 ms，满线 128 B 约 3.048 ms。假定刚收到 26 B，另有 102 B 空间，若总线立即满速续传，约 2.43 ms 即用完余量。若每次只有 26 B，四帧积压为 104 B，第五帧使积压达到 130 B。链路统计等附加帧还会占用容量。
- 两次写位置采样间必须少于 128 B。HT/TC 中断关闭，只检查硬件粘滞标志与位置是否一致。两种标志同时出现时，无法排除额外整圈，保守丢弃。即使少于 128 B，单批超过 64 B 也可能因起点不同触发此行为。单批 ≤64 B 可避开跨两个边界。无 IDLE 连续流没有正常唤醒保障，标志也无法恢复丢失圈数。[STM32F1 参考手册 RM0008，DMA](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=278)
- 拆桨台架用逻辑分析仪记录 PA3 的帧、空隙与每次 IDLE 间的字节数。覆盖正常遥控、附加帧、重连、控制高负载、蓝牙调参和停机保存 Flash。后者会屏蔽中断，尤其需要对照原始波形。记录测试时长、有效帧数及错误后的首个有效目标。
- Watch 读取 max_idle_delta、max_backlog、rx_overruns、ambiguous_samples、uncertain_reads、hardware_errors、crsf_crc_error_count。前两项是已采样的增量与已发布的积压，无法代替线上的原始字节计数。
- max_service_delay_cycles 与 max_copy_delay_cycles 分别量取 IDLE ISR 入口到该批开始复制、完成复制复检的最大周期差。按实测核心频率换算，72 MHz 时除以 72 得到 µs。被丢弃的批次可能缺少完整计时。该指标不含 IRQ 进入前的等待，需同时检查线侧与 ISR 时序。确认最坏实测负载下未覆盖、无歧义丢弃，并测任务栈高水位。现阶段无法保证 128 B 足够。

### 进度与待决事项

| 项目 | 状态与证据 |
|---|---|
| 输入链路 | 编译通过。Arm GNU 15.2.Rel1 双板链接成功。主控 Flash 43,812 B、RAM 16,176 B，从控 Flash 36,440 B、RAM 10,904 B。主控 RAM 比基线增加 3,304 B，含任务栈和 IDLE 批次时间记录。 |
| 主机与静态验证 | Linux CTest 15/15。寄存器模型覆盖拆帧、多帧、积压、正常回卷、复制中覆盖、时间与计数回绕、错误恢复、映射和歧义丢弃。GNU 映像核对 USART2、DMA1_Channel6、TIM2 向量及私有目标符号，旧 RC 解锁入口未链接。[接收回归](tests/host/test_crsf_io.c) |
| Keil 与真实接收链路 | 待验证。主机模型不执行 RTOS 调度，无法证明 T8L 的 IDLE 分布、IRQ/任务最坏延迟或板上错误恢复。 |
| 目标消费者 | 待设计。传递机制、最新值与开关边沿保留、输入新鲜度、恢复和解锁判据、参数热更新均等用户确定。原审查的 TIM2 健康判断风险仍存在。 |

## 协作约定 · 按业务逻辑分步设计

2026-12-03，用户明确了 V2 中“模块”的含义。**一个模块就是一次想清楚的一段业务逻辑。** 用户逐步提出要求，和 ChatGPT、Codex 推敲各个场景。获得实施确认后，Codex 在现有工程里按普通 C 代码实现，再把相邻步骤连起来验证。

一个设计主题可以涉及多个现有函数，几个主题也可以落在同一个函数里。单独建文件、拆任务、封装接口或增加统一调用层，都需要具体工程理由和用户确认。

### 每次讨论怎样推进

1. 用户选一个问题，描述希望系统在什么条件下做什么。
2. 对照当前代码，写清正常、异常和恢复时的行为，以及这一步和前后步骤的关系。把已确认的规则与待讨论的问题分开记录。
3. 用户确认实施范围后，再选具体代码位置，给出差异、测试结果和待上板验证项。

例如，讨论遥控失联时，可以先只决定“哪些帧能刷新最后有效时间”，再讨论“多久算失联”和“恢复后何时允许解锁”。这些问题可以分次设计，沿用原有函数实现。这个例子仅说明讨论方式。后续主题和实施顺序由用户确定。

### 版本与决策记录

- 工作分支为 [freertos-v2](https://github.com/psaalpha/Quadcopter/tree/freertos-v2)，起点为 [d458668](https://github.com/psaalpha/Quadcopter/commit/d458668bfff661a07fa9307606ce826e58814bb4)。
- Codex 曾提前拆出主控运行入口。用户澄清设计意图后，V2 撤回了该拆分及相关工程清单变更。历史差异和当时的测试记录仍可查阅。[试拆提交](https://github.com/psaalpha/Quadcopter/commit/88b1e24d33635b32df9343485cb776d76e3f75b7) · [当时的交接记录](https://github.com/psaalpha/Quadcopter/blob/c66acd5ab8677b6a24b25a1725ea037b6fd30ae2/CHAT_HANDOFF.md)
- 在恢复提交 93e725e 与起点比较时，只有本交接文档存在差异。主控任务创建、任务体和 TIM2 中断仍见 [Master_MCU/Core/main.c](Master_MCU/Core/main.c)。健康判定和蓝牙长帧超时仍是审查报告中的待处理问题。

恢复后重新验证，Arm GNU 15.2.Rel1 双板固件链接通过，Linux 主机回归 15/15 通过。Keil 链接和拆桨台架验证仍待完成。

## 历史背景与审查记录

以下第 1–6 节保留第一、二阶段的工程基线、问题与学习记录。后续协作以本页顶部的 V2 约定为准。

## 1. 从哪里开始

先读本文件了解现状、问题和决策权，再读完整审查报告核对源码证据。讨论某项改动时，请同时给出 MCU、函数、基线提交和验证方法；这样即使两个对话的上下文不同，也能回到同一版代码。

| 项目 | 当前基线 |
|---|---|
| 仓库 | [psaalpha/Quadcopter](https://github.com/psaalpha/Quadcopter) |
| 版本 | 默认分支 `freertos`，提交 [`f8c56f4e2b5bc0de68953e4486f68c1c70649398`](https://github.com/psaalpha/Quadcopter/tree/f8c56f4e2b5bc0de68953e4486f68c1c70649398)。另有 `baremetal` 分支，本文件描述 `freertos`。 |
| 硬件目标 | 主、从 MCU 均为 STM32F103C8、Cortex-M3。每颗按 20 KiB SRAM、62 KiB 应用 Flash 构建；最后两个 1 KiB 页保存配置。芯片型号来自工程目标。 |
| 工具链 | 两份 µVision 工程使用 ARMCC 5.06 update 7 build 960、STM32F1xx DFP 2.4.1。GNU 构建读取相同的目标源文件和宏，改用 GCC 的 ARM_CM3 移植层。仓库记录的完整 GNU 固件使用 15.2.Rel1。 |
| 依赖 | CMSIS、STM32F1 SPL、FreeRTOS-Kernel V11.1.0；从控 BMP390 使用 Bosch BMP3 驱动。两份目标均定义 `USE_STDPERIPH_DRIVER`、`QUADCOPTER_FREERTOS`。所查构建清单未发现 HAL 业务依赖。 |

构建和安全约束以仓库现有文档为入口。基线提交未见入库的 `AGENTS.md`。第一阶段提出的五份拆分文档属于历史规划，本阶段由本文件统一承载交接内容。[构建说明](docs/BUILD.md) · [架构](docs/ARCHITECTURE.md) · [硬件引脚](docs/PINOUT.md) · [通信协议](docs/PROTOCOL.md) · [安全约束](docs/SAFETY.md) · [测试记录](docs/TESTING.md)

| 目录 | 职责 |
|---|---|
| `Master_MCU/Core, App, BSP, Drivers, Control` | 启动与任务入口、飞行状态与控制流程、定时器/PWM/IWDG、传感器与通信驱动、姿态估计和 PID。 |
| `Slave_MCU/Core, App, BSP, Drivers` | 启动与中断、采集/显示任务、板级输入及输出、传感器/通信/显示驱动。 |
| `Shared/Drivers, Shared/Scheduling, Shared/Protocol` | DMA 环形接收与毫秒计时、周期发布与健康判断、跨 MCU 帧和参数协议。 |
| `Platform/STM32F1, Platform/FreeRTOS` | 芯片库与启动文件、Flash/延时支撑、RTOS 内核、端口和配置。 |
| `tools, tests/host, docs, .github/workflows` | 构建与检查脚本、主机回归、规范与验证记录、持续集成。 |

## 2. 系统怎样运行

**启动。** 两颗 MCU 通过复位入口调用 `SystemInit` 后进入 C 运行库。主控 `main` 配置时钟及 NVIC，初始化周期调度、飞控状态、IMU、通信和最小 PWM，再初始化蓝牙、IWDG，保存并清除 RCC 复位标志。建好三个静态队列和两个业务任务后启动内核，控制任务开始运行后才开 TIM2。从控先初始化板级中断、传感器、UART/DMA、显示、舵机、ADC、外部输入及 IWDG，再创建显示邮箱和两个业务任务，由采集任务启动 TIM2。[主控 main，第 132–145 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L132-L145) · [从控 slave_app_init，第 108–125 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_app.c#L108-L125) · [slave_rtos_start，第 71–83 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L71-L83)

两颗 MCU 各自调度。SysTick 提供 1 ms 内核节拍；TIM2 发布业务周期，通过 DWT 周期差累计业务毫秒。内核抢占开启，同优先级时间片和软件定时器关闭。表中周期均为配置或代码行为，真实抖动待测。

| MCU / 任务入口 | 优先级 / 栈字 | 唤醒、周期、职责 |
|---|---|---|
| 主控 `control_task`（control） | 5 / 1024 | 等 TIM2 或 I/O 位通知。到期工作为 IMU 与角速度环 2 ms、RC 服务 5 ms、角度环 10 ms、遥测 100 ms。每轮还处理从控帧，并在有响应空间时最多处理一条命令。 |
| 主控 `background_task`（bluetooth） | 2 / 640 | 处理蓝牙命令及 TX DMA，优先取命令响应，其次取遥测；每轮末尾相对延时 1 tick。 |
| 从控 `service_task`（sensors） | 4 / 1024 | 等 TIM2 或 I/O 通知。处理光流、输入、ADC 和主从链路，到期采集和发包（50 ms）、发布显示快照（200 ms）。 |
| 从控 `display_task`（display） | 1 / 640 | 零等待取最新快照，每轮推进部分 OSD/OLED 刷新，然后相对延时 1 tick。 |
| 两板各一个 Idle | 0 / 最小栈配置 128 | 无业务任务就绪时运行。无独立 LogTask、监测任务或定时器服务任务。 |

任务创建和实际执行位置：[主控任务体与创建](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L79-L145) · [主控周期](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/BSP/board_config.h#L5-L11) · [从控任务体](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/App/slave_rtos.c#L18-L64) · [从控周期](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Slave_MCU/BSP/slave_board.h#L4-L5)

**中断与 DMA。** 两板使用 NVIC Group 4。TIM2 优先级 6，主控 CRSF、主从接收及从控光流、上行 DMA 为 7，主控蓝牙与从控 EXTI 为 8。PendSV/SysTick 最低有效优先级 15。允许调用 FreeRTOS FromISR API 的业务 IRQ 数值须 ≥5。循环 RX DMA 的 HT/TC/IDLE 负责发布事件；TC 圈数和 CNDTR 给出写入进度，CPU 分批复制并复检覆盖。CRSF、主从接收和光流会唤醒业务任务；蓝牙 RX ISR 置驱动标志，后台轮询读取。串口空闲和任务通知都不代表已收到一个合法帧。[内核配置](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/FreeRTOSConfig.h#L48-L67) · [通知封装](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/rtos_support.c#L13-L25) · [公共 DMA 读取](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/dma_rx.c#L23-L103)

| 数据流 | 所有者、传递及消费语义 |
|---|---|
| MPU6050、CRSF → 主控 → 电机 | MPU6050 走软件 I²C，CRSF 走 USART2 RX DMA。主控执行到期 RC、IMU/内环、角度外环。两环同轮到期时，先执行的内环用此前的目标。状态与 PID 同属 control；TIM4 四路 PWM 配置 50 Hz，常规 CCR 预装载与紧急最小输出走不同路径。 |
| 调参端 ↔ bluetooth ↔ control | 命令 FIFO 深度 4，响应 FIFO 深度 4，遥测邮箱深度 1。响应满时 control 延后取命令，遥测可覆盖；TX 复制到驱动静态缓冲后由 DMA 发送。 |
| 从控传感器 → 主控 | CV-0850 UART 提供距离和光流，BMP390 硬件 SPI1、磁力计、ADC 等提供辅助数据。传感器任务每 50 ms 到期组包，从控 USART2 TX DMA → 主控 USART3 RX DMA。自定义 53 字节帧含序号、源时间戳、状态位和 CRC16-CCITT。主控校验帧、筛查重复/倒退，再记本地接收时间。源时间戳表示组包时刻。 |
| 主控 → 从控 | 舵机档位和校准脉冲分别经 PA0/PA5 离散线送入从控 EXTI。 |
| 从控采集 → 显示 | 采集任务独占传感器访问，以长度 1 邮箱覆盖完整显示快照；显示任务取出副本分步刷新。 |

图和函数级证据见[完整审查报告](CODEX_AUDIT_REPORT.md)。协议中已核实距离值解析及过期处理；CV-0850 内部测距原理仍需模块资料。当前固件未查到投入业务的硬件 I²C、Modbus RTU 栈。勿将学习清单中的技术直接列为已实现功能。

## 3. 问题、风险与优化分类

下表保存审查时的工程判断。“必须修复”代表风险分类，所有修改仍等待用户决策。引用的位置均对应表首基线。附带的验证方法尚未执行。

| 分类 / 事项 | 源码、现象与原因 | 建议、取舍与验证 |
|---|---|---|
| 必须修复 · 主控关键周期停摆时仍可能喂狗 | `control_task` 每次被唤醒都可更新心跳。`TIM2_IRQHandler` 同时推进业务毫秒并检查停滞。若 TIM2 独立失效而 I/O 持续唤醒任务，时间冻结，关键工作未发布，年龄检查仍可通过。从控存在相同的业务时基依赖。[主控 main.c 第 102–128、170–179 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L102-L179) · [task_health_all_fresh](Shared/Scheduling/task_health.c) | 用能够在该故障下继续推进的时基观察关键工作进度，区分任务存活、IMU 工作完成和数据有效。覆盖正常、时钟冻结但 I/O 活跃、RC 断链、IMU 读失败，并单测启动、维护态、回绕。独立监测任务是否必要留待设计。 |
| 必须修复 · 蓝牙 TX 长帧超时 | `bluetooth_serial_try_send` 接受 128 B；`bluetooth_serial_service_tx` 超时 20 ms。38,400 baud、8N1 下，128 B 满线需约 33.3 ms，发送可能提前终止。实际截断次数未知。[bluetooth_serial.c 第 395–407 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/bluetooth_serial.c#L395-L407) | 按长度和波特率预算超时，先定义等待 DMA 完成还是线路发完。抓取短帧及 128 B 长帧，比对接收字节、DMA 状态和超时计数。 |
| 建议优化 · Flash 保存期间的 RX 边界 | `flash_config_save` 在擦写期间设置 PRIMASK；`dma_rx_produced` 靠单个 TC 标志补记回卷，无法重建多次未服务的回卷。主控 CRSF 512 B 满线约 12.2 ms/圈。保存有停机低油门门槛。[Flash 第 27–32 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/STM32F1/System/flash_config.c#L27-L32) · [DMA 第 23–49 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Shared/Drivers/dma_rx.c#L23-L49) | 测屏蔽时间、实际流量、丢帧及保存后首个有效帧，再决定如何标记数据间断和重新同步。缩小临界区时仍需满足 Flash 写入和数据一致性。 |
| 建议优化 · 启动等待与安全输出空窗 | `system_clock_configure` 的 HSE 重试及 PLL 等待没有最终退出条件，应用 IWDG 和 PWM 初始化在其后。选项字节、复位期引脚电平和 ESC 行为未知。[main.c 第 20–63 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L20-L63) | 核对选项字节，台架观察复位至首个安全脉宽。确认板级默认安全状态后，再确定启动超时和降级策略。 |
| 建议优化 · 实时性观测 | `control_task` 的 DWT 最大值统计唤醒后的整轮时间；`periodic_tasks_advance` 统计到期积压。两者不能直接给出释放至开始的延迟。控制任务还承担命令和遥测格式化。[main.c 第 108–128 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Core/main.c#L108-L128) · [周期发布](Shared/Scheduling/periodic_tasks.c) | 在周期发布、IMU 开始和结束取样，覆盖蓝牙和主从高负载；同时记录观测时长、样本数与超期次数。测量本身的 GPIO/DWT 开销需计入解释。 |
| 建议优化 · HardFault 与内存诊断 | 两板 `HardFault_Handler` → `rtos_fault_stop` → 板级安全输出；未保存异常栈 PC/LR、EXC_RETURN、MSP/PSP 和 SCB 现场。已有 assert、栈溢出钩子、任务栈高水位，主控保存 RCC 复位标志。[故障处理第 27–40 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Platform/FreeRTOS/Config/rtos_support.c#L27-L40) | 先保证故障输出，再设计最小现场记录。验证复位后能读取并定位现场，分别检查任务栈和 MSP。避免依赖可疑任务栈上的复杂日志。 |
| 建议优化 · DMA 错误恢复、邮箱及日志可观测性 | `crsf_read_dma_buffer` 和 `optical_flow_process` 处理硬件错误，不同串口的错误覆盖不一。长度 1 邮箱允许覆盖，遥测走低优先级 TX DMA，实时侧仍做格式化。[CRSF 第 156–203 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/Drivers/Communication/crsf.c#L156-L203) · [光流接收](Slave_MCU/Drivers/Sensors/optical_flow.c) · [主控队列](Master_MCU/Core/main.c) | 压测连续无 IDLE、跨环、错帧、TX 忙和队列满。按实际诊断需要记录丢弃或覆盖；有数据年龄要求时分别记录采样、组包、接收时间。 |
| 建议优化 · 失联保护端到端验证 | `flight_safety_check_timeout` 使用有效 RC 帧的服务时刻；RC 门限 300 ms。从控数据过期门限 200 ms，作用于辅助控制。启动锁定、链路丢失、恢复锁定、传感器故障及重新解锁已有实现。[flight_safety.c 第 17–67 行](https://github.com/psaalpha/Quadcopter/blob/f8c56f4/Master_MCU/App/flight_safety.c#L17-L67) · [flight_controller_step](Master_MCU/App/flight_controller.c) | 同时抓末帧与四路 PWM，核实物理响应及重连保持锁定。区分链路健康、任务健康、严重故障锁存，不把普通断链升级成复位。 |
| 独立实验 · WFI / Tickless | `configUSE_TICKLESS_IDLE=0`，Idle hook 关闭。即使减少内核唤醒，业务 TIM2 仍在，业务毫秒取自 DWT 差值。[配置](Platform/FreeRTOS/Config/FreeRTOSConfig.h) · [业务时钟](Shared/Drivers/millisecond_clock.c) | 单独比较同一工况的电流，同时测唤醒延迟、时间记账与 UART 接收。实时性和保护基线建立后再考虑。 |
| 暂不采用 · 通用架构替换 | 内外环同属 control；显示是单消费者快照；控制周期由 TIM2 发布；内核全部静态分配。已有后台蓝牙发送。[主控](Master_MCU/Core/main.c) · [从控](Slave_MCU/App/slave_rtos.c) · [内核配置](Platform/FreeRTOS/Config/FreeRTOSConfig.h) | 暂缓拆 PID 任务、增加 PID 邮箱或通用 Mutex、统一改 DelayUntil、引入独立 LogTask、Run Time Stats、RTOS 动态 heap/分配失败钩子及替换 SPL。若有明确共享者、诊断需求或实测瓶颈，重新评估对应项。 |
| 证据不足 · 恢复策略和硬件表现 | 当前解锁须满足拨杆与预检；未单独规定连续健康 RC 帧窗口。真实截止期余量、IWDG 实际间隔、保存时丢帧、长包截断频率、栈余量及功耗均缺少本次板级数据。[安全规范](docs/SAFETY.md) · [验证边界](docs/TESTING.md) | 是否加入持续健康窗口或独立监测任务，由用户确认需求后决定。板级结论需附固件版本、测试工况、仪器、原始记录。 |

## 4. 学习背景

| 章节 | 学习进度 |
|---|---|
| 第一章 · RTOS 基础及任务通信 | 理论完成。已学习调度、优先级、阻塞与抢占，Queue、Mutex、信号量、任务通知、事件组、软件定时器。 |
| 第二章 · 底层机制 | 理论完成。已学习 NVIC、BASEPRI、临界区、上下文切换、TCB、任务栈与 heap 管理。 |
| 第三章 · 工程设计与诊断 | 主要理论完成。覆盖 DelayUntil 与硬件 TIM、周期/事件驱动、DMA 循环接收与中断协同、任务依赖与背压、邮箱快照和数据一致性、DWT/GPIO/CPU 占用测量、IWDG 心跳、HardFault、失联与故障状态机。 |
| 第四章 · 真实无人机工程综合实践 | 已进入源码审查和方案复核。独立实现、板上调试与定位问题的能力需要用具体任务和原始测量逐项验证。 |

以上为用户自述学习进度。固件已有功能以第 2、3 节和审查报告为准。记录实践成果时写明用户亲自解释、修改、测量或定位了什么。

## 5. 工程改写与实验进度

状态词统一为 **待分析、已分析、待实施、实施中、已修改待测试、编译通过、硬件验证通过、暂不采用**。“已分析”表示证据和问题边界已整理；用户选定范围并批准后才进入“待实施”。“已修改待测试”要有实际差异；“编译通过”须写明提交、目标和工具链；“硬件验证通过”须有工况、验收条件及原始记录。若同一改动的两板验证进度不同，分别登记。主机测试在证据栏单独记录。

| 工程事项 | 当前状态 | 已有依据 / 下一道关口 |
|---|---|---|
| 云端基线、架构、任务、中断、协议及九项清单审查 | 已分析 | 固定提交、源码路径、函数、行号见完整报告。等待 ChatGPT 与用户复核。 |
| 主从健康判断；主控蓝牙 TX 超时 | 已分析 | 两项分别有源码依据。无获批实现、改动差异或本轮测试结果。 |
| Flash/RX 边界；启动等待；控制延迟；故障现场；失联及快照/日志观测 | 已分析 | 已识别源码路径与待测量。具体修订方案、优先级由复核决定。 |
| 板级复位、PWM、端到端时序、最坏负载与栈余量 | 待分析 | 需确认板卡、接线和测量方法，准备台架后逐项采样。 |
| WFI / Tickless 功耗独立实验 | 待分析 | 尚无电流基线、工况或实验结果。 |
| PID 拆分、通用互斥/邮箱、统一 DelayUntil、独立日志任务等 | 暂不采用 | 原因及重新评估条件见第 3 节。 |

**历史验证。** 2026-10-28 的仓库记录显示，两分支各有 Linux 主机回归 15/15；此处 `freertos` 两目标的 GNU 固件均链接成功。本次基线对应的 CI 状态为成功。以上证据归属于原提交；本轮文档工作没有编译或板测，不能用于给未来修改登记“编译通过”或“硬件验证通过”。[历史测试记录](docs/TESTING.md) · [基线 CI](https://github.com/psaalpha/Quadcopter/actions/runs/40636483759)

## 6. 决策记录与下一次交接

| 日期 / 阶段 | 决策、原因及范围 |
|---|---|
| 2026-12-03 · 源码审查 | 用户指定 GitHub 云端工程。本机有多个同名工程，采用与云端默认分支 HEAD 相同的工作树作为审查基线。保留两板的独立调度语义和原始证据。 |
| 2026-12-03 · 文档整理 | 保留第一阶段完整报告，本文件负责持续交接。本阶段授权限于两份 Markdown；无业务修改、配置改动、分支切换、提交或推送。 |
| 下一步 · 等待共同复核 | 用户与 ChatGPT 先复核报告中的证据、前提和分类，尤其是 TIM2 停摆的故障模型及蓝牙长度/超时推导。报告中的优先顺序是 Codex 建议。首项实践、设计和验收标准等待用户决定。 |

### 双 AI 分工与维护约定

- **ChatGPT** 负责理论教学、技术方案讨论、工程架构和代码逻辑审查、学习进度维护。交接时标出已核实结论、不同意见、未决问题，以及建议用户亲自解释的关键设计。
- **Codex** 负责仓库源码分析、经批准的代码实现、编译与测试辅助、工程文档维护。每次围绕一个明确问题；修改前说明依据、影响范围、风险和测试方法，修改后提供差异及对应验证证据。
- **用户** 负责技术决策、理解关键代码、审核修改方案、实际硬件调试与验证。涉及电机输出、控制和保护的实验，先在拆除螺旋桨的安全台架验证。
- **每完成一个模块**，更新本文件中的基线、问题条目、状态和决策记录。历史问题保留原编号或名称，追加解决版本、决策原因、回归结果与未覆盖场景。未测项写“待验证”，测量失败亦记录工况与现象。
- 完整报告作为第一阶段快照保留。新证据若修正旧判断，注明旧结论、修正原因和对应提交，链接既有规范或测试记录。两个对话按相同 SHA 对齐源码；未推送的文档须通过附件或用户可访问的文件传递。
