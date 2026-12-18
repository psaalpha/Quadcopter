# V2 飞控业务框图

[工程入口](README.md) · [交接与历史记录](CHAT_HANDOFF.md) · [PWM 初版 7d2dbec](https://github.com/psaalpha/Quadcopter/tree/7d2dbec912543aa438c2c928ea10295bb3e1ac12)

**主机已实现到 TIM4 四路 CCR 写入。默认 PB6–PB9 保持低电平，尚未上板验证。** 第 1～9 节描述 Master，第 10～13 节描述 Slave 启动、电池、气压与磁场采集。未设遥控解锁通道。失联处置和主从通信待设计。

## 1 · 系统总图

实线沿数据流向，虚线表示任务通知。蓝框为业务任务，圆柱为长度 1 的静态邮箱。任务优先级数字越大越高。

```mermaid
flowchart TB
    D["USART2 · DMA 环形缓冲"] -->|字节| C["CRSF_Task · 优先级 4"]
    U["串口 IDLE 或接收异常"] -. FromISR .-> C
    T3["TIM3 · 500 Hz"] -. FromISR .-> I["IMU_Task · 优先级 7"]
    M["MPU6050"] -->|原始测量| I
    C -->|Overwrite| R[("RC_Command")]
    I -->|Overwrite| S[("AttitudeSnapshot")]
    R -->|Peek · 摇杆与油门| A["AngleControlTask · 优先级 5"]
    S -->|Peek · 姿态角| A
    T2["TIM2 · 100 Hz"] -. FromISR .-> A
    A -->|Overwrite| G[("AngleOutput")]
    G -->|Peek · 目标角速度与油门| B["RateControlTask · 优先级 6<br/>PID → 混控 → 写 CCR"]
    S -->|Peek · 实测角速度| B
    I -. xTaskNotifyGive .-> B
    B --> H["TIM4 · 50 Hz<br/>默认无引脚脉冲"]
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    classDef box fill:#ccfbf1,color:#134e4a,stroke:#0f766e
    BT["BluetoothTask · 优先级 2"] -->|外环调参| A
    BT -->|内环调参| B
    HT["HealthTask · 优先级 1<br/>5 ms 检查，1 s 统计"] -->|两项周期心跳正常| WD["IWDG"]
    HT -->|Overwrite| EL[("ErrorReport · 104 B")]
    EL -->|Receive| BT
    HT -. LOG_READY .-> BT
    class C,I,A,B,BT,HT task
    class R,S,G,EL box
```

### 箭头对应哪些代码

| 图中标记 | 实际调用 | 作用 |
|---|---|---|
| FromISR | `vTaskNotifyGiveFromISR(handle, &wake)` → `portYIELD_FROM_ISR(wake)` | 通知计数加一，必要时请求中断退出后切换任务 |
| xTaskNotifyGive | `xTaskNotifyGive(rate_handle)` | IMU 先发布快照，再通知内环。正常情况下 IMU 阻塞后内环才运行 |
| Overwrite | `xQueueOverwrite(queue, &snapshot)` | 按结构体大小复制，替换旧快照 |
| Peek | `xQueuePeek(queue, &local, 0)` | 立即返回。成功时复制到任务局部变量，不删除邮箱数据 |

**通知怎么取？** 主控制链的四个任务都调用 `ulTaskNotifyTake(..., portMAX_DELAY)`。CRSF 用 `pdFALSE`，每次减一，按序处理一段接收数据。其余三个用 `pdTRUE`，一次清空累计计数，只执行一次。内环用 IMU 序号判断重复和跳号。

### 任务之间传什么

| 邮箱句柄 | 唯一写入者 | 读取者 | 快照内容 |
|---|---|---|---|
| `rc_queue` | CRSF | 外环 | Roll/Pitch 摇杆 %、Yaw 指令（0.1 °/s）、油门 %、开关、有效帧时间和序号 |
| `attitude_queue` | IMU | 外环、内环 | 三轴角度 °、三轴角速度 °/s、读取起点 Tick、IMU 序号 |
| `target_queue` | 外环 | 内环 | 三轴目标角速度 °/s、基础油门 %、已计算标记 |

生产者用 `xQueueOverwrite` 整份覆盖。消费者用 `xQueuePeek(..., 0)` 读取，数据仍留在邮箱。两次 Peek 各自一致，但两份输入未必来自同一时刻。通知只唤醒任务，不携带快照。

三个状态邮箱都用 `xQueueCreateStatic(1, sizeof(快照类型), ...)` 创建。[内核写入](Platform/FreeRTOS/Kernel/queue.c#L961)和[读取](Platform/FreeRTOS/Kernel/queue.c#L1904)在临界区内复制，应用层无需再加 Mutex。两个文件中的 `rc_queue` 保存同一个句柄。调试副本上的 `volatile` 不提供结构体一致性保证。

**内环由 IMU 唤醒。** 外环更新目标不会唤醒内环。两环同时就绪时，内环先运行，可能用上一份目标。通常一份目标供约五次内环计算，实际次数未测。

## 2 · 启动与静态资源

```mermaid
flowchart TD
    A["SystemInit → main<br/>核对 72 MHz · NVIC 分组 4 · 开启 DWT"] --> B["xQueueCreateStatic + xTaskCreateStatic<br/>创建 RC 邮箱和 CRSF 任务"]
    B --> C["创建蓝牙任务、三个调参邮箱、日志邮箱<br/>创建姿态、目标邮箱<br/>创建内环、IMU、外环和健康任务"]
    C --> D["启动调度器 · 内核创建 Idle"]
    D --> I["IMU 初始化传感器和滤波器<br/>核对时钟并启动 TIM3、TIM2"]
    D --> R["内环初始化 TIM4"]
    D --> BT["蓝牙任务初始化 USART1 与 DMA"]
    D --> HT["健康任务启动 IWDG，按周期巡检"]
    D --> A2["外环等待 TIM2 通知"]
    D --> U["CRSF 启动 USART2 和 DMA"]
```

分支表示各任务自己的入口。所有句柄在启用相关中断前建立。任务栈、TCB 与邮箱均静态分配，FreeRTOS 动态分配关闭。Tick 为 1 ms。栈深度按 4 B 元素计，IMU 与 CRSF 各 512，内环、外环和蓝牙各 384，健康任务 256，Idle 为 128。

TIM3、TIM2、USART2/DMA 的中断优先级分别为 5、6、7，满足 FromISR 数值下限 5。**中断优先级数字越小越高。** 时钟或句柄断言失败进入故障停机入口，已启用栈溢出检查。`configASSERT` 失败或 `vApplicationStackOverflowHook()` 触发时，[`rtos_fault_stop()`](Platform/FreeRTOS/Config/rtos_support.c#L3-L14) 关中断并停留在循环中，不会主动关闭 TIM4。

源码入口 · [main](Master_MCU/Core/main.c) · [任务与 ISR](Master_MCU/Core/control_tasks.c) · [FreeRTOS 配置](Platform/FreeRTOS/Config/FreeRTOSConfig.h)

## 3 · 遥控接收

```mermaid
flowchart TD
    A["USART2 PA3 · 420000 · 8N1<br/>DMA1 CH6 循环写入 128 B"] --> B{"ISR 检查接收状态"}
    B -->|IDLE 且有新增字节| C["采样 CNDTR · 更新累计写入量"]
    B -->|硬件错误或进度不可信| E["restart_rx_from_isr<br/>复位 DMA 和写游标 · rx_epoch 加一"]
    C -. FromISR .-> T["CRSF_Task · ulTaskNotifyTake(pdFALSE)<br/>consume_span 处理一段"]
    E -. FromISR .-> T
    T --> L["批次变化先复位解析器<br/>有数据则有界复制，前后检查覆盖"]
    L -->|数据不可信| X["丢弃并复位解析器"]
    L -->|数据完整| F["逐字节组帧 · 校验长度、类型、CRC"]
    F -->|完整有效 RC 帧| P["解包 16 通道 · CH1–4 摇杆<br/>CH5 舵机 · CH6 磁校准"]
    P -->|批次及硬件状态仍有效| Q[("xQueueOverwrite · rc_queue")]
    Q --> A5["rc_aux_apply · 用本帧局部副本更新 PA0、PA5"]
```

无新增数据时不发正常通知。无效帧不刷新有效帧时间，也不更新辅助 GPIO。时间取包含 CRC 字节的 IDLE 记录。CH7–16 仅解包。

### CH5 舵机与 CH6 磁校准

```mermaid
flowchart TD
    V["CRSF_Task · 完整有效帧<br/>恢复中断后运行 rc_aux_apply"] --> C5{"CH5 值大于 1500？"}
    V --> C6{"CH6 值大于 1500？"}
    C5 -->|是| S0["Master PA0 低 → Slave PA1 低<br/>旧版舵机 1000 μs"]
    C5 -->|否| S1["Master PA0 高 → Slave PA1 高<br/>旧版舵机 2000 μs"]
    C6 -->|是| M0["Master PA5 低 → Slave PA8 记录低电平"]
    C6 -->|否| M1["Master PA5 高 → Slave PA8 检测上升沿<br/>完整低脉冲触发一次校准请求"]
```

[Master 实现](Master_MCU/Drivers/Communication/crsf.c)在启动接收前将 PA0、PA5 初始化为高电平推挽输出。每份有效帧在 CRSF 任务中直接更新两路 GPIO，无单独周期。USART2 IDLE 正常唤醒，USART 错误和 DMA TE 异常仍可唤醒，HT/TC 只读状态标志。CH5 跟随当前档位。CH6 在 Master 端无油门或锁定条件，V2 Slave 完成磁力计初始化后启用 PA8，校准期间忽略重复请求，详见第 13 节。CH5 舵机从机端尚未接入，实机联动待验证。

### DMA 一直在写，CPU 怎么确认复制有效？

```mermaid
flowchart TD
    A["保存 PRIMASK · 关中断<br/>批次变化则重置读游标和解析器"] --> B{"有未读字节？"}
    B -->|否| W["恢复 PRIMASK · 返回"]
    B -->|是| C{"unread_intact 检查通过？"}
    C -->|否| X["丢弃不可信数据 · reset_parser<br/>恢复 PRIMASK · 返回"]
    C -->|是| D["保存段长和时间 · 恢复 PRIMASK<br/>按环形索引复制到局部 bytes"]
    D --> E["再次关中断"]
    E --> F{"批次未变且<br/>unread_intact 再次通过？"}
    F -->|否| X
    F -->|是| G["推进 read_total · 恢复 PRIMASK<br/>从局部副本解析帧"]
```

- [ISR](Master_MCU/Drivers/Communication/crsf.c#L198-L252) 独占写游标 `write_total`，任务独占读游标 `read_total`。接收重启时递增 `rx_epoch`，避免把重启前后的字节拼成一帧。
- [复制前后检查](Master_MCU/Drivers/Communication/crsf.c#L255-L317) 先算 `backlog = write_total - read_total`，再从实时 DMA 位置估算尚未记入的 `delta`。若 `backlog > 128` 或 `delta > 128 - backlog`，未读数据已被覆盖。进度不可信或硬件报错也拒绝使用。
- `__disable_irq()` 防止 ISR 改动游标和批次，**DMA 仍继续写入**。复制和解析都在恢复原中断状态后进行。[发布前](Master_MCU/Drivers/Communication/crsf.c#L353-L380) 再查批次与错误标志，恢复 PRIMASK 后调用邮箱 API。

**待验证**　正常接收只用 IDLE，HT/TC 标志辅助检查但不开这两类中断。位置回卷本身正常。两次采样之间新增数据应少于 128 B，不能仅凭位置差判断完整回卷。详见 [CRSF 接收与解析](Master_MCU/Drivers/Communication/crsf.c)及[历史验收条件](CHAT_HANDOFF.md)。

## 4 · IMU 与姿态角外环

```mermaid
flowchart TD
    T["TIM3 · 每 2 ms"] -. FromISR .-> I["IMU_Task · ulTaskNotifyTake(pdTRUE)<br/>序号累加收到的通知数"]
    I --> R{"传感器就绪且读取成功？"}
    R -->|否| E["错误计数加一<br/>不发布，也不唤醒内环"]
    R -->|是| F["零偏补偿与滤波<br/>Roll/Pitch 卡尔曼解算 · Yaw 积分"]
    F --> P["xQueueOverwrite · attitude_queue<br/>一起发布角度、角速度、时间和序号"]
    P -. xTaskNotifyGive .-> N["内环就绪"]
```

```mermaid
flowchart TD
    T["TIM2 · 每 10 ms"] -. FromISR .-> A["AngleControlTask · ulTaskNotifyTake(pdTRUE)<br/>xQueuePeek 两个邮箱 · 等待时间 0"]
    A --> B{"RC 和姿态邮箱都有数据？"}
    B -->|否| W["跳过本次计算"]
    B -->|是| C["Roll/Pitch 换算目标角并配平<br/>Yaw 积分目标航向，回中保持"]
    C --> D["计算三轴角差 · Yaw 取最短角差<br/>乘各轴 P 增益"]
    D --> Q[("xQueueOverwrite · target_queue<br/>三轴目标角速度与基础油门")]
```

**数据边界**　姿态角和角速度来自同一次解算。首次外环以实测航向为基准。邮箱非空只表示曾有数据。当前不检查数据年龄，遥控停止更新后，旧的非零 Yaw 指令仍可能持续累积。

源码入口 · [MPU6050](Master_MCU/Drivers/Sensors/mpu6050.c) · [姿态解算](Master_MCU/Control/attitude_estimator.c) · [角度外环](Master_MCU/Control/angle_control.c)

## 5 · 角速度内环与混控

图中所有步骤都在同一个 `RateControlTask` 内执行。

```mermaid
flowchart TD
    N["ulTaskNotifyTake(pdTRUE)<br/>xQueuePeek 目标和姿态 · 等待时间 0"] --> Q{"两个邮箱有数据<br/>且 IMU 序号未重复？"}
    Q -->|否| W["等待下次通知"]
    Q -->|是| S["rate_step · 按序号差累计漏样<br/>不补算历史样本"]
    S --> B{"基础油门 ≤ 1%？"}
    B -->|是| Z["清积分和 D 历史<br/>三轴修正量归零"]
    B -->|否| P["axis_step · 固定 2 ms 算 PID<br/>积分异号清零并限幅<br/>首次、恢复或跳号时重建 D 基准"]
    Z --> M["保留基础油门<br/>mix_step 分配三轴修正量"]
    P --> M
    M --> L["优先保留差值，必要时整体下移<br/>仍放不下则等比例缩小修正量"]
    L --> H["四路 0–100% 指令 → motor_pwm_write"]
```

- 积分与误差异号时清零，Roll/Pitch/Yaw 积分限幅分别为 ±5、±5、±3。低油门清零只作用于修正量，基础油门仍传给混控。
- 混控不主动抬高四路平均指令。PID、混控和驱动直接传局部结果。`latest_rate`、`latest_motors` 仅供调试观察。
- **待验证**　沿用旧版符号。Roll/Pitch 的 P 与 D 对实测变化的响应方向相反，数值回归不能证明实际反馈方向正确。

源码入口 · [角速度 PID](Master_MCU/Control/rate_control.c) · [混控](Master_MCU/Control/mixer.c)

## 6 · 四路 CCR 与输出边界

```mermaid
flowchart TD
    I["初始化一次 · TIM_OC1–4PreloadConfig<br/>使能 OC1PE–OC4PE"] --> A["每次 motor_pwm_map<br/>先算好局部 c.ch1–c.ch4"]
    A --> B["TIM_UpdateDisableConfig(TIM4, ENABLE)<br/>UDIS = 1 · 禁止更新事件"]
    B --> W["TIM_SetCompare1–4<br/>依次写入四路预装载值"]
    W --> C["TIM_UpdateDisableConfig(TIM4, DISABLE)<br/>UDIS = 0 · 恢复更新事件"]
    C --> D["TIM4 在允许更新的周期边界<br/>一起采用最新四路值"]
    D --> E{"板级编译配置"}
    E -->|默认 0| F["PB6–PB9 保持低电平"]
    E -->|台架 1| G["引脚输出 50 Hz 脉冲<br/>仅限拆桨、断开电调测波形"]
```

TIM4 的 PSC 为 143，ARR 为 9999。每计数 2 μs，初值 500。电机指令 `u` 的 CCR 为 `trunc(500 + 5 × u)`，对应脉宽 1000–2000 μs。CH1–4 分别接 PB6 左后、PB7 右前、PB8 左前、PB9 右后。

**同步边界**　[四路写入](Master_MCU/BSP/motor_pwm.c#L59-L70) 由内环单独执行。关 CPU 中断不能阻止 TIM4 计数，UDIS 也不能阻止其他任务写寄存器。UDIS 置位期间计数继续。跨过周期边界时四路保持整组旧值。清零不会立即生效。内环标称每 2 ms 写一组，TIM4 每 20 ms 有一次更新机会，中间结果可被覆盖。

**输出边界**　`BOARD_PWM_BENCH_OUTPUT` 在初始化时决定引脚模式。启用后若任务停写，TIM4 可持续重复旧脉宽。当前没有解锁、失联或故障输出策略，不能用作实飞固件。

源码入口 · [PWM 驱动](Master_MCU/BSP/motor_pwm.c) · [板级开关](Master_MCU/BSP/board_config.h)

## 7 · 三种保护各管什么

| 机制 | 保护对象 | 仍需注意 |
|---|---|---|
| FreeRTOS Queue 内部临界区 | 一份快照的完整复制 | 两个邮箱不保证同一时刻采样，旧数据也不会自动过期 |
| PRIMASK + 批次与覆盖检查 | ISR 元数据与 DMA 字节复制 | 关中断不能暂停 DMA，必须复查 |
| TIM4 预装载 + UDIS | 四路比较值同周期生效 | 可能延后一周期，任务停写也不会自动撤销输出 |

## 8 · 蓝牙在线调参

```mermaid
flowchart TD
    RX["USART1 IDLE / ERR · DMA1 CH5 HT / TC / TE"] -. RX_READY .-> BT["BluetoothTask · xTaskNotifyWait"]
    BT -->|接收事件| P["核对游标和批次 · 每批最多 64 B<br/>方括号组帧 · 校验参数和数值"]
    P -->|非法命令或邮箱满| E["ERROR"]
    P -->|合法 · Send| Q["按参数投递外环或内环命令邮箱"]
    Q --> A["对应任务按原节拍取得输入<br/>Receive 等待 0 · 最多取一条"]
    A --> B["应用增益 · 完成本轮计算<br/>Send 成功结果到共用应答邮箱"]
    B -. REPLY_READY .-> BT
    BT -->|应答事件| OK["Receive 成功结果 · SUCCESS"]
    E --> W["pending_reply 暂存一条应答"]
    OK --> W
    W -->|空闲时优先发送| TX["静态文本加 CRLF → DMA1 CH4 → PA9"]
    BT -->|LOG_READY| L{"空闲且无命令待处理或应答待发？"}
    L -->|是| S["静态缓冲区格式化 13 行错误统计"]
    L -->|否| X["丢弃本期日志"]
    S --> TX
    TX --> F["TC 或 TE 中断释放通道，TE 计数"]
    F -. TX_DONE .-> BT
```

按一问一答使用。两个命令邮箱、应答邮箱和日志邮箱均为静态长度 1。通知使用 eSetBits，串口和 DMA 中断用 FromISR，业务任务用任务版。批次满 64 B 时蓝牙任务自行设置 RX_READY 继续处理。接收异常复位组帧状态。日志发送期间可接收一条命令，日志结束后再发应答。等待应用、应答待发或应答发送期间，额外命令计数并丢弃。

[串口与邮箱](Master_MCU/Drivers/Communication/bluetooth.c) · [参数解析](Master_MCU/Drivers/Communication/tuning.c) · [控制任务应用点](Master_MCU/Core/control_tasks.c) · [协议与待办](CHAT_HANDOFF.md)

## 9 · 健康检查与错误统计

```mermaid
flowchart TD
    P["IMU、外环完成一轮处理<br/>包括读失败、缺输入"] --> S["HealthTask 每 5 ms 短临界区读取"]
    E["内环、CRSF 的通知与处理进度<br/>IMU 和 RC 的有效数据时间"] --> S
    S --> D["health_status · Keil Watch<br/>任务进度、事件停滞、数据新鲜度"]
    S --> Q{"IMU 与外环均已完成首轮<br/>且进度年龄分别小于 10 ms、50 ms？"}
    Q -->|是| W["刷新 IWDG"]
    Q -->|否| N["本轮跳过刷新"]
    S -->|每 200 次| C["临界区内复制 13 项累计量<br/>退出后计算增量"]
    C --> L[("静态日志邮箱 · Overwrite")]
    C -. LOG_READY .-> BT["BluetoothTask"]
    L -->|Receive| BT
```

健康任务首次运行时配置 IWDG，名义超时 500 ms。只有 IMU 和外环的任务进度参与刷新判断。内环和 CRSF 在无待处理通知时允许长期阻塞。数据年龄分别取自 IMU 读取起点和 RC 有效帧所在的 IDLE。错误增量以相邻统计快照为准，丢弃日志后累计值仍可追溯。

源码入口 · [健康检查](Master_MCU/Core/health.c) · [快照与统计字段](Master_MCU/Core/health.h) · [周期、通知与错误计数](Master_MCU/Core/control_tasks.c)

## 10 · Slave 启动

```mermaid
flowchart TD
    A["STM32F103C8 复位"] --> B["启动文件调用 SystemInit"]
    B --> C["main · SystemCoreClockUpdate"]
    C --> D{"系统时钟为 72 MHz？"}
    D -->|否| F["rtos_fault_stop"]
    D -->|是| E["NVIC 分组 4"]
    E --> Q["静态创建电池、气压和磁力计任务<br/>各自配一个长度 1 的静态邮箱"]
    Q --> G["vTaskStartScheduler"]
    G --> H["静态 Idle 任务 · 优先级 0"]
    G --> B1["BatteryTask · 优先级 2<br/>PA3 预置高电平 · PB1 模拟输入<br/>初始化 DMA 与中断"]
    G --> B2["BarometerTask · 优先级 3<br/>SPI1 · PA4–PA7<br/>初始化 BMP390"]
    G --> B3["MagnetometerTask · 优先级 4<br/>PB10、PB11 软件 I²C · PA8 校准输入"]
    G -->|调度器返回| F
    T["FreeRTOS Cortex-M3 端口<br/>SysTick 1 ms · SVC · PendSV"] -.-> G
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    class B1,B2,B3 task
```

[从机入口](Slave_MCU/Core/main.c) 在调度器启动前建立邮箱和任务句柄。BatteryTask 与 Idle 各有 128 个 32 位栈元素。主从共用 [FreeRTOSConfig.h](Platform/FreeRTOS/Config/FreeRTOSConfig.h)，分别编译、链接，各自拥有独立的内核状态。气压计和磁力计各有 256 个 32 位栈元素。

## 11 · 从机电池采集、报警与静态邮箱

```mermaid
flowchart TD
    B["BatteryTask · 首轮立即开始<br/>后续 xTaskDelayUntil 每 50 ms"] --> R{"ADC 已就绪？"}
    R -->|否| C["初始化 ADC1 并校准"]
    C -->|校准失败| CF["累计 calibration_errors"]
    C -->|成功| S["重装 CNDTR = 16 · 开启 DMA<br/>软件触发一次 ADC 扫描"]
    R -->|是| S
    S --> A["PB1 · ADC1_IN9 × 16<br/>12 MHz · 非连续模式"]
    A --> D["DMA1 通道 1 · Normal<br/>16 个半字 → 静态数组"]
    D --> I["TC / TE 中断 · 优先级 8<br/>清标志 · xTaskNotifyFromISR + eSetBits"]
    S --> W["xTaskNotifyWait · 最多 5 Tick"]
    I -. portYIELD_FROM_ISR .-> W
    W -->|仅 TC| V["去掉最高和最低各一点<br/>14 点均值 ÷ 4095 × 3.30 × 4"]
    W -->|TE 优先或超时| E["累计对应错误 · 停止本轮<br/>清挂起和残留通知 · 下轮重新校准"]
    CF --> X["保留电压和时间戳<br/>valid 和 low_battery 清零"]
    E --> X
    V --> Y["更新电压 · 大于 0.5 V 才有效并刷新时间戳<br/>有效且低于 10.50 V 才置低压标志"]
    X --> P["从机 PA3 · 低压拉低鸣响，其余置高"]
    Y --> P
    P --> O["xQueueOverwrite · 发布本轮快照"]
    O --> M[("BatteryData · 长度 1<br/>voltage · timestamp · valid · low_battery")]
    O -->|等待下一周期| B
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    classDef box fill:#ccfbf1,color:#134e4a,stroke:#0f766e
    class B,W task
    class M box
```

**谁唤醒谁**　任务按 50 ms 周期发起采样，DMA 中断只通知本轮结果。禁用 HT，TC 和 TE 同时出现按错误处理。DMA 硬件仲裁优先级 Low 与 NVIC 抢占优先级 8 分别控制数据搬运和中断响应。蜂鸣器由任务直接驱动。

**如何读取**　[BatteryTask](Slave_MCU/Core/battery.c) 是唯一写入者。每轮都发布一份[四字段快照](Slave_MCU/Core/battery.h)。首轮发布前 `battery_peek(&data)` 返回 `pdFAIL`，之后调用 `xQueuePeek(..., 0)` 复制快照且不移除。读到快照仍需检查 `valid`。显示、主从上报和健康监测尚未接入。

## 12 · 从机 BMP390 采集与气压高度

```mermaid
flowchart TD
    A["BarometerTask · 静态栈 256 words<br/>配置 SPI1 和 PA4 片选"] --> C{"初始化 BMP390 成功？"}
    C -->|否| F["累计初始化错误 · 发布无效快照<br/>vTaskDelay 等待 1 s"] --> C
    C -->|是| S["Normal 模式 · 25 Hz 自主采样<br/>气压 ×8 · 温度 ×2 · IIR 系数 3"]
    S --> W["xTaskDelayUntil · 每 20 ms 查询"]
    W --> Q{"读取 STATUS 0x03<br/>气压和温度均就绪？"}
    Q -->|未就绪 · 邮箱保持原样| W
    Q -->|已就绪| D["从 0x04 连读 6 字节<br/>Bosch 驱动补偿温度和气压"]
    D -->|成功| H["计算标准气压高度<br/>更新三个数值、时间戳和 valid"]
    Q -->|读失败| E["累计读取错误 · valid 清零<br/>保留历史数值和时间戳"]
    D -->|读数或补偿失败| E
    H --> O["xQueueOverwrite"]
    E --> O
    O --> M[("BarometerData · 静态邮箱<br/>pressure · temperature · altitude<br/>timestamp · valid")]
    O --> W
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    classDef box fill:#ccfbf1,color:#134e4a,stroke:#0f766e
    class A,W task
    class M box
```

**两种周期**　[气压计任务](Slave_MCU/Core/barometer.c) 每秒查询 50 次。传感器标称每 40 ms 更新一次，只有读到新样本并成功补偿时才刷新有效时间戳。未就绪时不累计读取错误。长期不更新的检测待从机健康任务设计。

**片选与读取**　[SPI1 驱动](Slave_MCU/Drivers/Sensors/BMP390/bmp390_spi.c) 使用 Mode 0、72 MHz 八分频，有限轮询 TXE、RXNE 和 BSY。PA4 每次事务单独拉低，结束或超时拉高。读取 STATUS 占 3 个字节时钟，读取测量值占 8 个字节时钟，均包含地址和一个 Dummy。超时后重新初始化 SPI1。

**邮箱**　初始化失败时也会覆盖无效快照。消费者可用 [barometer_peek](Slave_MCU/Core/barometer.h) 非阻塞读取，再检查 valid 和时间戳。高度以 101325 Pa 为基准，未做起飞点置零。尚未连接显示或主从通信。

## 13 · 从机 QMC5883P 采集、校准与保存

```mermaid
flowchart TD
    A["启动 · 读取两页校准记录<br/>无有效记录则用零偏移和单位缩放"] --> B{"软件 I²C 初始化成功？"}
    B -->|否| R["累计初始化错误 · 延时 1 秒"] --> B
    B -->|是| C["启用 PA8 双边沿 EXTI · 抢占优先级 8"]
    P["主机 PA5 → 从机 PA8<br/>下降沿后上升沿，校准中忽略"] --> I["ISR 只置 calibration_pending<br/>不唤醒任务"]
    C --> D["MagnetometerTask · 10 ms 周期<br/>短临界区取走请求，有请求则开始计时"]
    I -.-> D
    D --> E["读 0x09 · DRDY 且无溢出时<br/>连续读 0x01～0x06，末字节 NACK"]
    E --> F{"calibrating？"}
    F -->|否| G{"有新样本？"}
    G -->|是| H["三轴减偏移、乘缩放、限幅<br/>atan2 算水平航向"] --> Q["xQueueOverwrite · 长度 1 静态邮箱<br/>X、Y、Z 和水平航向"]
    Q -.-> V["magnetometer_peek · 零等待<br/>后续消费者待设计"]
    Q --> T
    G -->|否| T
    F -->|是| K{"已满 20 秒？"}
    K -->|否| L["仅新样本计数并更新三轴极值<br/>邮箱保持不变"] --> T
    K -->|是| M{"样本数、半跨度和参数合格？"}
    M -->|是| N["立即擦写另一页 · 读回比较<br/>最后提交标识并校验 CRC"]
    N -->|成功| O["启用新参数"]
    M -->|否| X["保留原参数 · 计对应错误"]
    N -->|失败| X
    X --> Y["结束校准 · 下个新样本恢复发布"]
    O --> Y
    Y --> T["短临界区更新任务完成 Tick<br/>仅新样本更新采集 Tick"]
    T --> Z["xTaskDelayUntil · 10 ms"] --> D
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    class D,T,Z task
```

**采集与共享**　[任务](Slave_MCU/Core/magnetometer.c) 独占[软件 I²C](Slave_MCU/Drivers/Sensors/QMC5883P/qmc5883p.c)。PB10 为 SCL，PB11 为 SDA，开漏并需外部上拉。器件地址 0x2C，标称 50 Hz。总线传输允许抢占。未就绪时仅完成轮询，溢出和总线错误分别计数。时间戳与错误计数独立于邮箱，校准期间仍可更新采集 Tick，不能用它判断邮箱是否更新。

**校准和保存**　转动三轴收集至少 40 个有效样本。每轴半跨度至少 50 counts。即使没有新样本，任务也在满 20 秒时结束采集。[双页保存](Slave_MCU/Drivers/Sensors/QMC5883P/mag_storage.c) 由本任务同步执行。联调时由用户评估擦写对实时性的影响，再决定保存条件，见[交接待做](CHAT_HANDOFF.md)。

## 验证与维护

两端已通过 Keil、ARM GCC 编译，Linux 回归 12 项通过。磁力计总线时序、轴向、校准触发、掉电恢复和 Flash 擦写影响待上板验证。气压计 SPI 波形和实际更新率、电池电压精度、蜂鸣器极性、DMA 唤醒与超时恢复、IWDG 实际复位时间、串口并发收发、实际周期、优先级、栈余量、四路波形和电机反馈方向待上板验证。整体时序分析暂缓。

Codex 每完成一项大业务，核对源码并更新本页受影响的图、接口与验证状态，在交接文档保留决策历史。未定稿的业务不画成已接通的链路。
