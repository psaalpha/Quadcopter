# V2 飞控业务框图

[工程入口](README.md) · [交接与历史记录](CHAT_HANDOFF.md) · [源码基线 7d2dbec](https://github.com/psaalpha/Quadcopter/tree/7d2dbec912543aa438c2c928ea10295bb3e1ac12)

**已实现到 TIM4 四路 CCR 写入。默认 PB6–PB9 保持低电平，尚未上板验证。** 本页只画 Master 当前源码。解锁、失联处置和主从通信待设计。

## 1 · 系统总图

实线沿数据流向，虚线表示任务通知。蓝框为业务任务，圆柱为长度 1 的静态邮箱。任务优先级数字越大越高。

```mermaid
flowchart TB
    D["USART2 · DMA 环形缓冲"] -->|字节| C["CRSF_Task · 优先级 4"]
    U["串口 IDLE 或接收异常"] -. 通知 .-> C
    T3["TIM3 · 500 Hz"] -. 通知 .-> I["IMU_Task · 优先级 7"]
    M["MPU6050"] -->|原始测量| I
    C --> R[("RC_Command")]
    I --> S[("AttitudeSnapshot")]
    R -->|摇杆与油门| A["AngleControlTask · 优先级 5"]
    S -->|姿态角| A
    T2["TIM2 · 100 Hz"] -. 通知 .-> A
    A --> G[("AngleOutput")]
    G -->|目标角速度与油门| B["RateControlTask · 优先级 6<br/>PID → 混控 → 写 CCR"]
    S -->|实测角速度| B
    I -. 发布后通知 .-> B
    B --> H["TIM4 · 50 Hz<br/>默认无引脚脉冲"]
    classDef task fill:#dbeafe,color:#172554,stroke:#2563eb
    classDef box fill:#ccfbf1,color:#134e4a,stroke:#0f766e
    class C,I,A,B task
    class R,S,G box
```

### 任务之间传什么

| 邮箱句柄 | 唯一写入者 | 读取者 | 快照内容 |
|---|---|---|---|
| `rc_queue` | CRSF | 外环 | Roll/Pitch 摇杆 %、Yaw 指令（0.1 °/s）、油门 %、开关、有效帧时间和序号 |
| `attitude_queue` | IMU | 外环、内环 | 三轴角度 °、三轴角速度 °/s、读取起点 Tick、IMU 序号 |
| `target_queue` | 外环 | 内环 | 三轴目标角速度 °/s、基础油门 %、已计算标记 |

生产者用 `xQueueOverwrite` 整份覆盖。消费者用 `xQueuePeek(..., 0)` 读取，数据仍留在邮箱。两次 Peek 各自一致，但两份输入未必来自同一时刻。通知只唤醒任务，不携带快照。

**内环由 IMU 唤醒。** 外环更新目标不会唤醒内环。两环同时就绪时，内环先运行，可能用上一份目标。通常一份目标供约五次内环计算，实际次数未测。

## 2 · 启动与静态资源

```mermaid
flowchart TD
    A["SystemInit → main<br/>核对 72 MHz · NVIC 分组 4 · 开启 DWT"] --> B["创建 RC 邮箱和 CRSF 任务"]
    B --> C["创建姿态、目标邮箱<br/>创建内环、IMU、外环任务"]
    C --> D["启动调度器 · 内核创建 Idle"]
    D --> I["IMU 初始化传感器和滤波器<br/>核对时钟并启动 TIM3、TIM2"]
    D --> R["内环初始化 TIM4"]
    D --> A2["外环等待 TIM2 通知"]
    D --> U["CRSF 启动 USART2 和 DMA"]
```

分支表示各任务自己的入口。所有句柄在启用相关中断前建立。任务栈、TCB 与邮箱均静态分配，FreeRTOS 动态分配关闭。Tick 为 1 ms。栈深度按 4 B 元素计，IMU 与 CRSF 各 512，内环与外环各 384，Idle 为 128。

TIM3、TIM2、USART2/DMA 的中断优先级分别为 5、6、7，满足 FromISR 数值下限 5。**中断优先级数字越小越高。** 时钟或句柄断言失败进入故障停机入口，已启用栈溢出检查。

源码入口 · [main](Master_MCU/Core/main.c) · [任务与 ISR](Master_MCU/Core/control_tasks.c) · [FreeRTOS 配置](Platform/FreeRTOS/Config/FreeRTOSConfig.h)

## 3 · 遥控接收

```mermaid
flowchart TD
    A["USART2 PA3 · 420000 · 8N1<br/>DMA1 CH6 循环写入 128 B"] --> B{"ISR 检查接收状态"}
    B -->|IDLE 且有新增字节| C["采样 CNDTR · 更新累计写入量"]
    B -->|硬件错误或进度不可信| E["重启接收 · 更新接收批次"]
    C -. 通知 .-> T["CRSF_Task 逐次领取通知"]
    E -. 通知 .-> T
    T --> L["批次变化先复位解析器<br/>有数据则有界复制，前后检查覆盖"]
    L -->|数据不可信| X["丢弃并复位解析器"]
    L -->|数据完整| F["逐字节组帧 · 校验长度、类型、CRC"]
    F -->|完整有效 RC 帧| P["解包 16 通道 · 映射摇杆和开关"]
    P -->|批次及硬件状态仍有效| Q[("覆盖 RC 邮箱")]
```

无新增数据时不发正常通知。无效帧不刷新有效帧时间。时间取包含 CRC 字节的 IDLE 记录。CH5–8 保留开关映射，尚无动作消费者。

**待验证**　正常接收只用 IDLE，HT/TC 标志辅助检查但不开这两类中断。位置回卷本身正常。两次采样之间新增数据应少于 128 B，不能仅凭位置差判断完整回卷。详见 [CRSF 接收与解析](Master_MCU/Drivers/Communication/crsf.c)及[历史验收条件](CHAT_HANDOFF.md)。

## 4 · IMU 与姿态角外环

```mermaid
flowchart TD
    T["TIM3 · 每 2 ms"] -. 通知 .-> I["IMU_Task 合并通知<br/>序号累加收到的通知数"]
    I --> R{"传感器就绪且读取成功？"}
    R -->|否| E["错误计数加一<br/>不发布，也不唤醒内环"]
    R -->|是| F["零偏补偿与滤波<br/>Roll/Pitch 卡尔曼解算 · Yaw 积分"]
    F --> P["一次发布三轴角度和角速度"]
    P -. 任务通知 .-> N["内环就绪"]
```

```mermaid
flowchart TD
    T["TIM2 · 每 10 ms"] -. 通知 .-> A["AngleControlTask 合并通知"]
    A --> B{"RC 和姿态邮箱都有数据？"}
    B -->|否| W["跳过本次计算"]
    B -->|是| C["Roll/Pitch 换算目标角并配平<br/>Yaw 积分目标航向，回中保持"]
    C --> D["计算三轴角差 · Yaw 取最短角差<br/>乘各轴 P 增益"]
    D --> Q[("覆盖目标邮箱<br/>三轴目标角速度与基础油门")]
```

**数据边界**　姿态角和角速度来自同一次解算。首次外环以实测航向为基准。邮箱非空只表示曾有数据。当前不检查数据年龄，遥控停止更新后，旧的非零 Yaw 指令仍可能持续累积。

源码入口 · [MPU6050](Master_MCU/Drivers/Sensors/mpu6050.c) · [姿态解算](Master_MCU/Control/attitude_estimator.c) · [角度外环](Master_MCU/Control/angle_control.c)

## 5 · 角速度内环与混控

图中所有步骤都在同一个 `RateControlTask` 内执行。

```mermaid
flowchart TD
    N["领取并合并 IMU 通知"] --> Q{"两个邮箱有数据<br/>且 IMU 序号未重复？"}
    Q -->|否| W["等待下次通知"]
    Q -->|是| S["记录跳号数 · 不补算历史样本"]
    S --> B{"基础油门 ≤ 1%？"}
    B -->|是| Z["清积分和 D 历史<br/>三轴修正量归零"]
    B -->|否| P["固定 2 ms 算 PID<br/>首次、恢复或跳号时重建 D 基准"]
    Z --> M["保留基础油门<br/>混控分配三轴修正量"]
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
    A["四路百分比 → 局部 MotorCompare"] --> B["置 UDIS = 1<br/>依次写 CCR1–4 预装载值"]
    B --> C["清 UDIS = 0<br/>允许后续更新事件"]
    C --> D["TIM4 在允许更新的周期边界<br/>一起采用最新四路值"]
    D --> E{"板级编译配置"}
    E -->|默认 0| F["PB6–PB9 保持低电平"]
    E -->|台架 1| G["引脚输出 50 Hz 脉冲<br/>仅限拆桨、断开电调测波形"]
```

TIM4 的 PSC 为 143，ARR 为 9999。每计数 2 μs，初值 500。电机指令 `u` 的 CCR 为 `trunc(500 + 5 × u)`，对应脉宽 1000–2000 μs。CH1–4 分别接 PB6 左后、PB7 右前、PB8 左前、PB9 右后。

**同步边界**　UDIS 置位期间计数继续。跨过周期边界时四路保持整组旧值。清零不会立即生效。内环标称每 2 ms 写一组，TIM4 每 20 ms 有一次更新机会，中间结果可被覆盖。

**输出边界**　`BOARD_PWM_BENCH_OUTPUT` 在初始化时决定引脚模式。启用后若任务停写，TIM4 可持续重复旧脉宽。当前没有解锁、失联或故障输出策略，不能用作实飞固件。

源码入口 · [PWM 驱动](Master_MCU/BSP/motor_pwm.c) · [板级开关](Master_MCU/BSP/board_config.h)

## 验证与维护

源码基线已通过 Keil、ARM GCC 编译和 6 项主机回归。实际周期、优先级、栈余量、四路波形和电机反馈方向待上板验证。时序测量按用户决定暂缓。

Codex 每完成一项大业务，核对源码并更新本页受影响的图、接口与验证状态，在交接文档保留决策历史。未定稿的业务不画成已接通的链路。
