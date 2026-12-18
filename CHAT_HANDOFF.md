# FreeRTOS V2 · 工程交接

**待做 · 系统接近联调时提醒用户亲自设计 Flash 保存时机。** 当前校准成功立即同步擦写，尚无运行状态限制。等从机采集和主从通信基本搭好，在拆桨、断开电调的台架上用 GPIO 和逻辑分析仪测保存耗时，对比 Tick、任务间隔及通信丢帧，结合看门狗余量决定允许保存的条件、是否延后写入及如何协调各任务。本阶段不增加状态机或独立保存任务。

**待分析 · 自动定高与水平位置辅助**　等 Master 接通从机测距、光流数据后再评估。自动介入与退出条件、油门杆含义均未定稿，暂不实现。

**待做 · 从机状态上报与主机周期日志**　从机业务确定后，在设计主从通信时统一梳理各模块需要上报的状态和错误计数，再确定主机日志字段、单位和更新周期。电池部分先列入电压、数据有效标志和低压标志。其他字段与帧格式待定。主机日志应能区分从机数据无效和主从链路未更新。

[V2 业务框图 · 系统总图、任务通信与输出边界](V2_BUSINESS_FLOW.md)。由 Codex 在每项大业务完成时随源码更新，并核对渲染与验证状态。

## 当前范围 · 从机 QMC5883P 磁力计

**编译通过，待上板验证。** 从机第三个静态业务任务 [MagnetometerTask](Slave_MCU/Core/magnetometer.c) 暂定优先级 4、栈 256 words，Keil 任务名 `Magnet`。电池、气压和主机代码保持不变。

- **采集**　[软件 I²C](Slave_MCU/Drivers/Sensors/QMC5883P/qmc5883p.c) 独占 PB10/PB11，开漏、需外部上拉。DWT 微秒延时允许抢占。初始化失败每秒重试。正常模式 50 Hz，任务用 `xTaskDelayUntil` 每 10 ms 查询一次，仅 DRDY 且无溢出才读三轴。
- **发布与健康**　[静态邮箱](Slave_MCU/Core/magnetometer.h) 只含 `mag_x/y/z` 和 `heading_deg`。水平航向沿用传感器坐标系，未做倾斜补偿或主机 Yaw 融合。短临界区分别维护每轮完成的 `last_progress_tick`、成功采集的 `last_valid_data_tick`。校准时后者可更新，邮箱不更新。后续上报需区分正在校准、是否已有校准参数与数据新鲜度。无效或未就绪时 Peek 仍可能读到旧数据。
- **触发和校准**　PA8 双边沿 EXTI，抢占优先级 8。完整低脉冲置请求标志，任务在下轮取走。校准中忽略重复触发。20 秒内转动三个轴，至少 40 个有效样本，每轴半跨度至少 50 counts。取极值中点为偏移，平均半跨度除以单轴半跨度为缩放系数。校验或保存失败继续使用原参数。
- **保存**　[双页记录](Slave_MCU/Drivers/Sensors/QMC5883P/mag_storage.c) 使用 0x0800F800 和 0x0800FC00。只擦目标页，写内容、读回比较、最后写标识，启动按 CRC 和代次选择有效记录。无记录时偏移为 0、缩放为 1。按 [QST 手册第 16～17 页](https://www.qstcorp.com/upload/pdf/202512/13-52-19%20QMC5883P%20Datasheet%20Rev.E.pdf#page=17)，±2 G 对应 0x0B 的位 3:2 为 11，写 0x0C。旧版写 0x30，量程不同，V2 使用新版本号 0x2002，首次请重新校准。两页与旧固件共用，重新保存会逐步覆盖旧记录，整片擦除也会清除参数。
- **调试**　Watch 观察 `calibrating`、`samples`、`active`、`mag_init_errors`、`mag_io_errors`、`mag_overflows`、`calibration_successes`、`calibration_errors` 和 `flash_errors`。上板核对 PB10/PB11 上拉与波形、10 ms 查询和约 20 ms 新数据、PA8 脉冲、三轴方向、栈余量以及断电重启加载。

**验证记录**　同源码临时副本中，主从 Keil 各 0 错误、0 警告，ARM GCC 均通过链接与向量检查。从机 GCC Flash 22324 B，RAM 6216 B（含链接器预留）。Linux 回归 12/12 通过。[总线测试](tests/host/test_qmc_bus.c) 模拟 GPIO，检查初始化和读写位序、ACK/NACK、状态及错误分支。[校准与存储测试](tests/host/test_magnetometer.c) 覆盖触发、Tick 回绕、样本不足、写失败回退、代次回绕、旧格式拒绝及 CRC 损坏。模拟失败不代表真实掉电或调度验证通过。

## 历史范围 · 2026-12-18 · 从机 BMP390 气压计

**编译通过，待上板验证。** 从机现有 [BatteryTask](Slave_MCU/Core/battery.c) 和 [BarometerTask](Slave_MCU/Core/barometer.c)。后者优先级 3、静态栈 256 words，调试器任务名为 `Barometer`。两者分别独占外设和邮箱。主机业务保持不变。

- **时序**　BMP390 Normal 模式，气压 ×8、温度 ×2、硬件 IIR 系数 3，25 Hz 自动采样。任务用 `xTaskDelayUntil` 每 20 ms 查询一次 DRDY。两个标志都就绪才读数，避免把 50 Hz 查询误记为 50 Hz 新样本。无 SPI DMA、外部中断或额外软件滑动平均。
- **数据**　按 101325 Pa 计算气压高度，仅供后续显示、日志等读取。气压高度受天气影响。按用户选择取消上电参考点、PA0 按键和相对高度。定高与测距、光流业务另行讨论。
- **邮箱**　[BarometerData](Slave_MCU/Core/barometer.h) 包含气压 Pa、温度 ℃、气压高度 m、最近有效读取开始时的 Tick 及 valid。初始化失败时发布无效快照，等待 1 s 重试。查询未就绪时保持邮箱不变。读取或补偿失败时保留数值与时间戳并清除 valid，下次成功恢复。观察 `barometer_init_errors` 和 `barometer_read_errors`。长期未就绪的检测留给从机健康任务。
- **驱动来源**　沿用旧版 freertos 分支 d458668 的 [Bosch BMP3 v2.0.6](Slave_MCU/Drivers/Sensors/BMP390/bmp3.c)，保留 BSD-3-Clause 声明。V2 副本修正多寄存器写入长度，首地址单独传入，3 对寄存器只需再传 5 字节。增加读失败和 ODR 下标检查，移除旧空循环延时，改由 [SPI 适配层](Slave_MCU/Drivers/Sensors/BMP390/bmp390_spi.c) 提供任务延时。

**验证记录**　同源码临时副本中，主从 Keil 各 0 错误、0 警告，ARM GCC 均通过链接与向量检查。从机 GCC Flash 17812 B，RAM 4952 B（含链接器预留）。Linux 10/10 通过。[气压计回归](tests/host/test_barometer.c) 用模拟寄存器调用 Bosch 驱动，覆盖初始化失败、配置写入、Dummy 字节、双 DRDY、补偿与高度计算、错误快照和恢复。未模拟真实总线电平、调度或气压环境。

**上板待做**　用逻辑分析仪核对 PA4–PA7 的片选、9 MHz 时钟、状态读和连续数据读。比较 20 ms 查询间隔与有效时间戳间隔，实测任务栈水位、SPI 失败恢复和电池任务周期。显示、主从通信和从机健康监测尚未接入。

## 历史范围 · 2026-12-13 · 从机电池采集与本地报警

**编译通过，待上板验证。** 此阶段从机唯一业务任务为 [BatteryTask](Slave_MCU/Core/battery.c)。任务优先级 2，静态栈 128 words，DMA1 通道 1 抢占优先级 8，DMA 仲裁优先级 Low。优先级和栈大小先用初值，等从机任务齐备再结合调度延迟与栈水位调整。

- 每 50 ms 通过 `xTaskDelayUntil` 定期采集。PB1 → ADC1_IN9，12 MHz，55.5 周期采样，单次软件触发扫描同一通道 16 次。普通模式 DMA 填充 32 B 静态数组，TC/TE 通过 `eSetBits` 唤醒任务，等待上限 5 Tick。去掉一个最大和一个最小值，用剩余 14 点均值按旧版 3.30 V 参考和 4 倍分压还原。进阶滤波待实测后评估。
- 本地报警不依赖主机。采集成功且 0.5 V < 电压 < 10.50 V 时 PA3 拉低，其他情况置高。每轮覆盖长度 1 的静态 [BatteryData](Slave_MCU/Core/battery.h) 邮箱。将来各消费者用 `battery_peek` 非阻塞读取，分别检查是否取到快照和本轮是否有效。仅有效采集刷新时间戳。
- DMA 错误、等待超时或校准失败时保留上次电压和时间戳，清除有效和低压标志。任务内累计 `dma_errors`、`dma_timeouts`、`calibration_errors`，供 Keil Watch 查看。尚未接入从机健康任务、显示或主从通信。

**验证记录**　同源码临时副本中，主从 Keil 各 0 错误、0 警告，ARM GCC 均通过链接和向量检查。从机 GCC Flash 8940 B，RAM 3176 B（含链接器预留）。Linux 回归 9/9 通过，新增 [电池测试](tests/host/test_battery.c) 覆盖去极值、阈值两侧、错误优先、超时和时间戳保留。该测试直接输入样本与事件位，不模拟真实外设中断或调度。

**上板待做**　用万用表核对换算，检查 PA3 上电静音和低压电平。观察每批 CNDTR 从 16 到 0、触发间隔和唤醒延迟，验证超时后失效快照、下一批恢复及栈水位。多任务接入后复测。

## 历史范围 · 2026-12-13 · Slave 基础工程

已建立独立 [Keil 工程](Slave_MCU/Project.uvprojx) 和 [main](Slave_MCU/Core/main.c)。芯片沿用 STM32F103C8。两端复用 Platform 的 CMSIS、SPL、FreeRTOS 静态配置和异常停机入口，工程和固件各自独立。启动时核对系统时钟 72 MHz、配置 NVIC 分组 4，再启动调度器。SVC、PendSV、1 ms SysTick 由 Cortex-M3 端口接管。

基础工程阶段从机业务任务数为 0，仅运行内核静态 Idle 任务。构建脚本默认编译两端，单独构建从机可用 `python tools/build_gcc.py --target Slave_MCU`。

同源码临时副本中，主从 Keil 各 0 错误、0 警告，ARM GCC 均通过链接及向量检查。从机 GCC 映像 2840 B，RAM 占用 2456 B（含链接器预留）。已检查从机符号和入口反汇编。现有 8 项主机回归通过。尚待从机上板核对 Tick 和 Idle 调度。

## 2026-12-12 · HealthTask 与周期错误日志

- **调度与启动**　[HealthTask](Master_MCU/Core/health.c) 静态栈 256 个元素，优先级 1，按 1 ms Tick 用 `xTaskDelayUntil` 每 5 ms 检查。任务首次运行启动 IWDG，32 分频、重载 624，按 40 kHz LSI 计算名义 500 ms。配置同步后首次装载，之后须等 IMU 与外环各完成至少一轮。若 HealthTask 从未获得首次调度，软件看门狗启动路径也无法执行。
- **喂狗条件**　IMU 和外环的任务进度超时阈值统一为各自周期的 5 倍。IMU 为 2 × 5 = 10 ms，外环为 10 × 5 = 50 ms。按距上次完成处理的时间判断，达到阈值即超时。两项均正常才喂狗。IMU 完成读取失败处理、外环完成缺输入检查也算任务推进。复位前若两者恢复，下一次检查可继续喂狗。
- **诊断**　Keil Watch 查看 `health_status`。IMU 与 RC 新鲜度沿用读取起点和有效帧 IDLE 时间，初值分别为 10 ms、100 ms，首次有效数据前均为假。内环和 CRSF 只在待处理通知持续存在且无进展时标记停滞，初值分别为 10 ms、100 ms。两者及数据新鲜度只用于观察。状态机、故障锁存和输出处置仍待设计。
- **首版串口日志**　每 200 次检查，HealthTask 在短临界区内复制 13 项累计值，退出后计算相对上次统计的无符号差值，覆盖长度 1 的 104 B 静态邮箱并发送 LOG_READY。各模块原计数继续累计。蓝牙任务空闲时格式化为 13 行 `名称=累计(+增量)\r\n`。忙时丢弃本期日志，下一期增量只覆盖最近一个统计周期。
- **调参与日志共享 USART1**　蓝牙任务独占 TX DMA。应答优先。日志发送期间可接收一条命令，待发 SUCCESS 或 ERROR 暂存，DMA TC/TE 释放通道并通知 TX_DONE。仍按一问一答使用，上位机按行区分日志与应答。
- **已有计数位置**　[控制任务](Master_MCU/Core/control_tasks.c) 的 `imu_read_errors`、`imu_coalesced`、`angle_coalesced`、`rate_missed_samples`。最后一项由 [rate_step](Master_MCU/Control/rate_control.c) 按 IMU 序号差累计，可能与前两项反映同一次异常，分别展示。
- [CRSF](Master_MCU/Drivers/Communication/crsf.c) 的 `crsf_crc_error_count`、`hardware_errors`、`ambiguous_samples`、`rx_overruns`、`uncertain_reads`。
- [蓝牙](Master_MCU/Drivers/Communication/bluetooth.c) 的 `rx_errors`、`rx_drops`、`tx_errors`、`unexpected_commands`。其中 `rx_drops` 统计丢弃批次，`unexpected_commands` 统计已有命令等待应用、应答待发或应答发送时丢弃的额外输入。
- **待做 · 串口扩展字段**　运行时间、复位原因、CPU 占用率、任务健康状态、实际运行频率、数据年龄、姿态角、CH5/CH6 状态、栈水位。后续按调试需要逐项评估。

**验证**　同源码临时副本通过 Keil（0 错误、0 警告）、ARM GCC（Flash 27464 B、RAM 16904 B）及 8 项主机测试，含[心跳边界和回绕](tests/host/test_health.c)。额外临时串口模拟覆盖日志忙时接收命令、应答优先、日志丢弃及 TE 后发送待发应答。未上板。拆桨、断开电调并保持 PWM 引脚关闭，依次检查无遥控启动、数据中断与恢复、日志期间调参、停更心跳后的复位时间和任务栈余量。

## 历史范围 · 2026-12-05 · 蓝牙在线调参

基于 ae03090。USART1 PA9 TX、PA10 RX，38400 8N1 全双工。RX DMA1 CH5 循环 256 B，TX CH4 普通模式。静态 BluetoothTask 优先级 2，栈 384 个元素，三路 IRQ 优先级 8。

协议支持 `[set,PAKp,7]` 和同义的 `slider`。名称区分大小写，正文最多 99 个 ASCII 字符，非负十进制数，可用指数 −6 至 6。数值直接作为算法增益。范围沿用旧版换算后的实际单位，最小值都是 0。

| 最大值 | Roll | Pitch | Yaw |
|---|---|---|---|
| 外环 P | RAKp 40 | PAKp 40 | YAKp 40 |
| 内环 P | RKp 10 | PKp 40 | YKp 10 |
| 内环 I | RKi 10 | PKi 1 | YKi 10 |
| 内环 D | RKd 0.05 | PKd 0.05 | YKd 5 |

控制任务独占对应增益。改 P 保留历史，改 I 保留积分贡献，设为零则清积分。改 D 清滤波历史，以当次测量为基准。重启恢复默认值。每次等待 SUCCESS 或 ERROR 加 CRLF 后再发下一条。控制输入未齐时命令等待应用。无查询、周期遥测及 Flash 保存。

### 日志与健康任务阶段待分析

- 上位机等待超时、重试和应答关联。回复丢失时增益可能已经生效。控制输入长期缺失时评估命令过期与撤销。
- TX 中断缺失导致忙标志滞留、TE 后应答残缺、连续命令过载和恢复。当前 TX 无超时、无排队、无自动重发。
- 汇总 rx_errors、rx_drops、tx_errors、unexpected_commands。评估错误分类、限频日志、半帧超时与链路健康。当前 ASCII 无校验和，RX 错误丢弃不可信字节，超出一问一答的命令可能无回复。
- 验证 RX 中断延迟与覆盖检测，HT/TC 标志无法计数多次回卷。联合评估控制任务心跳、旧输入持续使用和最终输出许可。

默认配置在同源码临时副本通过 Keil、ARM GCC 和 7 项主机回归。未上板，串口 DMA 与任务交接待实测。拆桨、断开电调并保持电机引脚关闭，接通 RC 和 IMU 后分段发合法命令，核对对应增益与回包，再测非法值、回卷和输入缺失。

## 历史范围 · CH5 舵机与 CH6 磁校准

沿用旧版通道和接线，不指定实体按钮。CRSF 任务初始化 PA0、PA5 为高电平推挽输出，每份有效帧发布邮箱后直接驱动两路 GPIO。CH5 高档使 PA0 拉低，从机 PA1 低档对应舵机 1000 μs。CH6 高档使 PA5 拉低，回低档释放到高，从机 PA8 识别完整低脉冲后请求校准。Master 无油门或锁定条件，从机继续使用原有磁力计可用及校准空闲判断。实机联动待验证。

相同源码的本地临时副本通过 Keil、ARM GCC 构建及 6 项主机回归。9 张框图本地渲染通过。

## 历史范围 · 2026-12-04 · 遥控通道调整

保留 CH5 舵机和 CH6 磁校准请求，移除 CH7 导航及 CH8 解锁的业务映射。CRSF 仍解包 16 通道。自动辅助尚未选型，电机 PWM 引脚仍默认关闭。下文 CH7/8 的描述仅适用于历史版本。

ARM GCC 编译通过。Keil 在 F 盘构建超时，相同源码的临时副本编译零错误零警告。6 项主机回归通过，8 张框图渲染通过，未上板。

## 历史范围 · 2026-12-04 · TIM4 比较值更新

基于 395ad57。用户确认硬件与旧版相同。[RateControlTask](Master_MCU/Core/control_tasks.c) 初始化 TIM4，依次执行 rate_step、mix_step 和 motor_pwm_write。无新任务或 PWM 中断。每次内环计算成功后用局部四路指令更新预装载。

[驱动](Master_MCU/BSP/motor_pwm.c) 沿用 TIM4 PSC 143、ARR 9999，50 Hz，每计数 2 μs。CCR = trunc(500 + 5 × 百分数)，初始 500。CH1–4 分别为左后、右前、左前、右后。写入四路期间设置 UDIS，计数器继续运行。若恰好跨过周期边界，旧值多保持一周期。恢复更新后，在下一次更新事件采用当时最新的整组值。

**输出边界**　因尚无解锁和失联处理，新增 [BOARD_PWM_BENCH_OUTPUT](Master_MCU/BSP/board_config.h)，默认 0，PB6–PB9 为普通输出低电平。1 仅供拆桨、断开电调后连接逻辑分析仪。若任务停止更新，TIM4 仍重复最后的脉宽，禁止以此版本驱动电机。

**验证**　默认配置 Keil 零错误零警告，ARM GCC 编译链接通过。6 项主机回归通过，含[映射测试](tests/host/test_motor_pwm.c)。未上板。下一步测 TIM3 到 CCR 写完的耗时、外环目标采用延迟及四路 PWM 生效时刻，再评估任务优先级。

## 历史范围 · 2026-12-04 · 四路混控

基于 2e3d1f3。RateControlTask 每次算出新的 PID 结果后直接调用 [mix_step](Master_MCU/Control/mixer.c)，无新增任务或通信对象。四路百分比存入 latest_motors 供 Watch。沿用旧版三轴混控符号。未配置 PWM 或电机输出。

用户确定优先保留电机指令差值，允许整体下移，不主动提高平均油门。实现先求满足跨度和下限约束的最大公共缩放系数，再按上限下移基准。末尾仅修正浮点舍入越界。输入约定为 0–100% 基础油门和正常量程内的有限修正量。

Keil 零错误零警告，ARM GCC 编译链接通过。5 项主机回归通过，含[混控边界与三轴比例测试](tests/host/test_mixer.c)。未上板。下一步确认 TIM4 频率、脉宽及通道接线。旧版 CH1–4 分别为左后、右前、左前、右后。时序、反馈方向及输入失联处理仍待验证或设计。

## 历史范围 · 2026-12-04 · 角速度内环

基于 freertos-v2 的 04668ee。下方为旧阶段记录。本阶段结束于三轴 PID 修正量和原样保留的基础油门。第六项输出传递待用户选型，无混控、PWM 或失联策略。

- [任务与邮箱](Master_MCU/Core/control_tasks.c) 采用静态分配。初定任务优先级 IMU 7、Rate 6、Angle 5、CRSF 4，内环栈 384 个元素。TIM3 仍只唤醒 IMU。成功发布姿态后用任务版 xTaskNotifyGive 唤醒内环。TIM2 外环每 10 ms 把完整 AngleOutput 覆盖到长度 1 的静态目标邮箱，取代私有 latest_angle。
- 内环合并通知，用非阻塞 Peek 取最新目标与姿态。首次目标到来前跳过计算。两环同时就绪且 IMU 发布完时，内环优先，可能沿用上一份目标。latest_rate 仅供 Watch。
- IMU 序号改为累计已收到的 TIM3 通知数，读取失败不发布，下一次成功时可见跳号。内环从首次计算开始去重并累计 rate_missed_samples。该计数不能检测硬件中断标志合并或测量实际抖动。跳号时仅积分一步，D 项重新起算。
- [算法](Master_MCU/Control/rate_control.c) 沿用 d458668 出厂参数及 apply_parameters 对 Roll/Pitch Kd 的 0.01 倍换算。固定步长 2 ms。Roll/Pitch 误差为实测减目标，Yaw 相反。三轴 D 均为上次实测减本次实测，滤波系数 0.3。旧版角速度滤波系数为 1，省去等效直通运算。积分与当前误差异号时清零，限幅依次 ±5、±5、±3。
- 油门 ≤ 1% 时积分和修正量归零，同时清 D 历史。首次、恢复或跳号后以当前实测建立 D 基准。低油门处理属于 PID 算法，不能代替停机或失联策略。

**验证**　Keil 零错误零警告。ARM GCC 链接通过，Flash 20212 B、RAM 12664 B。4 项主机回归通过，含[内环数值测试](tests/host/test_rate_control.c)。未上板。Roll/Pitch 的 P 与 D 对测量变化的符号相反，测试只确认复现旧公式。接入混控时复核三轴反馈方向。接到 PWM 后在拆桨台架测任务时序、栈余量和输出延迟，再评估优先级。

## 历史范围 · 2026-12-03 · 三项业务

按用户在《FreeRTOS》中确认的逻辑逐步编写普通 C 代码。每次只实现已定稿的业务，不引入统一模块管理框架。以下记录取代下方单一 CRSF 阶段的范围与接口说明。

基于 [V2 7ecd0d6](https://github.com/psaalpha/Quadcopter/tree/7ecd0d6d004e73e935ce5d44f7bb8af0557f07fb)，复用原 freertos d458668 的传感器代码与默认参数。STM32F103C8，SPL，FreeRTOS 静态任务及队列。[main](Master_MCU/Core/main.c) 创建两个邮箱、三个任务，再启动调度器。另有内核 Idle。

| 任务 | 暂定优先级 | 触发 | 输入 → 输出 |
|---|---:|---|---|
| CRSF_Task | 4 | USART2 IDLE 通知 | PA3、420000 8N1、DMA1_CH6 循环 128 B → RC_Command |
| IMU_Task | 6 | TIM3 更新通知，500 Hz | PA6/PA7 软件 I2C、MPU6050 → AttitudeSnapshot |
| AngleControlTask | 5 | TIM2 更新通知，100 Hz | 两份最新快照 → 三轴目标角速度和基础油门 |

- [CRSF](Master_MCU/Drivers/Communication/crsf.c) 保留解包、CRC 和 DMA 错误处理。局部生成 Roll/Pitch 整数百分比、Yaw（0.1 °/s）、油门百分比、CH5–8 开关、有效帧时间及序号。旧工程的舵机、磁校准、导航、解锁开关只保留映射。
- [姿态解算](Master_MCU/Control/attitude_estimator.c) 沿用原量程、零偏、安装偏移、滤波与 2 ms 积分。读取成功后发布三轴角度、角速度、读取起点的 Tick 和序号。无从板磁航向输入，Yaw 仅积分。未接入 Flash 参数。
- [任务与中断](Master_MCU/Core/control_tasks.c) 中 IMU 完成初始化调用后开启两个独立时基。HCLK 72 MHz、PCLK1 36 MHz，APB1 分频为 2，定时器时钟为 72 MHz。TIM3 为 72 MHz ÷ (71+1) ÷ (1999+1)，TIM2 为 72 MHz ÷ (7199+1) ÷ (99+1)。V2 无旧 TIM2 调度，无 TIM3 引脚输出。NVIC 分组 4，TIM3/TIM2/串口与 DMA 优先级为 5/6/7，符合 FromISR 数值下限 5。周期通知积压合并执行一次，不补算。
- 两个生产者各自 xQueueOverwrite 长度为 1 的静态邮箱。外环每次分别 xQueuePeek，等待时间为 0。两份快照各自完整，无同时采样保证。邮箱未齐跳过本次计算。
- [外环](Master_MCU/Control/angle_control.c) 将摇杆百分比乘 0.1° 加配平，目标和实测横滚、俯仰均限幅 ±30°。首次以实测航向为基准，死区 ±3 °/s，按 10 ms 积分并取最短角差。默认 P 增益依次 12.03、6.03、5.72，来自原 Shared/Protocol/flight_parameters.c。基础油门 0–100%。私有 latest_angle 只供 Watch，valid 仅表示已有计算结果。

**设计边界**　按用户决定，撤去本轮临时加入的超时与恢复判断。输入停止更新后邮箱仍保留旧值，非零 Yaw 命令仍会累积。失联和故障处理留待后续业务。未实现外环输出传递、内环、混控、PWM、开关动作或主从通信。

**验证记录**　三个模块编译通过。Keil ARMCC5 零错误零警告。ARM GCC 链接和向量检查通过，Flash 19196 B、RAM 10928 B。主机 CRSF、姿态估计、角度外环 3 项回归通过。未上板，实际 2 ms 采集耗时、任务抖动、IDLE 间完整回卷及最长消费延迟仍待拆桨台架验证。下方 DMA 限制仍适用。

## 历史范围 · 7ecd0d6 · 仅 CRSF

2026-12-03，用户明确从最小基础工程逐项设计业务。**此分支只有 Master MCU 的 CRSF 输入业务。** 旧控制、蓝牙、采集、显示、主从链路等业务代码和从 MCU 工程已从 V2 移出。后续按用户确认的逻辑逐步添加，最后一起调整时序与数据流。单块业务能否独立上板运行，不作为当前交付条件。

- 当前工作分支为 [freertos-v2](https://github.com/psaalpha/Quadcopter/tree/freertos-v2)。原工程、原始任务和问题清单保留在 [freertos 基线](https://github.com/psaalpha/Quadcopter/tree/d458668bfff661a07fa9307606ce826e58814bb4) 与 [完整审查报告](CODEX_AUDIT_REPORT.md)。
- 上一版已实现 CRSF，但仍带有原工程业务。其决策、测试和未解决问题归档于 [8cdd46b 的交接记录](https://github.com/psaalpha/Quadcopter/blob/8cdd46b0b42c6a9e647dbc3a8b8a332083587970/CHAT_HANDOFF.md)。原健康监测和蓝牙问题随原代码保留，今后重新引入相关功能时复核。
- 项目通用基础保留 STM32F103C8 的 CMSIS 启动、72 MHz 时钟、NVIC 分组、SPL、FreeRTOS V11.1.0 静态分配、异常及栈溢出停机入口、Keil/GNU 构建和主机回归。内核自动创建 Idle。没有软件定时器服务任务、TIM2 周期调度、IWDG 或 PWM 初始化。故障入口关中断并停留。
- 唯一输入业务在 [crsf.c](Master_MCU/Drivers/Communication/crsf.c)，其通道定义在 [board_config.h](Master_MCU/BSP/board_config.h)。目标传递、数据过期策略和消费者待设计。

## 接收与目标生成

1. [main](Master_MCU/Core/main.c) 检查时钟，设置 NVIC Group 4，启用 DWT，静态创建优先级 4、栈深 512 字的 CRSF_Task，启动调度器。任务首次运行时启用接收。时间戳来自 xTaskGetTickCountFromISR，DWT 用于延迟诊断。
2. USART2 PA3 RX，420000 baud，8N1，DMA1_Channel6 Circular，128 B。IRQ 优先级 7。正常仅 USART IDLE 中断；另处理串口 ORE/FE/NE/PE 和 DMA TE。ISR 由 CNDTR 计算写位置与模 128 增量，独占 write_total、last_write_pos。每个非空批次记录长度、1 ms 的 FreeRTOS Tick和 DWT 周期计数，使用 vTaskNotifyGiveFromISR 和 portYIELD_FROM_ISR 通知任务。
3. ulTaskNotifyTake(pdFALSE, portMAX_DELAY) 每次消费一次计数。任务独占 read_total，依据无符号写读差与模 128 下标复制一个批次。复制前后均复查最新的 ISR 位置、尚未 IDLE 的 DMA 进度及错误状态。积压等于 128 B 可容纳，大于 128 B 才判覆盖。硬件错误或圈数歧义时 ISR 重启 DMA 并切换接收代次，任务观察新代次后自行复位读游标与解析器。覆盖会丢弃不确定批次并重置半帧。
4. 保留原 CRSF 状态机、CRC8 DVB-S2、16 × 11 bit 解包及 1000–2000 通道映射。通过完整长度、类型 0x16 和 CRC 检查后，才更新私有 latest_target。valid 表示曾收到有效帧，不能单凭此位判断链路仍健康。sequence 是本地有效帧计数，可无符号回绕。valid_frame_ms 取 CRC 字节所在批次的 IDLE ISR 时间。同一批内多帧共用时间戳，序号逐帧增加。
5. Roll/Pitch 单位为度，保留原量化、编译期校准和限幅。Yaw 单位为 0.1°/s，范围 ±900；死区和航向积分属于后续消费逻辑。油门为 0–100%，CH5/6/7 为舵机、磁校准和导航请求，CH8 为关 0、开 1、中间 2。校准当前取 board_config.h 的编译期默认值，三项均为零。接入消费者时应避免重复加角度偏移。

关键位置见 [crsf.c](Master_MCU/Drivers/Communication/crsf.c) 的 sample_progress、USART2_IRQHandler、unread_intact、consume_span、CRSF_Task 和 update_target。目标仅供任务内部维护和调试器观察。

### 128 B 的成立条件和台架验收

- 250 Hz、4 ms 是用户给定的 ELRS 预期。26 B 的通道帧按 8N1 占线约 0.619 ms，满线 128 B 约 3.048 ms。假定刚收到 26 B，另有 102 B 空间，若总线立即满速续传，约 2.43 ms 即用完余量。若每次只有 26 B，四帧积压为 104 B，第五帧使积压达到 130 B。链路统计等附加帧还会占用容量。
- 两次写位置采样间必须少于 128 B。HT/TC 中断关闭，只检查硬件粘滞标志与位置是否一致。两种标志同时出现时，无法排除额外整圈，保守丢弃。即使少于 128 B，单批超过 64 B 也可能因起点不同触发此行为。单批 ≤64 B 可避开跨两个边界。无 IDLE 连续流没有正常唤醒保障，标志也无法恢复丢失圈数。[STM32F1 参考手册 RM0008，DMA](https://www.st.com/resource/en/reference_manual/rm0008-stm32f103xx-advanced-armbased-32bit-mcus-stmicroelectronics.pdf#page=278)
- 拆桨台架用逻辑分析仪记录 PA3 的帧、空隙与每次 IDLE 间的字节数。覆盖正常遥控、附加帧及重连。后续加入其他任务后，重新检查高负载下的最大延迟。记录测试时长、有效帧数及错误后的首个有效目标。
- Watch 读取 max_idle_delta、max_backlog、rx_overruns、ambiguous_samples、uncertain_reads、hardware_errors、crsf_crc_error_count。前两项是已采样的增量与已发布的积压，无法代替线上的原始字节计数。
- max_service_delay_cycles 与 max_copy_delay_cycles 分别量取 IDLE ISR 入口到该批开始复制、完成复制复检的最大周期差。按实测核心频率换算，72 MHz 时除以 72 得到 µs。被丢弃的批次可能缺少完整计时。该指标不含 IRQ 进入前的等待，需同时检查线侧与 ISR 时序。确认最坏实测负载下未覆盖、无歧义丢弃，并测任务栈高水位。现阶段无法保证 128 B 足够。


## 当前验证

| 项目 | 结果 |
|---|---|
| 主控构建 | Arm GNU 15.2.Rel1 链接通过，Flash 9,016 B，RAM 6,392 B。Keil ARMCC5 链接通过，0 错误、0 警告。 |
| 任务与中断 | 主控源码只创建 CRSF_Task。GNU 映像核对 USART2 与 DMA1_Channel6 强符号和向量，TIM2 仅为通用启动表中的弱默认入口。 |
| 主机测试 | Linux/WSL CTest 1/1，通过的是 [CRSF 寄存器模型](tests/host/test_crsf_io.c)。原双板 15 项测试结果属于旧版本。 |
| 硬件 | 尚未上板。接收间隔、最坏延迟、错误恢复和栈余量待测。 |

## 学习背景

| 章节 | 学习进度 |
|---|---|
| 第一章 · RTOS 基础及任务通信 | 理论完成。已学习调度、优先级、阻塞与抢占，Queue、Mutex、信号量、任务通知、事件组、软件定时器。 |
| 第二章 · 底层机制 | 理论完成。已学习 NVIC、BASEPRI、临界区、上下文切换、TCB、任务栈与 heap 管理。 |
| 第三章 · 工程设计与诊断 | 主要理论完成。覆盖 DelayUntil 与硬件 TIM、周期/事件驱动、DMA 循环接收与中断协同、任务依赖与背压、邮箱快照和数据一致性、DWT/GPIO/CPU 占用测量、IWDG 心跳、HardFault、失联与故障状态机。 |
| 第四章 · 真实无人机工程综合实践 | 已进入源码审查和方案复核。独立实现、板上调试与定位问题的能力需要用具体任务和原始测量逐项验证。 |

以上为用户自述学习进度。固件已有功能以当前分支源码为准。记录实践成果时写明用户亲自解释、修改、测量或定位了什么。


## 后续协作

每次先讨论一个业务场景，明确条件、动作和异常处理，经用户确认后按现有 C 写法实施。保留已解决问题、关键决策、版本和验证结果。状态沿用待分析、已分析、待实施、实施中、已修改待测试、编译通过、硬件验证通过、暂不采用。主机回归与板级验证分别记录。

### 双 AI 分工与维护约定

- **ChatGPT** 负责理论教学、技术方案讨论、工程架构和代码逻辑审查、学习进度维护。交接时标出已核实结论、不同意见、未决问题，以及建议用户亲自解释的关键设计。
- **Codex** 负责仓库源码分析、经批准的代码实现、编译与测试辅助、工程文档维护。每次围绕一个明确问题；修改前说明依据、影响范围、风险和测试方法，修改后提供差异及对应验证证据。
- **用户** 负责技术决策、理解关键代码、审核修改方案、实际硬件调试与验证。涉及电机输出、控制和保护的实验，先在拆除螺旋桨的安全台架验证。
- **每完成一个模块**，更新本文件中的基线、问题条目、状态和决策记录。历史问题保留原编号或名称，追加解决版本、决策原因、回归结果与未覆盖场景。未测项写“待验证”，测量失败亦记录工况与现象。
- 完整报告作为第一阶段快照保留。新证据若修正旧判断，注明旧结论、修正原因和对应提交，链接既有规范或测试记录。两个对话按相同 SHA 对齐源码；通过 GitHub 上的 V2 分支交接。
