# FreeRTOS V2 · STM32F103C8 遥控、姿态与串级控制

[V2 业务框图 · 系统总图、任务通信与输出边界](V2_BUSINESS_FLOW.md)

CRSF 和 IMU 分别发布最新输入。100 Hz 外环发布目标角速度和基础油门。标称 500 Hz 的内环由 IMU 唤醒，直接调用[混控](Master_MCU/Control/mixer.c)和 [TIM4 驱动](Master_MCU/BSP/motor_pwm.c)。默认只更新内部 CCR，PB6–PB9 保持低电平。未接入解锁与失联策略，波形验证须拆桨并断开电调。

- [角速度内环](Master_MCU/Control/rate_control.c)

- [任务、定时器与邮箱](Master_MCU/Core/control_tasks.c)
- [角度外环](Master_MCU/Control/angle_control.c)

- [工程交接与验证](CHAT_HANDOFF.md)
- [启动入口](Master_MCU/Core/main.c)
- [CRSF 接收与目标生成](Master_MCU/Drivers/Communication/crsf.c)
- [通道与校准配置](Master_MCU/BSP/board_config.h)

## 从机电池、气压与磁场采集

[Slave 启动入口](Slave_MCU/Core/main.c) 与主机共用 Platform 中的 CMSIS、SPL 和静态 FreeRTOS 配置。STM32F103C8 核对 72 MHz 时钟，配置 NVIC 分组 4，创建三个静态业务任务和各自的长度 1 邮箱，启动 1 ms Tick 调度器。

- [BatteryTask](Slave_MCU/Core/battery.c) 每 50 ms 通过 PB1、ADC1 和 DMA1 通道 1 采集 16 点，去极值后换算电压，直接驱动 PA3 低压蜂鸣器并发布 [BatteryData](Slave_MCU/Core/battery.h)。
- [BarometerTask](Slave_MCU/Core/barometer.c) 每 20 ms 经 SPI1 检查 BMP390 数据就绪位。传感器按 25 Hz 自主采样，任务通过 [BarometerData](Slave_MCU/Core/barometer.h) 发布补偿后的气压、温度、标准气压高度、时间戳和有效标志。无高度置零或定高控制。
- [MagnetometerTask](Slave_MCU/Core/magnetometer.c) 每 10 ms 经 PB10/PB11 软件 I²C 查询 50 Hz 的 QMC5883P。邮箱只发布三轴磁场计数和水平航向。PA8 接收主机 CH6 低脉冲，校准 20 秒后立即双页轮换保存。首次使用 V2 请重新校准。

显示、主从数据上报、从机健康任务和主机航向融合待接入。各传感器精度、报警极性、任务时序和 Flash 保存影响待上板验证。校准只在拆桨、断开电调的台架上进行。

## 构建与测试

Keil µVision / ARMCC5 分别打开 [Master 工程](Master_MCU/Project.uvprojx) 或 [Slave 工程](Slave_MCU/Project.uvprojx)。使用 Arm GNU Toolchain 时运行 `python tools/build_gcc.py` 构建两端，或通过 `--target Master_MCU`、`--target Slave_MCU` 单独构建。固件按板名分别保存在 `build/firmware-gcc/` 下。

Linux 或 WSL 中运行寄存器模型回归。

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

## 历史资料

原双板工程见 [freertos](https://github.com/psaalpha/Quadcopter/tree/freertos)。`docs/`、`CHANGELOG.md` 和 [完整源码审查报告](CODEX_AUDIT_REPORT.md) 保留该工程的规范和历史记录。其中的双板任务、接线、解锁与构建说明适用于原工程。
