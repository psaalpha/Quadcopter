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

## 构建与测试

Keil µVision / ARMCC5 打开 [Project.uvprojx](Master_MCU/Project.uvprojx)。使用 Arm GNU Toolchain 时运行 `python tools/build_gcc.py`。固件位于 `build/firmware-gcc/Master_MCU/`。

Linux 或 WSL 中运行寄存器模型回归。

```sh
cmake -S . -B build/host -DCMAKE_BUILD_TYPE=Release
cmake --build build/host
ctest --test-dir build/host --output-on-failure
```

## 历史资料

原双板工程见 [freertos](https://github.com/psaalpha/Quadcopter/tree/freertos)。`docs/`、`CHANGELOG.md` 和 [完整源码审查报告](CODEX_AUDIT_REPORT.md) 保留该工程的规范和历史记录。其中的双板任务、接线、解锁与构建说明适用于原工程。
