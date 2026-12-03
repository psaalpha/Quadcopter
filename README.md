# FreeRTOS V2 · STM32F103C8 遥控输入

当前只有一条业务。USART2 接收 CRSF，IDLE 中断通知 `CRSF_Task`，任务校验、解包、映射并保存私有目标 `latest_target`。目标消费者待设计。本版没有飞行控制或执行器输出。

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
