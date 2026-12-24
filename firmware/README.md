# MSPM0G3507 固件工程（天猛星 LQFP-64）

本目录是嘉立创·天猛星 MSPM0G3507（LQFP-64）CCS 工程，应用入口为 `empty.c`，SysConfig 配置为 `empty.syscfg`。

## 模块结构

- `hardware/IMU660RB/`：SPI1 陀螺仪驱动、姿态解算、校准协议、错误码和 UART 发送队列。
- `hardware/motor.c`、`motor_test_protocol.c`、`hardware/encoder.c`、`hardware/motion.c`、`hardware/line_track.c`、`hardware/motor_store.c`：双路电机速度环、测试协议、四倍频编码器、运动原语、自适应循迹与 Flash 掉电存储。
- `hardware/grayscale/`：8 路灰度采集。
- `hardware/ball_balance.c`、`hardware/zdt_x42s.c`、`hardware/vision_uart.c`：2026 H 题滚球平衡控制律、张大头 ZDT_X42S（UART3）与 K230 视觉帧接收（UART2）。
- `hardware/oled_ssd1306.c`、`hardware/board_keys.c`、`hardware/board_indicator.c`：0.96 寸 OLED（I2C0 非阻塞分页刷新）、6 颗预留独立按键、蜂鸣器与板载低有效 LED 指示。
- `hardware/tests/`、`hardware/IMU660RB/tests/`：16 组离线主机 C 单元测试。
- [硬件资源分配](../docs/A00_hardware_tmx.md)：天猛星 35 根核心 IO 唯一事实表。
- [协议与控制架构](docs/A01_protocol_and_control.md)、[IMU 校准协议](hardware/IMU660RB/docs/校准协议与接入说明.md) 与 [错误码表](hardware/IMU660RB/docs/错误码登记表.md)：串口协议与诊断说明。

## 测试和构建

从仓库根目录运行以下 PowerShell 命令。离线测试需要 `gcc` 在 `PATH` 中；目标构建还需设置 `MSPM0_SDK_ROOT`、`TI_ARMCLANG_ROOT` 和 `SYSCONFIG_CLI` 环境变量。

```powershell
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1
powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1
```

目标构建输出写入本地 `firmware/Debug/`，该目录由根 `.gitignore` 排除。
