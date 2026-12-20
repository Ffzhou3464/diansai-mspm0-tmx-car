# 2026 全国大学生电子设计竞赛（湖南赛区）H 题 — 天猛星独立版

本项目为 **2026 全国大学生电子设计竞赛（湖南赛区）H 题 — 嘉立创·天猛星（TI MSPM0G3507 LQFP-64）** 独立开发仓库，与地猛星基线仓库（`diansai-mspm0-car`）完全隔离，互不干扰。

## 硬件架构

- **主控**：TI MSPM0G3507（LQFP-64，嘉立创·天猛星开发板）
- **IO 分配**：已审定 35 根核心 IO 分配方案，详见 [docs/A00_hardware_tmx.md](docs/A00_hardware_tmx.md)。
- **外设组成**：
  - 无线串口（UART1）
  - 视觉模块（UART2，PB17/PB18）
  - 张大头 ZDT_X42S TTL 串口闭环步进电机（UART3）
  - 0.96 寸 OLED（I2C0）
  - 八路灰度传感器（GPIO 译码 + 数字输出）
  - IMU660RB 六轴惯性测量单元（SPI1）
  - 双路直流电机驱动 + 双路正交编码器
  - 有源蜂鸣器、板载状态 LED 与 6 颗预留独立按键

## 模块优化方向

- **DMA 外设驱动**：UART / I2C / SPI 全链路引入 DMA 传输，降低 CPU 中断开销。
- **MATHA 硬件数学加速**：利用 MSPM0G3507 内置 MATHA 协处理器加速姿态解算、三角函数与控制律运算。
- **10 Hz 分页 OLED**：I2C0 @ 400 kHz 下采用 10 Hz 分页非阻塞刷新，避免阻塞控制主循环。
- **12V 独立步进供电**：ZDT_X42S 采用 12V 电池母线独立供电，与逻辑控制电源隔离以抑制大电流干扰。

## 当前状态

- **阶段**：固件骨架与外设驱动已就绪（待实物核对排针后真机联调）
- **工程目录**：[firmware/](firmware/)
  - 主程序与 SysConfig：`firmware/empty.c`、`firmware/empty.syscfg`（`LQFP-64(PM)`，80 MHz 主频）
  - 底盘与姿态：`firmware/hardware/motor.c`（`BIN2` 迁至 `PB23`）、`encoder.c`、`motion.c`、`line_track.c`、`motor_store.c`、`grayscale/`、`IMU660RB/`
  - 新增天猛星外设驱动：`oled_ssd1306.h/.c`、`board_keys.h/.c`、`board_indicator.h/.c`、`zdt_x42s.h/.c`、`vision_uart.h/.c`
- **离线验证**：`firmware/hardware/IMU660RB/tools/run_offline_tests.ps1`（15 组主机 C 单元测试，`-Wall -Wextra -Wshadow -Werror`）
- **上位机联调**：与地猛星基线共用 `TraceLine.exe` 上位机（UART1 `460800 8N1`，MCTL v1 / MPID v1 / IMU_CAL_V1 协议完全兼容）。
