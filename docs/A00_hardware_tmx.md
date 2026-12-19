# A00 天猛星（MSPM0G3507 LQFP-64）硬件 IO 分配表

> 本文档为天猛星独立版本唯一硬件事实表，共审定 35 根核心 IO（另含板载 `PB21` 备用脚）。

## 1. 通信与显示接口

| 功能模块 | 外设实例 | 引脚分配 | 电气/协议参数 | 备注 |
| :--- | :--- | :--- | :--- | :--- |
| 无线串口 | `UART1` | `PA8` (TX) / `PA9` (RX) | 460800 bps, 8N1 | 遥测与无线调试 |
| 视觉模块 | `UART0` | `PA10` (TX) / `PA11` (RX) | — | 需实物核对板载串口冲突；备用方案：编码器 1A 移至 `PB5`，视觉改走 `UART2` (`PB17`/`PB18`) |
| 张大头 ZDT_X42S（TTL 串口版） | `UART3` | `PA26` (TX -> R/A/H) / `PA25` (RX -> T/B/L) | 512000 bps, Emm 5.0 快速位置模式 | 12V 电池母线独立供电 |
| 0.96 寸 OLED | `I2C0` | `PA0` (SDA) / `PA1` (SCL) | 5V 耐压开漏, 400 kHz, 10 Hz 分页刷新 | 非阻塞分页刷新 |

## 2. 传感器接口

| 功能模块 | 外设实例 | 引脚分配 | 备注 |
| :--- | :--- | :--- | :--- |
| 八路灰度 | `GPIO` | `PA13` (AD0) / `PA15` (AD1) / `PA16` (AD2) / `PA17` (OUT) | 3 线地址译码 + 1 路输出 |
| IMU660RB | `SPI1` | `PB9` (SCK) / `PB8` (MOSI) / `PB7` (MISO) / `PA12` (CS) | 硬件 SPI1 + 软件/独立片选 |

## 3. 电机驱动与编码器

| 功能模块 | 外设/定时器 | 引脚分配 | 备注 |
| :--- | :--- | :--- | :--- |
| 电机 A | `TIMG6_C1` / `GPIO` | `PA22` (PWMA) / `PB20` (AIN1) / `PB24` (AIN2) | — |
| 电机 B | `TIMG7_C1` / `GPIO` | `PB19` (PWMB) / `PA23` (BIN1) / `PB23` (BIN2) | `BIN2` 已从 `PA2` (ROSC) 迁出 |
| 电机驱动 STBY | `GPIO` | `PA27` (STBY) | 驱动使能控制 |
| 编码器 1 | 定时器/正交输入 | `PB18` (E1A) / `PB6` (E1B) | 若视觉改走 `UART2`，`E1A` 移至 `PB5` |
| 编码器 2 | 定时器/正交输入 | `PB2` (E2A) / `PB3` (E2B) | — |

## 4. 人机交互与状态指示

| 功能模块 | 外设 | 引脚分配 | 备注 |
| :--- | :--- | :--- | :--- |
| 有源蜂鸣器 | `GPIO` | `PA24` | — |
| 状态 LED | `GPIO` | `PB22` | 复用板载用户灯 |
| 独立按键 KEY1~KEY6 | `GPIOB` | `PB0` (KEY1) / `PB1` (KEY2) / `PB4` (KEY3) / `PB10` (KEY4) / `PB11` (KEY5) / `PB12` (KEY6) | 功能暂留空，统一上拉输入、低电平有效 |
| 板载备用脚 | `GPIO` | `PB21` | 留作备用 |

## 5. 避让的特殊引脚清单

以下引脚因系统功能、调试或硬件预留原因已明确避让，禁止分配给常规外设：

- `PA2`：ROSC（外部基准电阻）
- `PA3` ~ `PA6`：晶振引脚
- `PA18`：BSL（引导加载程序控制脚）
- `PA19` / `PA20`：SWD 调试接口（SWDIO / SWCLK）
- `PA21`：内部测试脚
- `PB14` ~ `PB17`：预留避让（其中 `PB17` 为视觉备用 `UART2` 候选脚）

## 6. 驱动模块与离线测试说明

| 模块文件 | 对应外设与核心能力 | 离线测试 |
| :--- | :--- | :--- |
| `firmware/hardware/oled_ssd1306.h/.c` | `I2C0` 400 kHz、8×128 显存、10 Hz 分页非阻塞刷新、NACK/超时自动跳过 | 宿主编译与状态机验证 |
| `firmware/hardware/board_keys.h/.c` | `GPIOB` 6 颗预留独立按键 + `PB21` 备用键，单次读口 + 20 ms 消抖 + 短/长按队列 | `board-keys` |
| `firmware/hardware/board_indicator.h/.c` | `PA24` 蜂鸣器 + `PB22` LED，非阻塞毫秒级节拍状态机 | `board-indicator` |
| `firmware/hardware/zdt_x42s.h/.c` | `UART3` 512000 bps，使能/回零/保存零点/急停/Emm 5.0 快速位置模式、`±25°` 软限位 | `zdt-x42s` |
| `firmware/hardware/vision_uart.h/.c` | `UART0`（可宏切 `VISION_USE_UART2`）`0xAA 0x55` 6 字节紧凑帧解析与超时失效 | `vision-uart` |
