# diansai-mspm0-tmx-car 项目规则

本仓为 2026 电赛 H 题嘉立创·天猛星（MSPM0G3507 LQFP-64）独立开发仓。

## 边界与硬件红线
- 双仓边界：共享核心固件按需保持一致；天猛星专属外设严格隔离在本仓，严禁为天猛星功能改动 `diansai-mspm0-car/firmware/`。
- OLED（`I2C0` `PA0`/`PA1`, 400 kHz）：保持 10 Hz 分页 32 B 非阻塞刷新（单次 `< 0.8 ms`），NACK/超时跳过；内容严格遵守 2026 H 题极简要求（仅任务状态 + 真实起停计时并在停止时锁存），禁止叠加 `SPD`/`DST`/`BALL` 等多余遥测。
- 独立按键：`KEY1~KEY6`（`PB0`/`PB1`/`PB4`/`PB10`/`PB11`/`PB12`）当前严格预留，未经明确指令不得绑定功能。
- 步进与视觉：`ZDT_X42S` 串口 `115200 bps`，保持默认 `±10°`（`1000 cdeg`）软限位且严禁带电插拔；正点原子 K230 以 `UART1`（`IO40` TX / `IO41` RX，`115200`）为准，严禁接入 5 V。
- 引脚与避让：以 `docs/A00_hardware_tmx.md` 与 `firmware/empty.syscfg` 为准；`BIN2` 在 `PB23`，避让 `PA2`/`PA3~PA6`/`PA10~PA11`/`PA18~PA21`/`PB14~PB16`。
- Flash 与实时性：保护 `0x1F800` 参数区与 14-word Flash v2 格式；ISR 不解析命令、不操作 Flash。
- 禁用词：代码、UI 与文档严禁出现「机器人」「智能车」「ROVER」「AI」以及任何 emoji。
- 验收口径：离线测试通过不等同于实车动作验收，汇报时必须区分两者。

## 校验命令（仓库根目录，PowerShell）
- 离线 C 测试（16 组）：`powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\run_offline_tests.ps1`
- K230 pytest：`python -m pytest .\k230\tests -q`
- 固件构建（需 TI 工具链 env）：`powershell -ExecutionPolicy Bypass -File .\firmware\hardware\IMU660RB\tools\build_firmware.ps1`
