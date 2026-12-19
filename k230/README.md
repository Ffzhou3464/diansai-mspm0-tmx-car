# K230 钢球视觉模块说明

## 1. 硬件接线（正点原子 K230 UART1 <-> 天猛星 UART2）
- K230 `IO40 (UART1_TXD)` -> 天猛星 `UART2_RX`
- K230 `IO41 (UART1_RXD)` <- 天猛星 `UART2_TX`
- K230 `GND` <-> 天猛星 `GND`
- 串口参数：`115200 bps, 8N1`，帧格式 8 字节：`0xAA 0x55 pos_01mm(int16 LE) valid seq 0x00 sum`

## 2. 25 cm 摆杆三点标定与防反光
1. 将摆杆表面及背景贴覆哑光黑胶带，降低强反光干扰。
2. 固定摄像头与摆杆相对位置后，在 `k230/main.py` 顶部设置 `ROI` 与三点像素坐标 `P_LEFT`（-125 mm）、`P_CENTER`（0 mm）、`P_RIGHT`（+125 mm）。
3. 锁死曝光与白平衡，确认 `DEBUG_DISPLAY = True` 下投影坐标与实际刻度一致后再关闭显示以提升帧率。

## 3. 采图与切换 YOLO
1. 运行 `k230/capture_dataset.py` 定时保存 320x240 实车图片至 `/sdcard/steel_ball_ds/`。
2. 将训练并转换好的 `.kmodel` 放入 `/sdcard/steel_ball.kmodel`，在 `k230/main.py` 中实现 `detect_ball_yolo()` 解码并将 `DETECTOR_MODE` 改为 `"yolo"` 即可切换。
