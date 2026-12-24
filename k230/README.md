# K230 钢球视觉模块说明

## 1. 硬件接线（正点原子 K230 UART1 <-> 天猛星 UART2）
- K230 `IO40 (UART1_TXD)` -> 天猛星 `UART2_RX`
- K230 `IO41 (UART1_RXD)` <- 天猛星 `UART2_TX`
- K230 `GND` <-> 天猛星 `GND`
- 串口参数：`115200 bps, 8N1`，帧格式 8 字节：`0xAA 0x55 pos_01mm(int16 LE) valid seq 0x00 sum`

## 2. 25 cm 摆杆三点标定与防反光
1. 将摆杆表面及背景贴覆哑光黑胶带，降低强反光干扰。
2. 固定摄像头与摆杆相对位置后，可在 `/sdcard/beam_cal.json` 中配置 `roi`、`p_left`（-125 mm）、`p_center`（0 mm）、`p_right`（+125 mm）、`half_len_mm`、`gray_low`（无需修改 `main.py`；文件不存在时自动回退脚本默认值）。
3. `AUTO_GRAY_THRESHOLD = True` 时每 10 帧按 ROI 背景中位数亮度自动微调亮钢球检测下界阈值；调试阶段可设 `DEBUG_DISPLAY = True` 在 LCD 上叠加查看 ROI、摆杆标定线和检测球心。

## 3. 采图与切换 YOLO
1. 运行 `k230/capture_dataset.py` 定时保存 320x240 实车图片至 `/sdcard/steel_ball_ds/`。
2. 将训练并转换好的 `.kmodel` 放入 `/sdcard/steel_ball.kmodel`，在 `k230/main.py` 中实现 `detect_ball_yolo()` 解码并将 `DETECTOR_MODE` 改为 `"yolo"` 即可切换。
