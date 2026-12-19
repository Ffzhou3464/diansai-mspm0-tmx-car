"""正点原子 K230 CanMV 25cm 摆杆钢球检测主程序。"""

import sys
import time
if "/sdcard" not in sys.path:
    sys.path.insert(0, "/sdcard")
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from machine import UART, FPIOA
from vision_core import BeamCalibrator, BallTracker, pack_ball_frame, select_steel_ball_candidate

DETECTOR_MODE = "gray"  # "gray" or "yolo"
BEAM_HALF_LEN_MM = 125.0
ROI = (0, 60, 320, 120)
P_LEFT = (20, 120)
P_CENTER = (160, 120)
P_RIGHT = (300, 120)
DEBUG_DISPLAY = False

GRAY_THRESHOLDS = [(130, 255)]  # 亮钢球灰度阈值，配合哑光黑胶带底抑制背景干扰
YOLO_KMODEL_PATH = "/sdcard/steel_ball.kmodel"


def detect_ball_gray(img, calibrator, prev_pos_mm):
    blobs = img.find_blobs(
        GRAY_THRESHOLDS,
        roi=ROI,
        pixels_threshold=20,
        area_threshold=20,
        merge=True,
    )
    candidates = []
    for b in blobs:
        stats = img.get_statistics(roi=b.rect())
        candidates.append({
            "cx": b.cx(),
            "cy": b.cy(),
            "area": b.pixels(),
            "w": b.w(),
            "h": b.h(),
            "mean_luma": stats.mean(),
        })
    best = select_steel_ball_candidate(candidates, calibrator=calibrator, prev_pos_mm=prev_pos_mm)
    return None if best is None else best["pos_mm"]


def detect_ball_yolo(img, calibrator, prev_pos_mm):
    """CanMV KPU .kmodel 推理骨架，部署模型后填入前处理与 NMS 解码。"""
    _ = (img, calibrator, prev_pos_mm, YOLO_KMODEL_PATH)
    return None


def main():
    fpioa = FPIOA()
    fpioa.set_function(40, FPIOA.UART1_TXD)
    fpioa.set_function(41, FPIOA.UART1_RXD)
    uart = UART(UART.UART1, baudrate=115200, bits=UART.EIGHTBITS, parity=UART.PARITY_NONE, stop=UART.STOPBITS_ONE)

    sensor = Sensor(width=320, height=240)
    sensor.reset()
    sensor.set_framesize(width=320, height=240)
    sensor.set_pixformat(Sensor.GRAYSCALE if DETECTOR_MODE == "gray" else Sensor.RGB565)
    sensor.set_auto_exposure(False, exposure_us=8000)
    sensor.set_auto_whitebal(False)

    if DEBUG_DISPLAY:
        Display.init(Display.ST7701, to_ide=True)
    else:
        Display.init(Display.VIRT, width=320, height=240, fps=60)
    MediaManager.init()
    sensor.run()

    calibrator = BeamCalibrator(P_LEFT, P_RIGHT, center_pt=P_CENTER, half_len_mm=BEAM_HALF_LEN_MM)
    tracker = BallTracker(max_jump_mm=45.0, max_hold_frames=2)
    seq = 0

    try:
        while True:
            try:
                img = sensor.snapshot()
                prev_mm = tracker.last_valid_mm if tracker.has_lock else None
                if DETECTOR_MODE == "yolo":
                    meas_mm = detect_ball_yolo(img, calibrator, prev_mm)
                else:
                    meas_mm = detect_ball_gray(img, calibrator, prev_mm)
                pos_mm, valid = tracker.update(meas_mm)
                frame = pack_ball_frame(pos_mm * 10.0, valid, seq=seq)
                uart.write(frame)
                seq = (seq + 1) & 0xFF
                if DEBUG_DISPLAY:
                    Display.show_image(img)
            except Exception as exc:
                print("vision loop err:", exc)
                time.sleep_ms(20)
    finally:
        sensor.stop()
        Display.deinit()
        MediaManager.deinit()


if __name__ == "__main__":
    main()
