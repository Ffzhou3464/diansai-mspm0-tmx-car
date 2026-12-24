"""正点原子 K230 CanMV 25cm 摆杆钢球检测主程序。"""

import os
import sys
import time
if "/sdcard" not in sys.path:
    sys.path.insert(0, "/sdcard")
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager
from machine import UART, FPIOA
from vision_core import (
    BeamCalibrator,
    BallTracker,
    compute_adaptive_gray_threshold,
    load_beam_calibration,
    pack_ball_frame,
    select_steel_ball_candidate,
)

DETECTOR_MODE = "gray"  # "gray" or "yolo"
BEAM_HALF_LEN_MM = 125.0
ROI = (0, 60, 320, 120)
P_LEFT = (20, 120)
P_CENTER = (160, 120)
P_RIGHT = (300, 120)
CAL_JSON_PATH = "/sdcard/beam_cal.json"
DEBUG_DISPLAY = False
LCD_WIDTH = 640
LCD_HEIGHT = 480

AUTO_GRAY_THRESHOLD = True
AUTO_THR_UPDATE_FRAMES = 10
GRAY_THRESHOLDS = [(130, 255)]  # 亮钢球灰度阈值，配合哑光黑胶带底抑制背景干扰
YOLO_KMODEL_PATH = "/sdcard/steel_ball.kmodel"


def _try_call(obj, method_name, *args, **kwargs):
    """部分 K230 摄像头固件（如 GC2093）不支持自动曝光/白平衡接口，存在且可用时再调用。"""
    method = getattr(obj, method_name, None)
    if method is None:
        return
    try:
        method(*args, **kwargs)
    except BaseException as exc:
        print("skip %s:" % method_name, exc)


def detect_ball_gray(img, calibrator, prev_pos_mm, roi=ROI, thresholds=GRAY_THRESHOLDS):
    blobs = img.find_blobs(
        thresholds,
        roi=roi,
        pixels_threshold=20,
        area_threshold=20,
        merge=True,
    )
    candidates = []
    for b in blobs:
        w = b.w()
        h = b.h()
        area = b.pixels()
        # Geometry pre-filter avoids expensive per-blob statistics on glare strips/noise.
        if area < 20 or area > 2500 or w <= 0 or h <= 0:
            continue
        aspect = (w / h) if w >= h else (h / w)
        if aspect > 1.6 or (area / (w * h)) < 0.45:
            continue
        stats = img.get_statistics(roi=b.rect())
        candidates.append({
            "cx": b.cx(),
            "cy": b.cy(),
            "area": area,
            "w": w,
            "h": h,
            "mean_luma": stats.mean(),
        })
    best = select_steel_ball_candidate(candidates, calibrator=calibrator, prev_pos_mm=prev_pos_mm)
    return best


def detect_ball_yolo(img, calibrator, prev_pos_mm):
    """CanMV KPU .kmodel 推理骨架，部署模型后填入前处理与 NMS 解码。"""
    _ = (img, calibrator, prev_pos_mm, YOLO_KMODEL_PATH)
    return None


def main():
    sensor = None
    uart = None
    display_ready = False
    media_ready = False
    try:
        fpioa = FPIOA()
        fpioa.set_function(40, FPIOA.UART1_TXD)
        fpioa.set_function(41, FPIOA.UART1_RXD)
        uart = UART(
            UART.UART1,
            baudrate=115200,
            bits=UART.EIGHTBITS,
            parity=UART.PARITY_NONE,
            stop=UART.STOPBITS_ONE,
        )

        sensor = Sensor(width=320, height=240)
        sensor.reset()
        sensor.set_framesize(width=320, height=240)
        sensor.set_pixformat(Sensor.GRAYSCALE if DETECTOR_MODE == "gray" else Sensor.RGB565)
        _try_call(sensor, "set_auto_exposure", False, exposure_us=8000)
        _try_call(sensor, "set_auto_whitebal", False)

        if DEBUG_DISPLAY:
            Display.init(Display.ST7701, width=LCD_WIDTH, height=LCD_HEIGHT, fps=60, to_ide=True)
        else:
            Display.init(Display.VIRT, width=320, height=240, fps=60)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()

        cal_cfg = load_beam_calibration(
            CAL_JSON_PATH,
            {
                "roi": ROI,
                "p_left": P_LEFT,
                "p_center": P_CENTER,
                "p_right": P_RIGHT,
                "half_len_mm": BEAM_HALF_LEN_MM,
                "gray_low": GRAY_THRESHOLDS[0][0],
            },
        )
        active_roi = cal_cfg["roi"]
        p_left = cal_cfg["p_left"]
        p_center = cal_cfg["p_center"]
        p_right = cal_cfg["p_right"]
        thresholds = [(cal_cfg["gray_low"], 255)]

        calibrator = BeamCalibrator(
            p_left, p_right, center_pt=p_center, half_len_mm=cal_cfg["half_len_mm"]
        )
        tracker = BallTracker(max_jump_mm=45.0, max_hold_frames=2)
        seq = 0
        frame_idx = 0

        while True:
            os.exitpoint()
            try:
                img = sensor.snapshot()
                if DETECTOR_MODE == "gray" and AUTO_GRAY_THRESHOLD and (frame_idx % AUTO_THR_UPDATE_FRAMES == 0):
                    bg_stats = img.get_statistics(roi=active_roi)
                    thr_low = compute_adaptive_gray_threshold(bg_stats.median())
                    thresholds = [(thr_low, 255)]
                frame_idx += 1
                prev_mm = tracker.last_valid_mm if tracker.has_lock else None
                if DETECTOR_MODE == "yolo":
                    best = detect_ball_yolo(img, calibrator, prev_mm)
                else:
                    best = detect_ball_gray(img, calibrator, prev_mm, roi=active_roi, thresholds=thresholds)
                meas_mm = None if best is None else best["pos_mm"]
                pos_mm, valid = tracker.update(meas_mm)
                frame = pack_ball_frame(pos_mm * 10.0, valid, seq=seq)
                uart.write(frame)
                seq = (seq + 1) & 0xFF
                if DEBUG_DISPLAY:
                    img.draw_rectangle(active_roi[0], active_roi[1], active_roi[2], active_roi[3], color=(255, 255, 0))
                    img.draw_line(p_left[0], p_left[1], p_right[0], p_right[1], color=(0, 255, 0))
                    img.draw_cross(p_center[0], p_center[1], color=(0, 255, 255), size=6)
                    if best is not None:
                        img.draw_cross(int(best["cx"]), int(best["cy"]), color=(255, 0, 0), size=8)
                    Display.show_image(
                        img,
                        x=round((LCD_WIDTH - img.width()) / 2),
                        y=round((LCD_HEIGHT - img.height()) / 2),
                    )
            except KeyboardInterrupt:
                raise
            except Exception as exc:
                print("vision loop err:", exc)
                time.sleep_ms(20)
    except KeyboardInterrupt:
        pass
    finally:
        if sensor is not None:
            try:
                sensor.stop()
            except BaseException as exc:
                print("sensor.stop err:", exc)
        if display_ready:
            try:
                Display.deinit()
            except BaseException as exc:
                print("Display.deinit err:", exc)
        try:
            os.exitpoint(os.EXITPOINT_ENABLE_SLEEP)
            time.sleep_ms(100)
        except BaseException:
            pass
        if media_ready:
            try:
                MediaManager.deinit()
            except BaseException as exc:
                print("MediaManager.deinit err:", exc)
        if uart is not None:
            try:
                uart.deinit()
            except BaseException:
                pass


if __name__ == "__main__":
    main()
