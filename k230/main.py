"""正点原子 K230 CanMV 25cm 摆杆钢球检测主程序（纯传统视觉，无 YOLO）。"""

import os
import sys
import time

if "/sdcard" not in sys.path:
    # 将 SD 卡目录加入模块搜索路径，确保上电自动运行脚本时能加载 vision_core。
    sys.path.insert(0, "/sdcard")

from media.sensor import Sensor  # 新版 K230 摄像头接口，避免混用旧版 OpenMV API。
from media.display import Display  # 新版 K230 显示输出管理，支持 VIRT/LCD 切换。
from media.media import MediaManager  # 统一管理图像缓冲与硬件媒体内存。
from machine import UART, FPIOA  # 通过 FPIOA 复用 IO40/IO41 为 UART1 与天猛星通信。
from vision_core import (
    BallTracker,
    BeamCalibrator,
    compute_adaptive_gray_threshold,
    compute_beam_bg_roi,
    compute_subpixel_centroid,
    load_beam_calibration,
    pack_ball_frame,
    sample_beam_surround_luma,
    select_steel_ball_candidate,
)

# 固定几何与算法参数放在主循环外，减少运行时内存分配和抖动。
IMG_WIDTH = 320
IMG_HEIGHT = 240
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
BG_HALF_BAND_PX = 12
MAX_SURROUND_LUMA = 150.0
GRAY_THRESHOLDS = [(130, 255)]  # 亮钢球灰度初始阈值，配合哑光黑胶带抑制背景干扰。
SUBPIXEL_MAX_DIM = 48


def _try_call(obj, method_name, *args, **kwargs):
    """部分 K230 传感器固件不支持手动曝光/白平衡接口，仅在可用时调用。"""
    method = getattr(obj, method_name, None)
    if method is None:
        return
    try:
        method(*args, **kwargs)
    except BaseException as exc:
        print("skip %s:" % method_name, exc)


def _stat_val(stats, name):
    """兼容不同 CanMV 固件版本中统计值为方法或属性的情况。"""
    attr = getattr(stats, name, None)
    if attr is None:
        return None
    return attr() if callable(attr) else attr


def detect_ball_gray(img, calibrator, prev_pos_mm, roi, thresholds, thr_low):
    """在黑胶带摆杆区域内提取亮钢球候选，执行周围暗环对比度校验与亚像素质心。"""
    blobs = img.find_blobs(
        thresholds,
        roi=roi,
        pixels_threshold=20,
        area_threshold=20,
        merge=True,
    )
    img_w = img.width()
    img_h = img.height()
    floor_luma = max(0, int(thr_low) - 15)
    candidates = []
    for b in blobs:
        w = b.w()
        h = b.h()
        area = b.pixels()
        # 先用面积、长宽比和填充率初筛，容忍钢球月牙高光同时剔除细长反光条。
        if area < 20 or area > 2500 or w <= 0 or h <= 0:
            continue
        aspect = (w / h) if w >= h else (h / w)
        if aspect > 1.8 or (area / (w * h)) < 0.38:
            continue
        # 沿摆杆轴线采样斑块外侧背景亮度，白地反光点四周明亮可直接拒识，减少无效统计。
        surround_luma = sample_beam_surround_luma(
            img.get_pixel,
            b.cx(),
            b.cy(),
            max(w, h) * 0.5,
            calibrator,
            img_w,
            img_h,
        )
        if surround_luma > MAX_SURROUND_LUMA:
            continue
        stats = img.get_statistics(roi=b.rect())
        mean_luma = _stat_val(stats, "mean")
        if mean_luma is None:
            continue
        # 对正常尺寸候选计算灰度加权亚像素质心，降低 1 px 整数跳变引起的微分噪声。
        if w <= SUBPIXEL_MAX_DIM and h <= SUBPIXEL_MAX_DIM:
            cx_sub, cy_sub = compute_subpixel_centroid(
                img.get_pixel,
                b.rect(),
                floor_luma,
                img_w,
                img_h,
            )
        else:
            cx_sub, cy_sub = float(b.cx()), float(b.cy())
        candidates.append({
            "cx": cx_sub,
            "cy": cy_sub,
            "area": area,
            "w": w,
            "h": h,
            "mean_luma": mean_luma,
            "surround_luma": surround_luma,
        })
    return select_steel_ball_candidate(
        candidates,
        calibrator=calibrator,
        prev_pos_mm=prev_pos_mm,
    )


def main():
    sensor = None
    uart = None
    display_ready = False
    media_ready = False
    try:
        # 1. 初始化 UART1（IO40 TX / IO41 RX，115200 8N1），对接天猛星 UART2。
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

        # 2. 初始化摄像头为 320x240 灰度图，降低带宽与功耗并稳定曝光。
        sensor = Sensor(width=IMG_WIDTH, height=IMG_HEIGHT)
        sensor.reset()  # 复位传感器，清除上一次运行残留的分辨率或像素格式状态。
        sensor.set_framesize(width=IMG_WIDTH, height=IMG_HEIGHT)
        sensor.set_pixformat(Sensor.GRAYSCALE)
        _try_call(sensor, "set_auto_exposure", False, exposure_us=8000)
        _try_call(sensor, "set_auto_whitebal", False)

        # 3. 调试模式输出到 LCD+IDE，实战闭环使用 VIRT 减少显示拷贝开销。
        if DEBUG_DISPLAY:
            Display.init(Display.ST7701, width=LCD_WIDTH, height=LCD_HEIGHT, fps=60, to_ide=True)
        else:
            Display.init(Display.VIRT, width=IMG_WIDTH, height=IMG_HEIGHT, fps=60)
        display_ready = True

        # 4. 启动媒体管理器和摄像头采集流。
        MediaManager.init()
        media_ready = True
        sensor.run()

        # 5. 加载标定并预先计算窄带背景采样区域，避开大面积白地反光污染阈值。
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
        bg_roi = compute_beam_bg_roi(
            p_left,
            p_right,
            img_w=IMG_WIDTH,
            img_h=IMG_HEIGHT,
            half_band_px=BG_HALF_BAND_PX,
        )
        thr_low = int(cal_cfg["gray_low"])
        thresholds = [(thr_low, 255)]

        calibrator = BeamCalibrator(
            p_left,
            p_right,
            center_pt=p_center,
            half_len_mm=cal_cfg["half_len_mm"],
        )
        tracker = BallTracker(
            max_jump_mm=45.0,
            max_hold_frames=2,
            half_len_mm=cal_cfg["half_len_mm"],
        )
        seq = 0
        frame_idx = 0
        last_ticks_ms = time.ticks_ms()
        fps_start_ms = last_ticks_ms
        fps_frames = 0
        fps_text = "FPS: 0.0"

        while True:
            os.exitpoint()
            try:
                # 6. 采集单帧并计算实际帧间时间 dt，供 alpha-beta 预测跟踪使用。
                img = sensor.snapshot()
                now_ms = time.ticks_ms()
                dt_ms = time.ticks_diff(now_ms, last_ticks_ms)
                last_ticks_ms = now_ms
                dt_s = (dt_ms * 0.001) if dt_ms > 0 else (1.0 / 60.0)

                # 7. 低频更新窄带背景阈值；优先取下四分位数 lq 进一步抗白底污染。
                if AUTO_GRAY_THRESHOLD and (frame_idx % AUTO_THR_UPDATE_FRAMES == 0):
                    bg_stats = img.get_statistics(roi=bg_roi)
                    bg_val = _stat_val(bg_stats, "lq")
                    if bg_val is None:
                        bg_val = _stat_val(bg_stats, "median")
                    if bg_val is not None:
                        thr_low = compute_adaptive_gray_threshold(bg_val)
                        thresholds = [(thr_low, 255)]
                frame_idx += 1

                # 8. 检测钢球并经 alpha-beta 滤波器平滑与短丢帧预测后封装 8B 串口帧。
                prev_mm = tracker.last_valid_mm if tracker.has_lock else None
                best = detect_ball_gray(
                    img,
                    calibrator,
                    prev_mm,
                    roi=active_roi,
                    thresholds=thresholds,
                    thr_low=thr_low,
                )
                meas_mm = None if best is None else best["pos_mm"]
                pos_mm, valid = tracker.update(meas_mm, dt_s=dt_s)
                frame = pack_ball_frame(pos_mm * 10.0, valid, seq=seq)
                uart.write(frame)
                seq = (seq + 1) & 0xFF

                # 9. 仅在开启调试显示时绘制标注与 FPS，避免实战闭环降帧。
                if DEBUG_DISPLAY:
                    fps_frames += 1
                    span_ms = time.ticks_diff(now_ms, fps_start_ms)
                    if span_ms >= 500:
                        fps_text = "FPS: %.1f" % (fps_frames * 1000.0 / span_ms)
                        fps_frames = 0
                        fps_start_ms = now_ms
                    img.draw_rectangle(active_roi[0], active_roi[1], active_roi[2], active_roi[3], color=255)
                    img.draw_rectangle(bg_roi[0], bg_roi[1], bg_roi[2], bg_roi[3], color=180)
                    img.draw_line(p_left[0], p_left[1], p_right[0], p_right[1], color=255)
                    img.draw_cross(p_center[0], p_center[1], color=255, size=6)
                    if best is not None:
                        img.draw_cross(int(round(best["cx"])), int(round(best["cy"])), color=255, size=8)
                    img.draw_string(4, 4, fps_text, color=255, size=16)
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
        print("用户停止程序")
    except BaseException as exc:
        print("vision fatal err:", exc)
    finally:
        # 10. 按逆序释放硬件资源，防止下次启动提示摄像头或媒体内存被占用。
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
