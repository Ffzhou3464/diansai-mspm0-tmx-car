"""正点原子 K230 实车钢球数据集采集脚本（320x240）。"""

import os
import time
from media.sensor import Sensor
from media.display import Display
from media.media import MediaManager

SAVE_DIR = "/sdcard/steel_ball_ds"
CAPTURE_INTERVAL_S = 0.3


def ensure_dir(path):
    try:
        os.mkdir(path)
    except OSError:
        pass


def _try_call(obj, method_name, *args, **kwargs):
    method = getattr(obj, method_name, None)
    if method is None:
        return
    try:
        method(*args, **kwargs)
    except BaseException as exc:
        print("skip %s:" % method_name, exc)


def main():
    ensure_dir(SAVE_DIR)
    sensor = None
    display_ready = False
    media_ready = False
    try:
        sensor = Sensor(width=320, height=240)
        sensor.reset()
        sensor.set_framesize(width=320, height=240)
        sensor.set_pixformat(Sensor.RGB565)
        _try_call(sensor, "set_auto_exposure", False, exposure_us=8000)
        _try_call(sensor, "set_auto_whitebal", False)

        Display.init(Display.VIRT, width=320, height=240, fps=30)
        display_ready = True
        MediaManager.init()
        media_ready = True
        sensor.run()

        idx = 0
        last_save = time.ticks_ms()
        while True:
            os.exitpoint()
            img = sensor.snapshot()
            now = time.ticks_ms()
            if time.ticks_diff(now, last_save) >= int(CAPTURE_INTERVAL_S * 1000):
                last_save = now
                out_path = "{}/ball_{:05d}.jpg".format(SAVE_DIR, idx)
                img.save(out_path, quality=90)
                idx += 1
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


if __name__ == "__main__":
    main()
