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


def main():
    ensure_dir(SAVE_DIR)
    sensor = Sensor(width=320, height=240)
    sensor.reset()
    sensor.set_framesize(width=320, height=240)
    sensor.set_pixformat(Sensor.RGB565)
    sensor.set_auto_exposure(False, exposure_us=8000)
    sensor.set_auto_whitebal(False)

    Display.init(Display.VIRT, width=320, height=240, fps=30)
    MediaManager.init()
    sensor.run()

    idx = 0
    last_save = time.ticks_ms()
    try:
        while True:
            img = sensor.snapshot()
            now = time.ticks_ms()
            if time.ticks_diff(now, last_save) >= int(CAPTURE_INTERVAL_S * 1000):
                last_save = now
                out_path = "{}/ball_{:05d}.jpg".format(SAVE_DIR, idx)
                img.save(out_path, quality=90)
                idx += 1
            time.sleep_ms(20)
    finally:
        sensor.stop()
        Display.deinit()
        MediaManager.deinit()


if __name__ == "__main__":
    main()
