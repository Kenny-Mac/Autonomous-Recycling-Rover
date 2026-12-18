# Ultrasonic.py - HC-SR04 distance sensor
#   Front: TRIG GP6,  ECHO GP7   (1k / 2k divider on ECHO)
#   Back:  TRIG GP28, ECHO GP17  (1k / 2k divider on ECHO)
# Datasheet range 20 mm - 4 m. Below ~20 mm the reading is not reliable.
#
# distance_mm():
#   - takes SAMPLES pings and uses the MEDIAN (one bad echo can't fool it)
#   - converts echo time to mm with this sensor's calibration from us_cal.json
#     (/Calibration/ or top level, made by test13_ultrasonic_cal.py): mm = scale * echo_us + offset.
#     Without the file: speed of sound only (scale 0.1715, offset 0).
#   - None = no echo (nothing within MAX_MM).
from machine import Pin, time_pulse_us
import time
import json


def cal_path(name):
    """Where a calibration file lives: /Calibration/ first, then the top level.
    New files go in /Calibration/ if that folder exists."""
    import os
    for d in ("/Calibration/", "/"):
        try:
            os.stat(d + name)
            return d + name
        except OSError:
            pass
    try:
        os.stat("/Calibration")
        return "/Calibration/" + name
    except OSError:
        return "/" + name

CAL_FILE = cal_path("us_cal.json")

def _load_cal():
    try:
        with open(CAL_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}

class Ultrasonic:
    SAMPLES = 3          # pings per reading (median)
    GAP_MS = 15          # pause between pings so old echoes die out
    MAX_MM = 2000        # ignore anything farther (keeps each ping short)

    def __init__(self, trig, echo):
        self.trig = Pin(trig, Pin.OUT, value=0)
        self.echo = Pin(echo, Pin.IN)
        self.key = str(trig)
        self.scale, self.offset = 0.1715, 0.0           # 343 m/s, there and back
        c = _load_cal().get(self.key)
        if c:
            self.scale, self.offset = c["scale"], c["offset"]
        self.timeout_us = int(self.MAX_MM / 0.1715) + 1000

    def ping_us(self):
        """One raw echo time in microseconds, or -1 if no echo."""
        self.trig.value(0)
        time.sleep_us(2)
        self.trig.value(1)
        time.sleep_us(10)
        self.trig.value(0)
        t = time_pulse_us(self.echo, 1, self.timeout_us)
        return t if t > 0 else -1

    def median_us(self, n=None):
        n = n or self.SAMPLES
        vals = []
        for i in range(n):
            t = self.ping_us()
            if t > 0:
                vals.append(t)
            if i < n - 1:
                time.sleep_ms(self.GAP_MS)
        if len(vals) * 2 <= n:           # most pings got no echo
            return -1
        vals.sort()
        return vals[len(vals) // 2]

    def to_mm(self, us):
        return int(self.scale * us + self.offset)

    def distance_mm(self):
        """Calibrated distance in mm (median of SAMPLES pings), or None."""
        t = self.median_us()
        return None if t < 0 else max(0, self.to_mm(t))