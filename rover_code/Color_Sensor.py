# Color_Sensor.py - TCS3200 washer color sensor
# Pins: S2 = GP20, S3 = GP21, OUT = GP22. S0 -> GND, S1 -> 3V3 (2% scaling).
#
# color_cal2.json (in /Calibration/ or the top level) holds taught samples (made with test06_color_sensor.py):
#   BACKGROUNDS - any name starting with "Floor" or "Lever" (as many as you like:
#                 "Floor", "Floor 2", "Floor 3", ... "Lever")
#   WASHERS     - "Cyan", "Magenta", "Yellow"
# color() returns "Cyan" / "Magenta" / "Yellow" only when:
#   - (only if REQUIRE_STABLE) the reading is STABLE (clear channel the same before
#     and after R,G,B), and
#   - the reading is much closer to that washer than to ANY background
#     (washer distance < RATIO x background distance), and
#   - it's not too far from the washer at all (MAX_DIST), and
#   - it's seen CONFIRM readings in a row (taken back to back inside color()).
# Otherwise None (floor, lever, moving, or not sure).
#
# Reading method (Nov 20, from logs/color_data_*.txt): a hard IRQ times whole periods
# per filter (at least MIN_PERIODS and GATE_US; works at 2 %, 20 % or 100 % scaling). The old time_pulse_us method started timing
# mid-pulse and had 3-12 % noise on R (made the floor look Magenta/Yellow); this one
# is ~0.5 %. Values differ from the old method, so RE-TEACH after updating
# (test06 -> 'teach all'). Samples taught with this method are marked "m": 2.
from machine import Pin
import time
import json
import math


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

CAL_FILE = cal_path("color_cal2.json")
WASHERS = ("Cyan", "Magenta", "Yellow")
METHOD = 2                 # read-method version stored with taught samples

def is_background(name):
    return name.startswith("Floor") or name.startswith("Lever")

def features(rgb):
    """Colour mix (shares of R, G, B) + brightness (log of the total)."""
    total = sum(rgb[:3])
    if total == 0:
        return None
    return [rgb[0] / total, rgb[1] / total, rgb[2] / total, math.log(total)]

def distance(f, ref):
    """Smaller = more alike. The mix decides; brightness only counts a little
    (floor brightness varies +-15 % and overlaps the washers)."""
    d = (f[0] - ref[0]) ** 2 + (f[1] - ref[1]) ** 2 + (f[2] - ref[2]) ** 2
    if len(ref) > 3:                       # older files have no brightness
        d += ColorSensor.BRIGHT_WEIGHT * (f[3] - ref[3]) ** 2
    return d

# ---- edge timer (hard IRQ, no allocation) ----
# The first edge after a filter switch is skipped (the output may still be
# settling), so timing starts at the 2nd rising edge.
_st = [0, 0, 0]                            # edges seen, first timed tick, last tick

def _edge(p):
    t = time.ticks_us()
    n = _st[0]
    if n == 1:
        _st[1] = t
    _st[2] = t
    _st[0] = n + 1


class ColorSensor:
    RATIO = 0.5            # washer must be at least 2x closer than any background
    MAX_DIST = 0.0015      # and at least this close to the washer itself
                           # (measured: magenta-floor 0.003-0.005, magenta on A vs on B
                           #  < 0.0002, magenta half under the sensor 0.002 -> rejected)
    CONFIRM = 2            # same washer this many readings in a row
    BRIGHT_WEIGHT = 0.005  # how much brightness counts vs the colour mix
    STABLE_PCT = 3.0       # clear before/after R,G,B may differ by this much...
    REQUIRE_STABLE = False # ...but color() does NOT require it: while driving, readings
                           # over the washer itself are "moving" too (test26, Nov 20), and
                           # edge readings already fail RATIO. test06 teaching still uses it.
    MIN_PERIODS = 2        # time at least this many full periods per filter...
    GATE_US = 2000         # ...and at least this long (matters at 20/100 % scaling)
    MAX_MS = 60            # give up on a filter after this long (dark / no signal)

    def __init__(self, cal_file=None):
        cal_file = cal_file or CAL_FILE
        self.s2 = Pin(20, Pin.OUT)
        self.s3 = Pin(21, Pin.OUT)
        self.out = Pin(22, Pin.IN)
        self.cal_file = cal_file
        self.seen = None
        self.count = 0
        self.stable = True         # was the last reading taken without moving?
        self.clear = 0             # clear-channel Hz of the last reading
        try:
            with open(cal_file) as f:
                self.cal = json.load(f)
        except (OSError, ValueError):
            self.cal = None
            print("ColorSensor: no", cal_file, "- run test06_color_sensor.py and 'teach all'.")
        if self.cal and any(v.get("m") != METHOD for v in self.cal.values()):
            print("ColorSensor: color_cal2.json was taught with the OLD read method -",
                  "re-teach with test06_color_sensor.py 'teach all'.")

    def _hz(self, s2, s3):
        """Select a filter and return its frequency in Hz (0 = no signal)."""
        self.s2.value(s2); self.s3.value(s3)
        _st[0] = 0
        self.out.irq(trigger=Pin.IRQ_RISING, handler=_edge, hard=True)
        need = self.MIN_PERIODS + 2            # skipped edge + first timed edge + periods
        t0 = time.ticks_ms()
        while time.ticks_diff(time.ticks_ms(), t0) < self.MAX_MS:
            if _st[0] >= need and time.ticks_diff(_st[2], _st[1]) >= self.GATE_US:
                break
        self.out.irq(handler=None)
        n, dt = _st[0], time.ticks_diff(_st[2], _st[1])
        return (n - 2) * 1000000 // dt if n >= 3 and dt > 0 else 0

    def read_rgbc(self):
        """(R, G, B, clear) in Hz. Reads clear before AND after R,G,B and sets
        self.stable = False if they differ by more than STABLE_PCT."""
        c1 = self._hz(1, 0)
        r = self._hz(0, 0)
        g = self._hz(1, 1)
        b = self._hz(0, 1)
        c2 = self._hz(1, 0)
        s = c1 + c2
        self.stable = s > 0 and abs(c1 - c2) * 200 <= self.STABLE_PCT * s
        self.clear = s // 2
        return r, g, b, self.clear

    def read_rgb(self):
        """Raw (R, G, B) in Hz (also sets self.stable / self.clear)."""
        return self.read_rgbc()[:3]

    def classify(self, rgb):
        """(answer, best_washer, washer_dist, best_background, background_dist).
        answer is a washer name or None. No confirmation / stability check here."""
        f = features(rgb)
        if f is None or not self.cal:
            return None, None, None, None, None
        bw, dw, bb, db = None, 99.0, None, 99.0
        for name, entry in self.cal.items():
            d = distance(f, entry["f"])
            if is_background(name):
                if d < db:
                    bb, db = name, d
            elif name in WASHERS and d < dw:
                bw, dw = name, d
        ok = bw is not None and dw < self.MAX_DIST and dw < self.RATIO * db
        return (bw if ok else None), bw, dw, bb, db

    def color(self):
        """Confirmed washer color, or None. When a reading says washer, it is
        re-read STRAIGHT AWAY (CONFIRM readings in a row inside this call), so a
        washer only has to stay under the sensor for CONFIRM readings - not for
        CONFIRM passes of the main loop."""
        first = None
        for _ in range(self.CONFIRM):
            rgb = self.read_rgb()
            answer = self.classify(rgb)[0] if (self.stable or not self.REQUIRE_STABLE) else None
            if answer is None or (first is not None and answer != first):
                self.seen, self.count = None, 0
                return None
            first = answer
        self.seen, self.count = first, self.CONFIRM
        return first
