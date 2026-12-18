# Reflectance.py - QRE1113 line sensors
# Front = GP15 (QD), Back = GP27 (QA). Mount 1-3 mm above the floor, square, shrouded.
#
# Two kinds of board:
#   QD (digital: has a capacitor + "221" resistor) - charge the output, time how
#      long it takes to drop LOW (machine.time_pulse_us, 1 us resolution). More
#      reflected light = faster. TIMEOUT_US = nothing seen.
#   QA (analog: "10K" pull-up, no capacitor) - output is a VOLTAGE. Read with the
#      ADC only. NEVER use the charge method on a QA: driving its output HIGH has
#      no current limit and burns out the sensor. QA must be on an ADC pin
#      (GP26/27/28) and powered from 3V3. List its pin in ANALOG_PINS.
#      Each reading = average of ADC_N samples over ~5 ms (one 200 Hz motor-PWM
#      period), scaled 0-3000 like the digital one: more light = lower number.
#
# Thresholds come from refl_cal.json (in /Calibration/ or the top level), made by
# test12_reflect_cal.py: per sensor an ENTER threshold ("threshold"), an EXIT
# threshold ("exit", hysteresis) and which side the border is on. Without the file
# it falls back to "border = 300 or less".
#
# on_border(): median of SAMPLES readings must pass ENTER, CONFIRM times in a row
# (re-read straight away, so no extra loop delay); once on the border it stays
# there until a reading passes EXIT. One odd reading can't trigger a turn.
#
# Nov 20 (logs/reflect_data_1.txt): the old Python polling loop read 10-40 % high
# with outliers; values changed, so RE-CALIBRATE with test12 after updating.
#
# Use:
#   front = Reflectance(15)
#   if front.on_border(): ...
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

CAL_FILE = cal_path("refl_cal.json")
METHOD = 2               # read-method version stored by test12

ANALOG_PINS = (27,)      # BACK sensor is a QA (analog) board - read with the ADC only

def _load_cal():
    try:
        with open(CAL_FILE) as f:
            return json.load(f)
    except (OSError, ValueError):
        return {}

class Reflectance:
    TIMEOUT_US = 3000
    CHARGE_US = 10
    SAMPLES = 3          # median of this many readings
    CONFIRM = 2          # border readings in a row needed to report the border
    ADC_N = 8            # QA: ADC samples averaged per reading...
    ADC_GAP_US = 600     # ...this far apart (8 x 600 us ~ one motor-PWM period)

    def __init__(self, pin, border_max_us=300):
        self.pin_num = pin
        self.border_max_us = border_max_us   # ENTER threshold (name kept for older code)
        self.exit_us = border_max_us         # EXIT threshold (hysteresis)
        self.border_low = True               # True = border reads LOWER than floor
        self.state = False                   # currently on the border?
        self.adc = None
        if pin in ANALOG_PINS:
            if pin not in (26, 27, 28):
                raise ValueError("QA (analog) sensor must be on GP26, GP27 or GP28")
            from machine import ADC
            Pin(pin, Pin.IN)                 # never driven
            self.adc = ADC(Pin(pin))
        c = _load_cal().get(str(pin))
        if c:
            self.border_max_us = c["threshold"]
            self.exit_us = c.get("exit", self.border_max_us)
            self.border_low = c.get("border_low", True)
            if c.get("m") != METHOD:
                print("Reflectance GP%d: refl_cal.json is from the OLD read method -"
                      " re-run test12_reflect_cal.py" % pin)

    def read_once(self):
        if self.adc is not None:             # QA: just read the voltage (averaged)
            s = 0
            for _ in range(self.ADC_N):
                s += self.adc.read_u16()
                time.sleep_us(self.ADC_GAP_US)
            return (s // self.ADC_N) * 3000 // 65535
        p = Pin(self.pin_num, Pin.OUT, value=1)
        time.sleep_us(self.CHARGE_US)
        p.init(Pin.IN)
        t = time_pulse_us(p, 1, self.TIMEOUT_US)
        if t == -2:                          # already LOW when timing started = very bright
            return 0
        if t < 0:                            # still HIGH at timeout = nothing seen
            return self.TIMEOUT_US
        return t

    def read_us(self):
        """Median of SAMPLES readings (us for QD, 0-3000 scale for QA)."""
        r = sorted(self.read_once() for _ in range(self.SAMPLES))
        return r[len(r) // 2]

    def is_border(self, us):
        """Single-reading test against the ENTER threshold (no hysteresis)."""
        return us <= self.border_max_us if self.border_low else us >= self.border_max_us

    def _is_floor(self, us):
        return us > self.exit_us if self.border_low else us < self.exit_us

    def on_border(self):
        """True when the sensor is over the border (confirmed, with hysteresis)."""
        if self.state:
            if self._is_floor(self.read_us()):
                self.state = False
            return self.state
        for _ in range(self.CONFIRM):
            if not self.is_border(self.read_us()):
                return False
        self.state = True
        return True
