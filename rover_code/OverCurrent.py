# OverCurrent.py - read the LM393 overcurrent board (VOUT1 -> GP4, VOUT2 -> GP5)
#
# The motors are PWM'd (200 Hz), so motor current - and the board's output -
# comes in PULSES. A jammed motor doesn't hold VOUT high; it makes VOUT high
# for most of every PWM pulse. So this measures WHAT FRACTION OF THE TIME each
# output is tripped over a WINDOW_MS window (edges timed by pin interrupts):
#   normal driving  -> ~0-2 %   (an occasional 2-3 ms blip)
#   jammed / stall  -> ~40-60 % (on for most of each PWM pulse at speed 55)
# Trip = any channel at DUTY or more for a whole window AND at least MARGIN
# above that channel's normal level (BASELINE - learned while driving freely),
# so a single stalled wheel (smaller rise than a whole stalled side) still trips
# without normal driving tripping it.
# The first IGNORE_START_MS after the motors start are ignored (start-up surge).
#
# Use:
#   oc = OverCurrent()
#   oc.calibrate()            # motors STOPPED: learns the "not tripped" level
#   oc.started()              # call when the motors start from a stop
#   if oc.check(): ...        # call often while driving; True = jammed
#   oc.duty                   # last window's fraction per channel, e.g. [0.01, 0.0]
from machine import Pin
import time

class OverCurrent:
    WINDOW_MS = 300
    DUTY = 0.05              # tripped at least this fraction of a window...
    MARGIN = 0.08            # ...and at least this much above normal driving
    IGNORE_START_MS = 400
    LEARN = 0.2              # how fast the normal level follows (per window)

    def __init__(self, pins=(4, 5)):
        self.pins = [Pin(p, Pin.IN, Pin.PULL_UP) for p in pins]
        self.idle = [0] * len(pins)           # active HIGH board: normal = 0
        self.high_ms = [0] * len(pins)
        self.rise = [None] * len(pins)
        self.duty = [0.0] * len(pins)
        self.baseline = [0.0] * len(pins)     # normal-driving duty per channel
        self.win_start = time.ticks_ms()
        self.motion_start = None
        for i, p in enumerate(self.pins):
            p.irq(handler=lambda pin, i=i: self._edge(i, pin),
                  trigger=Pin.IRQ_RISING | Pin.IRQ_FALLING)

    def _edge(self, i, pin):
        now = time.ticks_ms()
        if pin.value() != self.idle[i]:
            if self.rise[i] is None:
                self.rise[i] = now
        elif self.rise[i] is not None:
            self.high_ms[i] += time.ticks_diff(now, self.rise[i])
            self.rise[i] = None

    def calibrate(self):
        """Motors stopped: whatever the outputs read now = not tripped."""
        time.sleep_ms(50)
        self.idle = [p.value() for p in self.pins]
        self.reset()
        return self.idle

    def reset(self):
        now = time.ticks_ms()
        self.win_start = now
        for i, p in enumerate(self.pins):
            self.high_ms[i] = 0
            self.rise[i] = now if p.value() != self.idle[i] else None

    def started(self):
        """Motors just started from a stop."""
        self.motion_start = time.ticks_ms()
        self.reset()

    def stopped(self):
        self.motion_start = None
        self.reset()

    def check(self):
        """Call often while driving. True once a full window is >= DUTY tripped."""
        now = time.ticks_ms()
        el = time.ticks_diff(now, self.win_start)
        if el < self.WINDOW_MS:
            return False
        for i in range(len(self.pins)):
            h = self.high_ms[i]
            if self.rise[i] is not None:
                h += time.ticks_diff(now, self.rise[i])
            self.duty[i] = h / el
        self.reset()
        if self.motion_start is not None and time.ticks_diff(now, self.motion_start) < self.IGNORE_START_MS:
            return False
        jam = False
        for i, d in enumerate(self.duty):
            if d >= self.DUTY and d >= self.baseline[i] + self.MARGIN:
                jam = True
            else:                                 # normal window: learn from it
                self.baseline[i] += self.LEARN * (d - self.baseline[i])
        return jam