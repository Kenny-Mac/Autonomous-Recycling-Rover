# TT_Motors.py - 4 TT motors on YOUR two MOSFET H-bridges (4N25 opto inputs)
# Left pair = left bridge, right pair = right bridge.
#
# Wiring (one opto LED per direction, each opto switches one diagonal pair):
#   GP0 -> left  bridge FORWARD  opto (via its LED resistor)
#   GP1 -> left  bridge REVERSE  opto
#   GP2 -> right bridge FORWARD  opto
#   GP3 -> right bridge REVERSE  opto
#   Opto LED cathodes -> Pico GND.  Bridges powered from 5 V (or the 9.6 V battery:
#   set SUPPLY_V below - it changes MAX_SPEED).
#   Pico pin HIGH = opto ON = that diagonal ON. Both LOW = coast (all FETs off).
#
# SAFETY - this bridge has no built-in protection (the L298N did):
#   * FORWARD and REVERSE of the same bridge are NEVER on together
#     (that would short the battery through the MOSFETs). _drive() refuses it.
#   * Changing direction: both sides go OFF for DEAD_MS first, so the slow
#     opto + gate pull-ups fully turn the old diagonal off before the new one starts.
#   * Speed = PWM on the active direction pin only; the other pin is held at 0.
#
# Same commands as before: forward(), backward(), turn_left(), turn_right(),
# stop(), nudge() - main.py, demo.py and the tests don't change.
# Backup of the L298N version: TT_Motors_L298N.py
#
# DEAD RECKONING (no wheel encoders): every motor command is timed, and
# distance/turn = time x speed x a calibrated rate. pose() -> (x mm, y mm, heading deg)
#   start = (0, 0, 0). +y = forward at the start, +x = right, heading + = left (CCW).
# Calibrate the three rates with test19_odometry_cal.py. Drift grows with every
# turn, so main.py re-anchors the pose each time it is back at the bucket.
from machine import Pin, PWM
import time
import math

PINS = (0, 1, 2, 3)      # left fwd, left rev, right fwd, right rev

class TTMotors:
    FREQ = 200           # PWM Hz. Keep it low: 4N25 optos are slow (tens of us)
    KICK_MS = 150        # full power this long when starting / changing direction
    DEAD_MS = 10         # all-off gap before any direction change
    REVERSE = False      # True = swap forward/back in code (or swap motor wires)

    # Trim: (left, right) multipliers to drive straight. RAISE the slow side.
    TRIM_FORWARD = (1.0, 1.0)
    TRIM_BACKWARD = (1.0, 1.0)

    # Dead-reckoning rates (per % of speed). CALIBRATE with test19_odometry_cal.py
    FWD_MM_S_PER_PCT = 4.35      # forward:  mm per second per %  (measured Nov 20: 226 mm/s at 55 %)
    BACK_MM_S_PER_PCT = 4.09     # backward (measured Nov 20: 165 mm/s at 45 %)
    TURN_DEG_S_PER_PCT = 0.78   # turning in place, once spinning: deg per second per %.
    TURN_START_MS = 30          # ...and the first 30 ms of a turn don't count (spin-up).
                                # Nov 21: 0.68 with no spin-up time fit 15 deg steps (test29) but
                                # 90 deg turns at 100 % overshot ~10-12 % (test31); ~78 deg/s also
                                # matches test28 and the IR circles. Same time for a 15 deg step,
                                # less for long turns. Re-check: test29 / test31.
    TURN_KICK_MS = 100           # shorter kick for turns (150 ms at full = ~65 deg overshoot)

    SUPPLY_V = 5.0       # what powers the H-bridges: 5.0 (5 V rail) or 9.6 (battery direct)
    MIN_SPEED = 35       # % - lowest that still turns the wheels (find it with test21)
    # % cap: keep the AVERAGE motor voltage near the TT motors' 6 V rating.
    #   5 V supply  -> 100 % (5 V is already under 6 V)
    #   9.6 V supply -> 65 % (9.6 x 0.65 = about 6.2 V)
    MAX_SPEED = 100 if SUPPLY_V <= 6 else 65

    def __init__(self):
        self.pwm = [PWM(Pin(p)) for p in PINS]
        for p in self.pwm:
            p.freq(self.FREQ)
            p.duty_u16(0)
        self.dirs_now = (0, 0, 0, 0)
        self.moving = None
        self.x = self.y = self.heading = 0.0
        self._seg = (0, 0, 0, 0)            # what the motors are doing now
        self._seg_pct = 0
        self._seg_t = time.ticks_ms()
        self._turn_t0 = self._seg_t         # when the current turn started

    # ---------- dead reckoning ----------
    def _eff(self, pct):
        return max(self.MIN_SPEED, min(self.MAX_SPEED, pct)) if pct > 0 else 0

    def _integrate(self):
        """Add the motion since the last motor change to the pose."""
        now = time.ticks_ms()
        start = self._seg_t
        self._seg_t = now
        d, p = self._seg, self._seg_pct
        if d in ((0, 1, 1, 0), (1, 0, 0, 1)):  # turning: skip the spin-up time
            spun = time.ticks_add(self._turn_t0, self.TURN_START_MS)
            if time.ticks_diff(spun, start) > 0:
                start = spun
        dt = max(0, time.ticks_diff(now, start)) / 1000
        if p <= 0 or dt <= 0:
            return
        if self.REVERSE:                     # back to the logical direction
            d = (d[1], d[0], d[3], d[2])
        dist = 0.0
        if d == (1, 0, 1, 0):
            dist = self.FWD_MM_S_PER_PCT * p * dt
        elif d == (0, 1, 0, 1):
            dist = -self.BACK_MM_S_PER_PCT * p * dt
        elif d == (0, 1, 1, 0):              # left back, right forward = turn left
            self.heading += self.TURN_DEG_S_PER_PCT * p * dt
        elif d == (1, 0, 0, 1):
            self.heading -= self.TURN_DEG_S_PER_PCT * p * dt
        if dist:
            h = math.radians(self.heading)
            self.x -= dist * math.sin(h)
            self.y += dist * math.cos(h)

    def pose(self):
        """(x mm, y mm, heading deg) right now."""
        self._integrate()
        return self.x, self.y, self.heading

    def set_pose(self, x=0.0, y=0.0, heading=0.0):
        self._integrate()
        self.x, self.y, self.heading = x, y, heading

    def _duty(self, pct):
        if pct > 0:
            pct = max(self.MIN_SPEED, pct)     # never below stall speed
        return int(max(0, min(self.MAX_SPEED, pct)) * 65535 // 100)

    def _drive(self, l_fwd, l_back, r_fwd, r_back, left_pct, right_pct):
        """Set direction (1/0 per pin) and speed for each side - with protection."""
        if (l_fwd and l_back) or (r_fwd and r_back):
            self._all_off()
            raise ValueError("TT_Motors: forward + reverse on one bridge = short circuit, refused")
        new = (l_fwd, l_back, r_fwd, r_back)
        self._integrate()
        old = self.dirs_now
        # a side flipping straight from fwd to rev (or back): dead time first
        flip = (old[0] and new[1]) or (old[1] and new[0]) or (old[2] and new[3]) or (old[3] and new[2])
        if flip:
            self._all_off()
            time.sleep_ms(self.DEAD_MS)
        levels = (l_fwd * left_pct, l_back * left_pct, r_fwd * right_pct, r_back * right_pct)
        # turn pins OFF before turning others ON
        for i in range(4):
            if not new[i]:
                self.pwm[i].duty_u16(0)
        for i in range(4):
            if new[i]:
                self.pwm[i].duty_u16(self._duty(levels[i]))
        if new != old and new in ((0, 1, 1, 0), (1, 0, 0, 1)):
            self._turn_t0 = time.ticks_ms()   # a turn starts now (kick included)
        self.dirs_now = new
        on = [self._eff(v) for v in (left_pct, right_pct)]
        self._seg = new
        self._seg_pct = (on[0] + on[1]) / 2 if any(new) else 0

    def _all_off(self):
        self._integrate()
        self._seg, self._seg_pct = (0, 0, 0, 0), 0
        for p in self.pwm:
            p.duty_u16(0)
        self.dirs_now = (0, 0, 0, 0)

    def _go(self, dirs, speed, trim=(1.0, 1.0), kick_ms=None):
        """Kick-start at MAX when starting or changing direction, then settle."""
        if self.REVERSE:
            dirs = (dirs[1], dirs[0], dirs[3], dirs[2])
        left, right = speed * trim[0], speed * trim[1]
        kick = self.KICK_MS if kick_ms is None else kick_ms
        if self.moving != dirs and speed < self.MAX_SPEED and kick > 0:
            self._drive(*dirs, self.MAX_SPEED * trim[0], self.MAX_SPEED * trim[1])
            time.sleep_ms(kick)
        self._drive(*dirs, left, right)
        self.moving = dirs

    def forward(self, speed=60):
        self._go((1, 0, 1, 0), speed, self.TRIM_FORWARD)

    def backward(self, speed=60):
        self._go((0, 1, 0, 1), speed, self.TRIM_BACKWARD)

    def turn_left(self, speed=50, kick_ms=None):
        """kick_ms None = TURN_KICK_MS, 0 = no kick (tiny turns)."""
        self._go((0, 1, 1, 0), speed, kick_ms=self.TURN_KICK_MS if kick_ms is None else kick_ms)

    def turn_right(self, speed=50, kick_ms=None):
        self._go((1, 0, 0, 1), speed, kick_ms=self.TURN_KICK_MS if kick_ms is None else kick_ms)

    def nudge(self, speed, ms):
        """Short forward burst, then stop."""
        dirs = (0, 1, 0, 1) if self.REVERSE else (1, 0, 1, 0)
        t = self.TRIM_FORWARD
        self._drive(*dirs, speed * t[0], speed * t[1])
        time.sleep_ms(ms)
        self.stop()

    def stop(self):
        self._all_off()                           # coast: every MOSFET off
        self.moving = None