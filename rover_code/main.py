# main.py - Autonomous Recycling Rover: full mission
#
# Remote POWER     : start / stop the full mission
# Remote FUNC/STOP : FUNCTIONALITY TEST - pick up ONE washer of the target color,
#                    come back, dump it in the bucket behind the start spot, stop.
#                    Press FUNC/STOP (or POWER) again to stop early.
# Remote 1, 2, 3   : target Cyan / Magenta / Yellow (also picks that bin's beacon)
#
# START POSITION: back of the rover toward its bucket, square to it (parallel to
#   the bucket face). The start spot is remembered - the rover comes back to it.
#
# RGB LED: target color. Blinking = stopped, solid = running,
#          target color / White alternating = functionality test running.
#          White flashes = washer picked up / dumped, red flashes = overcurrent.
#
# SEARCH (zigzag)
#   Drive forward slowly, reading the color sensor.
#   Front reflectance on the silver border -> back up, turn < 180 deg
#       (alternating left / right, so the path zigzags across the field).
#   Front ultrasonic <= 100 mm -> back up, wait until the object moves, carry on.
#   Target washer under the color sensor -> magnet, arm into the bin.
#
# DELIVER (after WASHERS_PER_TRIP washers)
#   The IR BEACON and the remembered START SPOT work together:
#   0. At the start: a short sweep learns where the beacon is when the rover is
#      square to its bucket (also proves the beacon code for the target is right).
#   1. RETURN: dead reckoning (TT_Motors.pose) to LINEUP_MM in front of the start spot.
#   2. LINE UP ON THE BEACON: sweep +/- BEACON_SWEEP_DEG around where the beacon
#      should be, counting its frames; turn to the MIDDLE of the window where it's
#      heard (stray signal past the cover is too weak to make a window). Backing
#      along that line from 50 cm out fixes heading drift AND sideways error (the
#      beacon is behind the bucket's middle). Not heard -> full beacon survey ->
#      last resort: the start spot + the bucket's ultrasonic echo.
#   3. Reverse toward the bucket, still listening to the beacon. At ~SQUARE_MM:
#      SQUARE UP - small turns each way; the middle of the ultrasonic echo window
#      = parallel to the bucket face.
#   4. Back ultrasonic <= ARRIVE_MM (confirmed) -> ignore it, reverse PUSH_MS more
#      (~30 mm) to hug the bucket -> dump the bin. Position re-anchored here.
#   Drive forward away from the bucket and go back to SEARCH.
#
# ANY TIME THE ROVER REVERSES (except at the bucket)
#   Back ultrasonic <= 20 mm -> pause until the path behind is clear, then carry on.
#   Back reflectance on the border -> stop reversing.
#
# OVERCURRENT (GP4 / GP5 from the LM393 board)
#   Output tripped >= 10% of a 300 ms window and well above normal -> jammed
#   (one stalled wheel is enough):
#   stop, flash red, pause, back off and turn.
#
# Files that must be on the Pico:
#   Color_Sensor.py, Servo.py, Electromagnet.py, TT_Motors.py, IR_Receiver.py,
#   RGB_LED.py, Reflectance.py, Ultrasonic.py, OverCurrent.py, color_cal2.json

from Color_Sensor import ColorSensor
from Servo import Servo
from Electromagnet import Electromagnet
from TT_Motors import TTMotors
from IR_Receiver import IRReceiver
from RGB_LED import RGBLed
from Reflectance import Reflectance
from Ultrasonic import Ultrasonic
from OverCurrent import OverCurrent
from machine import Pin
import time
import math

# ---------------- Remote buttons ----------------
REMOTE_ADDR = 0x00
BTN_POWER = 0x45
BTN_FUNC = 0x47          # FUNC/STOP (check with test05_ir_receiver.py if it doesn't react)
BTN_OC_TEST = 0x4A       # button 9: overcurrent board check (rover stopped, WHEELS LIFTED) -
                         # see oc_test(). 0x4A = "9" on the usual Elegoo remote
BTN_COLOR = {0x0C: "Cyan",       # button 1
             0x18: "Magenta",    # button 2
             0x5E: "Yellow"}     # button 3

# ---------------- Beacons ----------------
# From your beacon test: address 0x55, commands 0x00 / 0x3F / 0xC5.
# NOT confirmed which bin is which - check and fix this table.
BEACON_ADDR = 0x55
BEACON_CMD = {"Cyan": 0x00, "Magenta": 0x3F, "Yellow": 0xC5}

# ---------------- Settings: driving ----------------
DRIVE_SPEED = 38         # % normal driving speed (TT_Motors keeps it >= MIN_SPEED). Was 55;
                         # Nov 21: slowed to the search speed the user liked in test26/33
SEARCH_SPEED = 38        # % while looking for washers (~155 mm/s). Nov 20 test26: the
                         # color sensor gets 3 washer readings at 35-45 %, only 2 at 55 %
                         # (2 = CONFIRM, no slack). Was 45: mission 3 (Nov 21) drove past
                         # washers unless held under the sensor. TT_Motors MIN_SPEED = 35.
START_SEARCH_SPEED = 35  # each search starts gently (a washer may be right ahead): this speed
START_KICK_MS = 60       # (= TT_Motors MIN_SPEED) after a SHORT kick (normal start kick 150 ms
START_SLOW_MS = 1500     # at full power lurches the rover) for this long, then SEARCH_SPEED. Nov 21
FRONT_US_EVERY = 4       # search: front ultrasonic every Nth pass (each ping blocks ~45 ms,
                         # the color sensor can't read then). Was every 2nd.
TURN_SPEED = 100         # % for turning in place. Was 75: long turns at 75 % came out 77 %
                         # (left) and 83-104 % (right) of what dead reckoning said - not
                         # repeatable (test31, Nov 21). 100 % steps were within ~5 % both ways.
SQUARE_PULSE_SPEED = 75  # % for square_up's short pulses (SQUARE_PULSE_MS was tuned at 75)
AIM_CHECK_DEG = 30       # after a beacon sweep: re-check +/- this around the beacon in small
AIM_CHECK_MS = 2400      # (accurate) steps, listening this long per step, then aim (see aim_check)
AIM_CHECK_STEP = 7.5     # deg per aim-check step. 15 left the aim on a 15 deg grid when the
                         # beam was only one step wide (weak beacon, test30 Nov 21: "a little left")
BACK_SPEED = 38          # % for backing up (was 45; slowed with DRIVE_SPEED, Nov 21)
TURN_MS_PER_DEG = 3.0    # only a time limit now - turns are measured by dead
                         # reckoning (calibrate TT_Motors with test19_odometry_cal.py)

# ---------------- Settings: border (zigzag) ----------------
BORDER_BACKUP_MS = 400   # reverse this long after the front sensor sees the border
ZIGZAG_TURN_DEG = 90     # turn at the border. Was 120, alternating left / right: full_run_2
BORDER_ALWAYS_LEFT = True  # (Nov 21) ping-ponged 8x in a corner. Now always LEFT (user's call).
                         # If the middle gets missed (it follows the border), try 100-110.

# ---------------- Settings: front ultrasonic ----------------
FRONT_STOP_MM = 200      # something this close ahead -> stop. Was 100: the funnel sticks out
FRONT_CLEAR_MM = 250     # ~11 cm and got hit (Nov 21). Path counts as clear above this.
OBSTACLE_BACKUP_MS = 300 # back off a little before waiting
OBSTACLE_WAIT_MS = 8000  # still blocked after 8 s (e.g. a bucket) -> turn away
OBSTACLE_REPEAT_MS = 4000  # blocked ahead AGAIN within this of the last one clearing -> turn
                           # 90 deg (left) straight away instead of waiting again (Nov 21)
BACKOFF_REAR_MM = 20     # border / obstacle back-offs: pause only for something this close
                         # behind (REAR_STOP_MM 100 trapped it in a corner: rover ahead, bucket behind)

# ---------------- Settings: back ultrasonic ----------------
REAR_STOP_MM = 100       # something this close behind while reversing -> pause. Was 20 (too
REAR_CLEAR_MM = 150      # close for another rover). Behind counts as clear above this (was 40).
                         # Only reverse() uses these (border back-up, drive home) - backing
                         # into the bucket has its own code. Nov 21.
CLEAR_NEAR_MM = 100      # pickup / leaving the bucket: something this close behind or ahead
CLEAR_OK_MM = 150        # (another rover) -> wait until it's beyond CLEAR_OK_MM...
CLEAR_WAIT_MS = 6000     # ...for at most this long (see wait_clear)
REAR_WAIT_MS = 5000      # still blocked after 5 s -> stop reversing and carry on

# ---------------- Settings: delivery ----------------
WASHERS_PER_TRIP = 5     # deliver after this many PICKUP ATTEMPTS (-1 point per washer left on
                         # board). Was 1, then 3; Nov 21: 5, because the magnet sometimes
                         # misses and the rover can't tell - extra tries make up for misses
APPROACH_SPEED = 40      # % reversing toward the bucket
BEACON_LOST_MS = 800     # no beacon frame for this long = lost (beacon sends ~5.6/s)
BEACON_IGNORE_MM = 200   # closer than this to the bucket: keep backing even if the
                         # beacon drops out (it's overhead and can leave the hood's view)
ARRIVE_MM = 30           # bucket this close behind = arrived (HC-SR04 can't read < ~20 mm)...
CONFIRM_MM = 80          # ...only if the reading before was also within this
PUSH_MS = 200            # then ignore the ultrasonic and keep reversing this long
                         # (~30 mm: 3.7 x 40 % = 148 mm/s, measured Nov 20). TUNE
SCAN_STEP_DEG = 20       # full beacon survey: turn this much between listens
SCAN_LISTEN_MS = 1200    # listen this long at each step (beacon ~5.6 frames/s -> ~6 if aimed)
MIN_FRAMES = 2           # best direction must score at least this, or there's no beacon.
                         # Was 3: a weak beacon's ~15-20 deg beam fell between 15 deg sweep
                         # steps and scored 2-2.5 at its edges -> "no beacon" (test30, Nov 21).
                         # With the hood on, off-beam headings score 0, so 2 is still real.
BEACON_SLACK = 1.0       # directions within this of the best score count as "the beacon"
MIN_CONTRAST = 1.5       # best minus the typical (median) score must be at least this; else the beacon
                         # is heard (reflected) from everywhere = no usable direction
BROKEN_WEIGHT = 0.5      # score = clean frames - 0.5 x broken frames (weak/reflected)
AIM_BY_MARK = True       # aim at the LONGEST bit bursts inside the strong run, not its middle.
                         # Hood on (logs/ir_hood_1.txt): frames are a flat 5-6 across a lopsided
                         # ~100 deg beam (middle ~30 deg off near), but the receiver's bit-burst
                         # length peaks where the back faces the beacon (~585 us, ~480 at the edges).
MARK_CONTRAST_US = 40    # frames heard across the whole sweep but bit bursts differ by at least
                         # this -> the burst peak IS a clear direction (tilted hood, ~105 deg beam:
                         # mission 3 had 5.5 everywhere but bursts 524..607 us -> "no direction")
BEACON_GONE_MS = 2500    # backing in: beacon silent this long -> stop and re-sweep
APPROACH_MAX_MS = 12000  # backing in longer than this = something is wrong, try again
BORDER_NEAR_BUCKET_MM = 0   # backing in: the back sensor on the tape with the bucket NOT within
RECENTER_MM = 400            # this -> off course: drive this far forward (toward the middle), then
                             # a full beacon survey and try again (full_run_3, Nov 21). 0 = ANY
                             # crossing: the bucket + beacon are INSIDE the border (tape behind them)
WIDE_DEG = 120           # beacon's strong range wider than this (reflections) AND the start
                         # spot's direction inside it -> they agree: use the start spot's
RESWEEP_DEG = 45         # ...+/- this around the current heading
WANDER_MS = 10000        # beacon not found in a full turn: drive to the border (at most this
                         # long), turn left, survey again - works round the arena (Nov 21;
                         # was a 4 s drive anywhere: full_run_7 took 6 surveys)
BORDER_MOVE_IN_MM = 100  # before a survey: back sensor on the tape -> move this far in first
LEAVE_MS = 700           # drive forward this long after dumping

# ---------------- Settings: return home + square up ----------------
START_MM_DEFAULT = 100   # bucket distance used if nothing is read behind at the start
HOME_TOL_MM = 60         # this close to a dead-reckoning target = there
LINEUP_MM = 350          # line up this far IN FRONT of the start spot. Was 500: with the tilted
                         # hood the beacon is clean to ~50-60 cm from the bucket, gone at 100 cm;
                         # mission 6 heard nothing at ~53 cm. 350 + a 3-15 cm start = ~38-50 cm
HOME_TRUST_MM = 400      # at home: bucket this close behind -> back straight in (no beacon needed)
FIND_DEG = 90            # at home, no bucket echo: sweep +/- this looking for it...
FIND_STEP_DEG = 15       # ...in these steps (the echo shows within ~+/-20 deg of square)
LEARN_START_BEACON = False # True: at the start, sweep +/- START_SWEEP_DEG to CHECK the beacon
START_SWEEP_DEG = 40       # code is right and it's heard (~10 s), then square up again.
                           # False (Nov 21): the rover is placed square at the bucket; the sweep
                           # and square-up only moved it off the spot it records as home
USE_BEACON_OFFSET = False  # True = also use the start sweep's direction as the receiver's
                           # offset. Leave False if reflections make the sweep noisy
BEACON_SWEEP_DEG = 90      # (receiver hears ~+/-45 deg - sweep wide enough to see both edges)
                           # back at the start spot: look for the beacon +/- this...
BEACON_STEP_DEG = 15       # ...in these steps
SQUARE_MM = 150          # square up to the bucket face at about this distance
SQUARE_PULSES = 6        # square-up: check this many small turns each way (6 x 5 = +/-30 deg)...
SQUARE_PULSE_MS = 30     # ...each a short turn burst, ~5 deg (20 ms didn't move it - Nov 20)

# ---------------- Settings: pickup ----------------
USE_BACKUP = True        # creep back before the arm goes down. test33 (Nov 21): stopping on a
                         # washer at SEARCH_SPEED left the magnet 3.5 cm PAST it (3 of 3 passes)
BACKUP_MS = 155          # no-kick creep at CREEP_SPEED (60 % x 4.09 mm/s/% = 245 mm/s, +~30 ms to
                         # get moving). test33 at SEARCH_SPEED 38 (Nov 21): 150 ms -> avg 0.4 cm past,
                         # 160 ms -> avg 1.3 cm short; pass-to-pass scatter +/-1.5 cm (coast + creep
                         # start vary). Magnet grabs a washer up to 2 cm off centre, so that's OK.
CREEP_SPEED = 60         # % for creep_back() - no start kick (the kick alone moves 5+ cm)
USE_CONTINUOUS = True    # pickup: ONE continuous creep back at CREEP_SPEED, reading the color
MAX_CREEP_MS = 180       # never creep longer than this. Mission 11 (slower driving, little coast):
                         # the washer showed late at reading 4 -> 284 ms -> 3 cm too far.
FIND_MAX_MS = 400        # (unused now - was the search limit) sensor while moving (one quick reading each); once the washer shows,
AFTER_SEEN_MS = 50       # stop at max(MAGNET_MS, seen + AFTER_SEEN_MS); not seen in FIND_MAX_MS
                         # (~10 cm) -> stop and pick up there. test33 at 30 cm (Nov 21): 3 of 3
                         # perfect. Replaces the pulse search below (mission 9: 3 standing starts
                         # twisted the rover off the washer).
USE_GUIDED = True        # (only if USE_CONTINUOUS = False) after stopping, make sure the washer is under the color sensor
FIND_PULSE_MS = 60       # (creep back in FIND_PULSE_MS pulses, reading it standing still, up to
FIND_PULSES = 12         # FIND_PULSES), then reverse MAGNET_MS: sensor -> magnet = 3 cm + ~half
SETTLE_MS = 80           # a washer. Mission 6: a long coast left the magnet 3 cm past with the
MAGNET_MS = 160          # plain back-up. Guided test33 (Nov 21): 3 of 3 on the washer.
                         # Washer not found again -> plain creep_back(BACKUP_MS)
ARM_HOME = 0             # arm hanging straight down at the magnet (pickup)
ARM_PARK = 150           # arm while driving/searching: lever OUT of the color sensor's view
                         # (color_cal2.json must be taught at this angle - test06 ARM_TEACH_DEG)
ARM_DEGREES = 248        # over the bin (CAD: 240-254 is over the bin, 256+ hits the chassis)
ARM_REVERSE = False      # True if the arm's first move from 0 goes toward the chassis
ARM_STEP_DEG = 3         # smooth swing: degrees per step...
ARM_STEP_MS = 10         # ...every 10 ms
SERVO_HOLD = 60          # bin upright
SERVO_DUMP = 82          # bin tipped (fast snap). Was 115: mission 5 (Nov 21) threw the washer
                         # past the bucket onto the floor. test35: 80 and 85 best with the rover
                         # ~5 mm from the bucket (a slow tilt didn't work) -> halfway
SERVO_FLICK = 95         # dump: snap past to this first, then back to SERVO_DUMP (fling)
FLICK_MS = 120           # ...after this long
SERVO_SHAKE = 65         # then jerk SERVO_SHAKE <-> SERVO_SHAKE_TOP... (was 70 <-> 82 x3:
SERVO_SHAKE_TOP = 95     # 2 of 3 washers stayed in the bin, full_run_7). Top = the flick angle,
                         # tested safe (115 threw washers between the rover and the bucket)
SHAKES = 5               # ...this many times...
SHAKE_MS = 100           # ...this long each way
DUMP_TIME_MS = 1000      # how long the bin stays tipped
ARM_ARRIVE_MS = 600      # after the swing to the bin: wait this long (magnet still on) so the
                         # arm is really over the bin before the magnet lets go. Was 0: the
                         # washer sometimes dropped short of the bin (full_run_6, Nov 21)
GRAB_QUIET = True       # during GRAB_MS: arm servo limp + LED off, so the magnet gets the
                         # power (magnet felt weak, Nov 21). Bin servo stays on (bin upright).
GRAB_MS = 2000           # hold at the bottom with the magnet on (was 500, then 1000 - washers got
                         # nudged and left behind, full_run_3 Nov 21)
DROP_MS = 500            # wait after magnet off

# ---------------- Settings: overcurrent ----------------
OC_ENABLED = False       # OFF again (full_run_1, Nov 21): the filters below still let 3 false trips
                         # through right after 100 % turns (84-99 % looks possible at 100 %).
                         # Board to get its own check on a remote button.
                         # Nov 21: board gave false trips - BOTH sides at once, stuck at 69-100 %
                         # even with the wheels lifted / motors stopped (logs/oc_speed_check_1/2).
                         # Likely a loose VCC/GND/GP4-5 wire. Back on with the filters below so
                         # only big, sustained, believable holds trip it.
OC_PINS = (4, 5)         # VOUT1 (left), VOUT2 (right)
OC_DUTY = 0.20           # tripped >= this fraction of a 300 ms window (was 0.06 - normal
                         # driving is ~0-2 %)...
OC_WINDOWS = 3           # ...for this many windows in a row (~0.9 s) = a real hold, not a bump
OC_STUCK_MARGIN = 0.25   # a jam can only trip the output while the PWM pulse is on, so a
                         # window above (motor % / 100 + this) is the board stuck, not a jam
                         # -> ignored (at 38 %: above 63 %). The false trips read 69-100 %.
OC_IDLE = (1, 1)         # "not tripped" level (pull-ups, normal = high). Fixed instead of learned
                         # at start-up: missions 5/6 learned [0, 0] while the board was stuck.
OC_PAUSE_MS = 1500       # rest after a trip before trying again
OC_IGNORE_START_MS = 800 # ignore this long after the motors start (surge). OverCurrent.py's
                         # default 400 tripped at the start of the search in mission 3 (Nov 21)

# ---------------- Hardware ----------------
color = ColorSensor()
arm = Servo(pin=10, range_deg=270)            # ZOSKAY A270 20 kg servo on GP10
servo = Servo()                                # bin servo, GP14
magnet = Electromagnet()                       # GP26
motors = TTMotors()                            # GP0-GP3
ir = IRReceiver()                              # GP16
led = Pin(25, Pin.OUT)                         # onboard LED: on = running
rgb = RGBLed()                                 # R GP9, G GP18, B GP19
front_ref = Reflectance(15)
back_ref = Reflectance(27)
front_us = Ultrasonic(6, 7)
rear_us = Ultrasonic(28, 17)
oc = OverCurrent(OC_PINS)
oc.DUTY = OC_DUTY
oc.IGNORE_START_MS = OC_IGNORE_START_MS

# ---------------- State ----------------
running = False
func_mode = False        # True = functionality test (one washer, then stop)
start_mm = None          # back-ultrasonic distance to the bucket at the start spot
beacon_offset = 0.0      # beacon direction (deg) when square at the start spot
target = "Cyan"
beacon_seen_ms = None    # last time the target's beacon was received
beacon_frames = 0        # target beacon frames counted (for the survey)
beacon_mark_sum = 0      # sum of their bit-burst lengths (us)
last_mark = 0            # average bit-burst length of the last count_frames() (0 = no frames)
carried = 0              # washers in the bin right now
zig_left = True          # which way the next border turn goes
obstacle_clear_ms = None # when the last "object ahead" cleared (see handle_obstacle)
oc_ready = False         # set once the idle levels are learned (motors stopped)
oc_hits = 0              # overcurrent windows tripped in a row
oc_test_requested = False  # button 9 pressed while stopped -> run oc_test() from the main loop
oc_stuck_said = False    # "board stuck" printed once per run
oc_last_moving = None
arm_pos = None
near_bucket = False      # set while backing up close to the bucket

class StopRequested(Exception):
    pass

class Jammed(Exception):
    pass

def now():
    return time.ticks_ms()

def since(t):
    return time.ticks_diff(time.ticks_ms(), t)

# ---------------- Remote + beacon ----------------
def check_ir():
    """Handle every waiting IR code. Raises StopRequested if POWER is
    pressed while running, so any step can be interrupted."""
    global running, target, beacon_seen_ms, beacon_frames, beacon_mark_sum, func_mode, start_mm
    global oc_test_requested
    while True:
        code = ir.read()
        if code is None:
            return
        addr, cmd = code
        if addr == BEACON_ADDR:
            if cmd == BEACON_CMD.get(target):
                beacon_seen_ms = now()
                beacon_frames += 1
                beacon_mark_sum += ir.read_mark_us
            continue
        if addr != REMOTE_ADDR:
            continue
        if cmd == BTN_POWER or cmd == BTN_FUNC:
            running = not running
            if running:
                func_mode = cmd == BTN_FUNC
                if func_mode:
                    start_mm = None          # functionality test: always a fresh start spot
            led.value(1 if running else 0)
            show_mode()
            print(("START - FUNCTIONALITY TEST" if func_mode else "START") if running else "STOP")
            if not running:
                func_mode = False
                show_mode()
                raise StopRequested()
        elif cmd == BTN_OC_TEST:
            if running:
                print("Button 9 (overcurrent test) - stop the rover first (POWER)")
            else:
                oc_test_requested = True
        elif cmd in BTN_COLOR:
            target = BTN_COLOR[cmd]
            beacon_seen_ms = None
            show_mode()
            print("Target:", target, "| beacon 0x%02X" % BEACON_CMD[target])
        else:
            print("Remote button 0x%02X: not assigned" % cmd)

def show_mode():
    """LED: stopped = target color blinking, running = solid,
    functionality test = target color / White alternating."""
    if running and func_mode:
        rgb.set(target, blink=True, alt="White")
    else:
        rgb.set(target, blink=not running)

def beacon_recent(ms=BEACON_LOST_MS):
    return beacon_seen_ms is not None and since(beacon_seen_ms) <= ms

# ---------------- Overcurrent ----------------
def check_oc():
    """Raise Jammed if an output is tripped for >= OC_DUTY of OC_WINDOWS windows in a
    row while driving - ignoring windows too high to be a real jam (board stuck)."""
    global oc_last_moving, oc_hits, oc_stuck_said
    if not OC_ENABLED or not oc_ready:
        return
    if motors.moving is None:
        if oc_last_moving is not None:
            oc.stopped()
        oc_last_moving = None
        return
    if oc_last_moving is None:
        oc.started()                     # just started: ignore the start-up surge
        oc_hits = 0
    oc_last_moving = motors.moving
    window_done = time.ticks_diff(now(), oc.win_start) >= oc.WINDOW_MS
    jam = oc.check()
    if not window_done:
        return
    top = max(oc.duty)
    limit = getattr(motors, "_seg_pct", 100) / 100 + OC_STUCK_MARGIN
    if jam and top > limit:              # too high to be a real jam: board stuck
        oc_hits = 0
        if not oc_stuck_said:
            print("Overcurrent board reads %d%% (> %d%% possible) - stuck, ignored" % (top * 100, limit * 100))
            oc_stuck_said = True
        return
    oc_hits = oc_hits + 1 if jam else 0
    if oc_hits >= OC_WINDOWS:
        oc_hits = 0
        print("Overcurrent duty L %d%% R %d%% for %d windows" % (oc.duty[0] * 100, oc.duty[1] * 100, OC_WINDOWS))
        raise Jammed()

def oc_tripped_windows(ms, window_ms=300):
    """Sample the overcurrent outputs every ~1 ms for ms. Returns per side
    (overall tripped fraction, highest tripped fraction in any window_ms window)."""
    pins = oc.pins
    tot = [0] * len(pins); best = [0.0] * len(pins)
    win = [0] * len(pins); n_all = 0; n_win = 0
    t0 = now(); tw = now()
    while since(t0) < ms:
        for i, p in enumerate(pins):
            if p.value() != OC_IDLE[i]:
                tot[i] += 1; win[i] += 1
        n_all += 1; n_win += 1
        if since(tw) >= window_ms:
            for i in range(len(pins)):
                best[i] = max(best[i], win[i] / n_win)
                win[i] = 0
            n_win = 0; tw = now()
        time.sleep_us(800)
    return [t / max(1, n_all) for t in tot], best

def oc_test():
    """Button 9 (rover stopped, WHEELS LIFTED): does the overcurrent board work?
    1 s stopped -> 2 s driving freely -> 4 s driving while you HOLD ONE WHEEL
    (LED red blinking) -> 1 s stopped. Result on the LED for 4 s:
      CYAN   board OK (quiet when it should be, trips when a wheel is held)
      YELLOW quiet when it should be, but no trip seen (wheel not held hard enough?)
      RED    trips with nothing wrong = board / wiring faulty (keep OC_ENABLED False)"""
    print("OVERCURRENT TEST - wheels lifted! Hold ONE wheel when the LED blinks red.")
    rgb.set("White")
    s1, _ = oc_tripped_windows(1000)
    motors.forward(SEARCH_SPEED)
    time.sleep_ms(OC_IGNORE_START_MS)          # start-up surge
    free, free_w = oc_tripped_windows(2000)
    rgb.set("Red", blink=True)
    t = now(); hold_w = [0.0] * len(oc.pins); hold = [0.0] * len(oc.pins)
    while since(t) < 4000:
        f, w = oc_tripped_windows(500)
        rgb.update()
        hold = [max(a, b) for a, b in zip(hold, f)]
        hold_w = [max(a, b) for a, b in zip(hold_w, w)]
    motors.stop()
    rgb.set("White")
    time.sleep_ms(300)
    s2, _ = oc_tripped_windows(1000)
    pct = lambda v: "L %3d%%  R %3d%%" % (v[0] * 100, v[1] * 100)
    print("  stopped before : tripped " + pct(s1))
    print("  driving freely : tripped " + pct(free) + "   (worst 0.3 s: " + pct(free_w) + ")")
    print("  wheel held     : worst 0.3 s " + pct(hold_w) + "   (trips at %d%%)" % (OC_DUTY * 100))
    print("  stopped after  : tripped " + pct(s2))
    quiet = max(s1 + s2) < 0.05 and max(free_w) < OC_DUTY
    trips = max(hold_w) >= OC_DUTY
    if not quiet:
        res, col = "FAULTY - trips with nothing wrong (check its VCC / GND / GP4-GP5 wires)", "Red"
    elif trips:
        res, col = "OK - quiet when free, trips when a wheel is held", "Cyan"
    else:
        res, col = "quiet, but no trip seen - hold the wheel firmly and try again", "Yellow"
    print("  RESULT:", res)
    rgb.set(col)
    time.sleep_ms(4000)
    ir.clear()                                 # forget button presses made during the test
    show_mode()

def tick():
    """Call often: remote, beacon, overcurrent, LED blink."""
    check_ir()
    check_oc()
    rgb.update()

def wait_ms(ms):
    """Sleep, but keep listening to the remote."""
    t = now()
    while since(t) < ms:
        tick()
        time.sleep_ms(10)

# ---------------- Moving ----------------
def wrap(a):
    """Angle to -180..180."""
    return (a + 180) % 360 - 180

def turn(deg, left):
    """Turn in place deg degrees, measured with dead reckoning (motors.pose)."""
    if deg <= 0:
        return
    h0 = motors.pose()[2]
    t = now()
    # Small turns (beacon sweep steps): 100 % with no kick. At 75 % with no kick the
    # wheels sat still for ~1 s (test28, Nov 21); 100 % starts at once (~10 deg per
    # 100 ms burst, steady). Bigger turns: TURN_SPEED (kick only if it's under 100 %).
    small = deg < 20
    speed = 100 if small else TURN_SPEED
    kick = 0 if small else None
    if left:
        motors.turn_left(speed, kick)
    else:
        motors.turn_right(speed, kick)
    limit = deg * TURN_MS_PER_DEG * 3 + 1000      # safety time limit
    while abs(motors.pose()[2] - h0) < deg and since(t) < limit:
        tick()
        time.sleep_ms(2)
    motors.stop()

def turn_to(heading):
    """Turn the shortest way to an absolute heading (0 = start heading)."""
    d = wrap(heading - motors.pose()[2])
    turn(abs(d), d > 0)

def wait_rear_clear(stop_mm=REAR_STOP_MM, clear_mm=REAR_CLEAR_MM):
    """Something is right behind: wait until it's gone (3 clear readings).
    True = clear, False = still blocked after REAR_WAIT_MS."""
    print("Something behind (<= %d mm) - paused" % stop_mm)
    t = now()
    clear = 0
    while clear < 3:
        tick()
        d = rear_us.distance_mm()
        clear = clear + 1 if (d is None or d > clear_mm) else 0
        if since(t) > REAR_WAIT_MS:
            print("Still blocked behind - not reversing any further")
            return False
        time.sleep_ms(60)
    print("Behind is clear - continuing")
    return True

def reverse(ms, speed=BACK_SPEED, stop_when=None, rear_mm=REAR_STOP_MM):
    """Back up for ms (or until stop_when() is True). Pauses if something is
    <= rear_mm behind, stops early if the back reflectance sees the border.
    Returns False if it hit the border."""
    left_ms = ms
    motors.backward(speed)
    last = now()
    last_ping = 0
    while left_ms > 0:
        tick()
        if stop_when is not None and stop_when():
            break
        if time.ticks_diff(now(), last_ping) >= 60:
            last_ping = now()
            d = rear_us.distance_mm()
            if d is not None and d <= rear_mm:
                motors.stop()
                if not wait_rear_clear(rear_mm, rear_mm + (REAR_CLEAR_MM - REAR_STOP_MM)):
                    return False
                motors.backward(speed)
                last = now()
                continue
        if back_ref.on_border():
            motors.stop()
            print("Back sensor on the border - stopped reversing")
            return False
        time.sleep_ms(10)
        t = now()
        left_ms -= time.ticks_diff(t, last)
        last = t
    motors.stop()
    return True

def creep_back(ms):
    """Tiny reverse with no start kick (the kick alone would move ~5+ cm)."""
    dirs = (1, 0, 1, 0) if motors.REVERSE else (0, 1, 0, 1)
    motors._drive(*dirs, CREEP_SPEED, CREEP_SPEED)
    motors.moving = dirs
    time.sleep_ms(ms)
    motors.stop()

def handle_border():
    global zig_left
    motors.stop()
    print("Border ahead - back up and turn", "left" if zig_left else "right")
    reverse(BORDER_BACKUP_MS, rear_mm=BACKOFF_REAR_MM)
    turn(ZIGZAG_TURN_DEG, zig_left)
    if not BORDER_ALWAYS_LEFT:
        zig_left = not zig_left                # next turn goes the other way = zigzag

def handle_obstacle(d):
    global obstacle_clear_ms
    motors.stop()
    if obstacle_clear_ms is not None and since(obstacle_clear_ms) < OBSTACLE_REPEAT_MS:
        # blocked again right after the last one (full_run_2: a rover ahead and the
        # bucket behind in a corner -> looped dozens of times): turn away instead
        print("Object ahead at", d, "mm again - turning", "left" if zig_left else "right")
        obstacle_clear_ms = None
        reverse(OBSTACLE_BACKUP_MS, rear_mm=BACKOFF_REAR_MM)
        turn(90, zig_left)
        return
    print("Object ahead at", d, "mm - backing off and waiting")
    reverse(OBSTACLE_BACKUP_MS, rear_mm=BACKOFF_REAR_MM)
    obstacle_clear_ms = None
    t = now()
    clear = 0
    while clear < 3:
        tick()
        d = front_us.distance_mm()
        clear = clear + 1 if (d is None or d > FRONT_CLEAR_MM) else 0
        if since(t) > OBSTACLE_WAIT_MS:
            print("Still blocked - turning away")
            turn(90, zig_left)
            return
        time.sleep_ms(60)
    print("Path clear - back on the path")
    obstacle_clear_ms = now()

def handle_jam():
    motors.stop()
    print("OVERCURRENT - motors jammed, stopped")
    rgb.flash("Red", 3)
    show_mode()
    wait_ms(OC_PAUSE_MS)
    try:
        reverse(300)
        turn(90, zig_left)
    except Jammed:
        motors.stop()
        print("Still jammed - waiting")
        wait_ms(OC_PAUSE_MS)

# ---------------- Arm, magnet, bin ----------------
def arm_angle(deg):
    """Send an arm angle, flipped if the servo turns the other way."""
    arm.angle(270 - deg if ARM_REVERSE else deg)

def move_arm(goal, step_deg=ARM_STEP_DEG, step_ms=ARM_STEP_MS):
    """Swing the arm smoothly so the washer isn't flung off."""
    global arm_pos
    if arm_pos is None:
        arm_angle(goal)
        arm_pos = goal
        return
    step = step_deg if goal > arm_pos else -step_deg
    while abs(goal - arm_pos) > step_deg:
        arm_pos += step
        arm_angle(arm_pos)
        time.sleep_ms(step_ms)
    arm_angle(goal)
    arm_pos = goal

def wait_clear(sensor, what, near_mm=CLEAR_NEAR_MM, clear_mm=CLEAR_OK_MM, wait=CLEAR_WAIT_MS):
    """Something (another rover) within near_mm on this ultrasonic? Wait until it's
    beyond clear_mm (3 readings in a row). True = clear, False = still there after wait."""
    d = sensor.distance_mm()
    if d is None or d > near_mm:
        return True
    motors.stop()
    print("Something %s at %d mm - waiting" % (what, d))
    t = now()
    clear = 0
    while clear < 3:
        tick()
        d = sensor.distance_mm()
        clear = clear + 1 if (d is None or d > clear_mm) else 0
        if since(t) > wait:
            print("  still something %s after %d s" % (what, wait // 1000))
            return False
        time.sleep_ms(60)
    print("  %s is clear" % what)
    return True

def pickup():
    """Arm down -> magnet on -> arm over the bin -> magnet off -> arm parked."""
    behind_ok = wait_clear(rear_us, "behind")  # the back-up below reverses up to ~10 cm
    if not behind_ok:
        print("  not backing up - picking up where it stopped")
    elif USE_CONTINUOUS:
        time.sleep_ms(200)                     # let it coast to a stop first
        dirs = (1, 0, 1, 0) if motors.REVERSE else (0, 1, 0, 1)
        motors._drive(*dirs, CREEP_SPEED, CREEP_SPEED)   # ONE creep back, no kick
        motors.moving = dirs
        t0 = now()
        seen = None
        n = 0
        while since(t0) < MAX_CREEP_MS:
            n += 1
            if color.classify(color.read_rgb())[0] == target:
                seen = since(t0)
                break
        total = MAX_CREEP_MS if seen is None else min(MAX_CREEP_MS, max(MAGNET_MS, seen + AFTER_SEEN_MS))
        el = since(t0)
        if total > el:
            time.sleep_ms(total - el)
        motors.stop()
        if seen is None:
            print("  washer not seen creeping back (%d readings) - crept %d ms" % (n, since(t0)))
        else:
            print("  washer seen at reading %d (%d ms) -> crept %d ms" % (n, seen, total))
    elif USE_GUIDED:
        time.sleep_ms(200)                     # let it coast to a stop first
        under = color.color() == target
        pulses = 0
        while not under and pulses < FIND_PULSES:
            creep_back(FIND_PULSE_MS)
            time.sleep_ms(SETTLE_MS)
            pulses += 1
            under = color.color() == target
        print("  washer %s under the color sensor (%d pulses) -> back %d ms" % (
            "is" if under else "NOT found", pulses, MAGNET_MS if under else BACKUP_MS))
        creep_back(MAGNET_MS if under else BACKUP_MS)
    elif USE_BACKUP:
        time.sleep_ms(200)                     # let it coast to a stop first
        creep_back(BACKUP_MS)
    wait_clear(front_us, "ahead", FRONT_STOP_MM, FRONT_CLEAR_MM)   # the arm comes down in front
    move_arm(ARM_HOME)                         # straight down (user's call, Nov 21)
    time.sleep_ms(150)                         # let the arm settle on the washer
    if GRAB_QUIET:                             # all power to the magnet for the grab:
        arm.off()                              # arm servo limp (rests on the washer)
        rgb._show("Off")                       # LED off (sensors are hard-wired - can't be)
    magnet.on()
    wait_ms(GRAB_MS)                           # 1 s so the washer sticks before the swing
    if GRAB_QUIET:
        arm_angle(ARM_HOME)                    # arm servo holding again before the swing
        time.sleep_ms(100)
        show_mode()
    move_arm(ARM_DEGREES)
    wait_ms(ARM_ARRIVE_MS)                     # the servo lags its commands: let it get
    magnet.off()                               # all the way over the bin before letting go
    wait_ms(DROP_MS)
    move_arm(ARM_PARK)

def dump_bin():
    """Flick then shake (test35, Nov 21): snap PAST to SERVO_FLICK and back to
    SERVO_DUMP - the sudden stop flings the washer - then jerk SERVO_DUMP <->
    SERVO_SHAKE in case it stuck. A plain snap to 82 sometimes left it sliding
    down slowly (mission 8); snapping out and straight back threw it back in."""
    servo.angle(SERVO_FLICK)
    wait_ms(FLICK_MS)
    servo.angle(SERVO_DUMP)
    wait_ms(300)
    for _ in range(SHAKES):
        servo.angle(SERVO_SHAKE)
        wait_ms(SHAKE_MS)
        servo.angle(SERVO_SHAKE_TOP)
        wait_ms(SHAKE_MS)
    servo.angle(SERVO_DUMP)
    wait_ms(DUMP_TIME_MS)
    servo.angle(SERVO_HOLD)
    wait_ms(500)

def safe_state():
    motors.stop()
    magnet.off()
    move_arm(ARM_HOME)
    servo.angle(SERVO_HOLD)

# ---------------- SEARCH ----------------
def search(goal=WASHERS_PER_TRIP):
    """Zigzag until carrying goal washers."""
    global carried
    print("SEARCH: zigzag, looking for", target)
    move_arm(ARM_PARK)                         # lever out of the color sensor's view
    # gentle start: a washer may be right ahead (short kick, slower for the first bit)
    motors._go((1, 0, 1, 0), START_SEARCH_SPEED, motors.TRIM_FORWARD, kick_ms=START_KICK_MS)
    t_slow = now()
    slow = True
    was_target = False
    n = 0
    while carried < goal:
        try:
            tick()
            if slow and since(t_slow) >= START_SLOW_MS:
                slow = False
                motors.forward(SEARCH_SPEED)   # same direction: no kick, just a bit faster
            if front_ref.on_border():
                handle_border()
                motors.forward(SEARCH_SPEED)
                continue
            n += 1
            if n % FRONT_US_EVERY == 0:        # ultrasonic every Nth pass (>= 60 ms apart)
                d = front_us.distance_mm()
                if d is not None and d <= FRONT_STOP_MM:
                    handle_obstacle(d)
                    motors.forward(SEARCH_SPEED)
                    continue
            found = color.color() == target
            if found and not was_target:
                motors.stop()
                print(target, "washer - picking up")
                pickup()
                carried += 1
                rgb.flash("White")
                show_mode()
                print("Carrying", carried)
                if carried >= goal:
                    return
                # gentle start again - the next washer may be right ahead
                motors._go((1, 0, 1, 0), START_SEARCH_SPEED, motors.TRIM_FORWARD, kick_ms=START_KICK_MS)
                t_slow = now()
                slow = True
            was_target = found
        except Jammed:
            handle_jam()
            motors.forward(SEARCH_SPEED)

# ---------------- DELIVER ----------------
def count_frames(ms=SCAN_LISTEN_MS):
    """Stand still and SCORE how strongly the target beacon comes in from here:
    clean frames minus BROKEN_WEIGHT x broken frames. Facing the beacon gives
    nearly every frame clean (~6 in 1.2 s); reflections from other directions
    give fewer and more broken ones.
    Also sets last_mark = average bit-burst length of those frames (us)."""
    global beacon_frames, beacon_mark_sum, last_mark
    wait_ms(80)                      # settle after turning
    beacon_frames = 0                # forget frames caught while turning
    beacon_mark_sum = 0
    ir.broken = 0
    wait_ms(ms)
    last_mark = beacon_mark_sum // beacon_frames if beacon_frames else 0
    return beacon_frames - BROKEN_WEIGHT * ir.broken

def scan_for_beacon():
    """Full-circle survey, then turn to the middle of the strongest direction."""
    print("Surveying for the", target, "beacon (full circle)")
    if back_ref.on_border():                   # don't pivot with the back over the tape
        print("  back sensor on the border - moving in first")
        drive_forward_mm(BORDER_MOVE_IN_MM)
    elif front_ref.on_border():
        print("  front sensor on the border - moving in first")
        reverse(BORDER_BACKUP_MS, rear_mm=BACKOFF_REAR_MM)
    h0 = motors.pose()[2]
    mid, clear = beacon_window(h0 + 180, 180, SCAN_STEP_DEG)
    if mid is None or not clear:
        return False
    turn_to(aim_check(mid))
    print("Beacon locked")
    return True

def wander(ms):
    """Beacon not heard in a full circle: go to a NEW part of the border. The bucket
    and beacon sit just inside the border, so drive straight to the border, turn
    left (like the search) and stop - each wander moves one leg further round the
    arena, and the next survey listens from there. Stops early if the beacon is heard."""
    print("Beacon not found - moving along to a new part of the border")
    motors.forward(DRIVE_SPEED)
    t = now()
    n = 0
    while since(t) < ms:
        tick()
        if beacon_recent(300):
            break
        if front_ref.on_border():
            handle_border()                    # back up + 90 deg left
            break
        n += 1
        if n % 6 == 0:
            d = front_us.distance_mm()
            if d is not None and d <= FRONT_STOP_MM:
                handle_obstacle(d)
                motors.forward(DRIVE_SPEED)
        time.sleep_ms(10)
    motors.stop()

def approach_bucket(start_d=None, use_beacon=True):
    """Reverse toward the beacon (re-finds it if lost, until within
    BEACON_IGNORE_MM). Squares up to the bucket face once at ~SQUARE_MM.
    At <= 30 mm (confirmed by the reading before, or the echo vanishing right
    after a close reading) stop trusting the ultrasonic: keep reversing
    PUSH_MS (~30 mm) to hug the bucket.
    start_d = bucket distance already read behind. True = at the bucket."""
    global near_bucket
    print("Backing toward the bucket")
    near_bucket = False
    squared = False
    if start_d is not None and start_d <= SQUARE_MM + 80:
        square_up()                        # already close (start spot): square up first
        squared = True
        start_d = rear_median(3) or start_d
    motors.backward(APPROACH_SPEED)
    last_ping = 0
    last_d = start_d
    t_start = now()
    while True:
        tick()
        if since(t_start) > APPROACH_MAX_MS:
            motors.stop()
            print("Backing in took too long - giving up this try")
            return False
        # squared up = within ~SQUARE_MM of the bucket even if the echo drops out right
        # after (mission 3: it re-swept here and lost the square-up) -> ignore the beacon
        close = squared or (last_d is not None and last_d <= BEACON_IGNORE_MM)
        if use_beacon and not close and not beacon_recent(BEACON_GONE_MS):
            motors.stop()
            print("Beacon silent for %d ms - re-sweeping" % BEACON_GONE_MS)
            t_sweep = now()
            h = motors.pose()[2]
            mid, clear = beacon_window(h, RESWEEP_DEG, expect=h)
            if mid is None:
                return False
            if clear:
                turn_to(aim_check(mid) - beacon_offset)
            t_start = time.ticks_add(t_start, since(t_sweep))   # sweeping isn't backing in
            motors.backward(APPROACH_SPEED)
        if back_ref.on_border() and not (last_d is not None and last_d <= BORDER_NEAR_BUCKET_MM):
            # crossing the tape with no bucket close behind = off course (the bucket is
            # OUTSIDE the tape, so crossing right in front of it is fine)
            motors.stop()
            print("Back sensor on the border, bucket not close (%s mm) - back to the middle, re-find the beacon" % last_d)
            drive_forward_mm(RECENTER_MM)
            return False
        if time.ticks_diff(now(), last_ping) >= 60:
            last_ping = now()
            d = rear_us.distance_mm()
            confirmed = last_d is not None and last_d <= CONFIRM_MM
            if (d is None and confirmed) or (d is not None and d <= ARRIVE_MM and confirmed):
                print("Bucket reached (%s mm, before %d mm) - pushing %d ms" % (d, last_d, PUSH_MS))
                near_bucket = True
                time.sleep_ms(PUSH_MS)       # still reversing
                motors.stop()
                return True
            if d is not None:
                if not squared and d <= SQUARE_MM and last_d is not None and last_d <= SQUARE_MM + 80:
                    squared = True
                    motors.stop()
                    t_sq = now()
                    square_up()
                    d = rear_median(3)
                    t_start = time.ticks_add(t_start, since(t_sq))  # squaring isn't backing in
                    motors.backward(APPROACH_SPEED)
                    if d is None:
                        continue
                last_d = d
                near_bucket = d <= 100
        time.sleep_ms(10)

def rear_median(n=3):
    """Median of n back-ultrasonic readings (None if nothing seen)."""
    good = []
    for _ in range(n):
        d = rear_us.distance_mm()
        if d is not None:
            good.append(d)
        time.sleep_ms(30)
    good.sort()
    return good[len(good) // 2] if good else None

def mark_peak(hs, mk, lo, hi):
    """Heading of the longest bit bursts inside the run lo..hi, refined between
    steps with a parabola through the peak and its two neighbors. None if no
    bursts were recorded there."""
    best = -1
    for i in range(lo, hi + 1):
        if mk[i] and (best < 0 or mk[i] > mk[best]):
            best = i
    if best < 0:
        return None
    h = hs[best]
    if 0 < best < len(mk) - 1 and mk[best - 1] and mk[best + 1]:
        a, b, c = mk[best - 1], mk[best], mk[best + 1]
        den = a - 2 * b + c
        if den < 0:                                     # a real peak (curving down)
            off = max(-0.5, min(0.5, 0.5 * (a - c) / den))
            h += off * (hs[best + 1] - hs[best - 1]) / 2
    return h

def aim_check(mid):
    """After a beacon sweep said 'beacon at heading mid': sweep again +/-AIM_CHECK_DEG
    around it in small steps (accurate, test29/31) with longer listens, and return
    the beacon heading measured from HERE. Any error from the big turn back from
    the end of the first sweep then doesn't matter. Keeps mid if not heard."""
    print("Aim check around %d" % mid)
    m2, _ = beacon_window(mid, AIM_CHECK_DEG, AIM_CHECK_STEP, listen_ms=AIM_CHECK_MS)
    if m2 is None:
        print("  aim check: beacon not heard - keeping %d" % mid)
        return mid
    print("  aim check: beacon at %d (first sweep said %d)" % (m2, mid))
    return m2

def beacon_window(center, half, step=BEACON_STEP_DEG, expect=None, listen_ms=SCAN_LISTEN_MS):
    """Sweep center-half .. center+half, scoring the target beacon at each step.
    The beacon's direction = the MIDDLE of the run of steps scoring within
    BEACON_SLACK of the best (compared with each other, not a fixed number,
    because reflections reach the receiver from every direction).
    Returns (heading, clear):
      (None, False)  nothing worth calling the beacon
      (h, False)     heard about equally everywhere - no usable direction
      (h, True)      clear direction"""
    turn_to(center - half)
    hs, sc, mk = [], [], []
    steps = int(2 * half / step)
    for i in range(steps + 1):
        if i:
            turn(step, True)
        n = count_frames(listen_ms) * SCAN_LISTEN_MS / listen_ms   # per SCAN_LISTEN_MS, so the
        hs.append(motors.pose()[2])                                 # score limits stay the same
        sc.append(n)
        mk.append(last_mark)
        print("  heading %4d: score %4.1f mark %3d %s" % (hs[-1], n, last_mark, "#" * max(0, int(n + 0.5))))
    best = max(sc)
    ib = sc.index(best)
    if best < MIN_FRAMES:
        print("  best score %.1f - no beacon" % best)
        return None, False
    lo, hi = ib, ib                        # grow the run around the best step
    while lo > 0 and sc[lo - 1] >= best - BEACON_SLACK:
        lo -= 1
    while hi < steps and sc[hi + 1] >= best - BEACON_SLACK:
        hi += 1
    floor = min(sc)
    typical = sorted(sc)[len(sc) // 2]     # median: what reflections usually give
    w = [sc[i] - floor + 0.1 for i in range(lo, hi + 1)]   # score-weighted middle of the run
    mid = sum(hs[lo + k] * w[k] for k in range(len(w))) / sum(w)
    pk = mark_peak(hs, mk, lo, hi)
    if pk is not None:
        print("  middle of the run %d, longest bit bursts at %d%s" % (
            mid, pk, " -> using bursts" if AIM_BY_MARK else ""))
        if AIM_BY_MARK:
            mid = pk
    if best - typical < MIN_CONTRAST or (hi - lo) >= steps - 1:
        run_mk = [mk[i] for i in range(lo, hi + 1) if mk[i]]
        if AIM_BY_MARK and pk is not None and len(run_mk) >= 3 and max(run_mk) - min(run_mk) >= MARK_CONTRAST_US:
            print("  heard across the sweep, but bit bursts %d..%d us peak at %d -> using that" % (
                min(run_mk), max(run_mk), pk))
            return mid, True
        print("  heard about the same everywhere (%.1f to %.1f) - no clear direction" % (min(sc), best))
        return mid, False
    if expect is not None and hs[hi] - hs[lo] > WIDE_DEG and hs[lo] <= expect <= hs[hi]:
        print("  strong from %d to %d deg (wide - reflections) and the start spot says %d:"
              " they agree - using %d" % (hs[lo], hs[hi], expect, expect))
        return expect, True
    print("  strongest from %d to %d deg -> middle %d" % (hs[lo], hs[hi], mid))
    return mid, True

def record_start():
    """Remember the start spot: pose (0, 0, 0), distance to the bucket behind,
    and where the beacon is from here (beacon_offset)."""
    global start_mm, beacon_offset
    d = rear_median(5)
    start_mm = d if d is not None else START_MM_DEFAULT
    motors.set_pose(0, 0, 0)
    print("Start spot saved - bucket %d mm behind%s" % (
        start_mm, "" if d is not None else " (nothing read, using default)"))
    beacon_offset = 0.0
    if LEARN_START_BEACON:
        print("Learning where the", target, "beacon is from the start spot")
        mid, clear = beacon_window(0, START_SWEEP_DEG, expect=0)
        if mid is None:
            print("!! %s beacon (0x%02X) NOT heard from the start spot - check BEACON_CMD."
                  " Assuming it's straight behind." % (target, BEACON_CMD[target]))
        elif not clear:
            print("Beacon heard from every direction here - assuming it's straight behind")
        else:
            print("Beacon is %d deg from straight behind%s" % (
                wrap(mid), "" if USE_BEACON_OFFSET else " (check only - not used)"))
            if USE_BEACON_OFFSET:
                beacon_offset = wrap(mid)
        turn_to(0)
        if start_mm <= SQUARE_MM + 80:
            square_up()                        # back to exactly square (heading 0)

def drive_forward_mm(dist):
    """Forward dist mm by dead reckoning; stops at the border or an obstacle."""
    x0, y0 = motors.pose()[:2]
    motors.forward(DRIVE_SPEED)
    n = 0
    while True:
        tick()
        x, y = motors.pose()[:2]
        if math.sqrt((x - x0) ** 2 + (y - y0) ** 2) >= dist:
            break
        if front_ref.on_border():
            print("Border ahead - stopped")
            break
        n += 1
        if n % 6 == 0:
            d = front_us.distance_mm()
            if d is not None and d <= FRONT_STOP_MM:
                print("Something ahead - stopped")
                break
        time.sleep_ms(10)
    motors.stop()

def go_home(ty=0):
    """Dead reckoning to the point ty mm in front of the start spot
    (0 = the start spot itself), then face the start heading."""
    for _ in range(2):                         # second pass corrects the first
        x, y, h = motors.pose()
        dx, dy = x, y - ty
        dist = math.sqrt(dx * dx + dy * dy)
        print("Pose x %d  y %d  heading %d -> %d mm from the %s" % (
            x, y, h, dist, "start spot" if ty == 0 else "line-up point"))
        if dist <= HOME_TOL_MM:
            break
        back_h = math.degrees(math.atan2(-dx, dy))     # rear toward the point
        if abs(wrap(back_h - h)) > 100 and dist < 600:
            turn_to(back_h + 180)                      # it's ahead: just drive forward
            drive_forward_mm(dist)
            continue
        turn_to(back_h)
        x0, y0 = motors.pose()[:2]
        gone = lambda: math.sqrt((motors.x - x0) ** 2 + (motors.y - y0) ** 2) >= dist
        ms = dist / (motors.BACK_MM_S_PER_PCT * BACK_SPEED) * 1000 * 2 + 500
        if not reverse(int(ms), stop_when=lambda: motors.pose() and gone()):
            print("Couldn't reverse all the way")
            break
    turn_to(0)

def find_bucket_echo():
    """At home, bucket not straight behind (heading drifted): sweep +/- FIND_DEG
    and stop at the first heading where the back ultrasonic sees it close."""
    print("Looking for the bucket behind (+/- %d deg)" % FIND_DEG)
    turn(FIND_DEG, False)
    for i in range(int(2 * FIND_DEG / FIND_STEP_DEG) + 1):
        if i:
            turn(FIND_STEP_DEG, True)
        d = rear_median(3)
        if d is not None and d <= HOME_TRUST_MM:
            print("  bucket seen %d mm behind at heading %d" % (d, motors.pose()[2]))
            return d
    turn_to(0)
    return None

def pulse_turn(left):
    """One short turn burst with no kick (~5 deg) for squaring up."""
    dirs = (0, 1, 1, 0) if left else (1, 0, 0, 1)
    if motors.REVERSE:
        dirs = (dirs[1], dirs[0], dirs[3], dirs[2])
    motors._drive(*dirs, SQUARE_PULSE_SPEED, SQUARE_PULSE_SPEED)
    motors.moving = dirs
    time.sleep_ms(SQUARE_PULSE_MS)
    motors.stop()
    time.sleep_ms(80)                          # let it settle before measuring

def square_up():
    """Sweep a little each way reading the back ultrasonic. A flat face only
    echoes when the sensor is roughly square to it, so the MIDDLE of the run
    of good readings = parallel to the bucket face (the shortest reading breaks
    ties). Then that heading becomes heading 0 again (drift fixed)."""
    print("Squaring up to the bucket")
    for _ in range(SQUARE_PULSES):             # go to the right end
        pulse_turn(False)
    readings = []
    for i in range(2 * SQUARE_PULSES + 1):     # sweep right -> left
        tick()
        d = rear_median(5)
        if d is not None and d < 30:           # too close to trust
            d = None
        readings.append(d)
        print("  pulse %2d: %s mm" % (i - SQUARE_PULSES, d))
        if i < 2 * SQUARE_PULSES:
            pulse_turn(True)
    runs, cur = [], []                         # runs of consecutive good readings
    for i, d in enumerate(readings):
        if d is not None:
            cur.append(i)
        elif cur:
            runs.append(cur)
            cur = []
    if cur:
        runs.append(cur)
    if not runs:
        print("  no echo from the bucket - can't square up here")
        for _ in range(SQUARE_PULSES):         # back to the middle
            pulse_turn(False)
        return None
    else:
        run = max(runs, key=len)
        if len(run) >= 3 and run[0] > 0 and run[-1] < 2 * SQUARE_PULSES:
            best = (run[0] + run[-1]) // 2     # both edges seen: take the middle
            print("  echo from pulse %d to %d -> middle %d" % (
                run[0] - SQUARE_PULSES, run[-1] - SQUARE_PULSES, best - SQUARE_PULSES))
        else:
            best = min((readings[i], i) for i in run)[1]
            print("  shortest %d mm at pulse %d" % (readings[best], best - SQUARE_PULSES))
    for _ in range(2 * SQUARE_PULSES - best):  # back from the left end to the best
        pulse_turn(False)
    x, y, h = motors.pose()
    motors.set_pose(x, y, 0)                   # square to the bucket = start heading
    return h                                   # the square heading in the OLD frame

def dump_and_leave():
    global carried
    print("At the bucket - dumping", carried, "washer(s)")
    dump_bin()
    carried = 0
    motors.set_pose(0, -start_mm, 0)           # re-anchor: hugging the bucket, square
    rgb.flash("White", 3)
    show_mode()
    if not wait_clear(front_us, "ahead", FRONT_STOP_MM, FRONT_CLEAR_MM):   # don't drive into a rover waiting its turn
        print("  not driving away - the search will steer around it")
        return
    motors.forward(DRIVE_SPEED)
    wait_ms(LEAVE_MS)
    motors.stop()

def deliver():
    """Back to the start spot, line up on the beacon, back in square, dump."""
    print("DELIVER: taking", carried, "washer(s) to the", target, "bucket")
    motors.stop()
    homed = False
    while True:
        try:
            use_beacon = True
            start_d = None
            if not homed:
                homed = True
                go_home(LINEUP_MM)                         # 1. in front of the start spot
                print("Looking for the beacon where it should be")
                mid, clear = beacon_window(beacon_offset, BEACON_SWEEP_DEG,
                                           expect=beacon_offset)   # 2. beacon + start spot
                if mid is not None and clear:
                    turn_to(aim_check(mid) - beacon_offset)   # rear toward the bucket
                    print("Lined up on the beacon")
                elif mid is not None:
                    turn_to(0)                             # beacon is here, but no direction:
                    print("Beacon is close but has no clear direction - trusting the start spot")
                else:
                    print("Beacon not found near the start spot - full survey")
                    if not scan_for_beacon():
                        print("No beacon at all - using the start spot + bucket echo")
                        go_home(0)
                        start_d = rear_median(3)
                        if start_d is None or start_d > HOME_TRUST_MM:
                            start_d = find_bucket_echo()
                        if start_d is None:
                            wander(WANDER_MS)
                            continue
                        use_beacon = False
            elif not beacon_recent():
                if not scan_for_beacon():
                    wander(WANDER_MS)
                    continue
            if start_d is None:
                start_d = rear_median(3)
            if approach_bucket(start_d, use_beacon):   # 3. square up, back in, push
                dump_and_leave()
                return
        except Jammed:
            motors.stop()
            if near_bucket:                    # pushed against the bucket while backing in
                print("OVERCURRENT against the bucket - dumping here")
                dump_and_leave()
                return
            handle_jam()

# ---------------- Run ----------------
def run():
    global running, func_mode
    if start_mm is None:
        record_start()                         # the rover is on its start spot now
    if func_mode:
        print("FUNCTIONALITY TEST: one", target, "washer -> bucket")
        if carried < 1:
            search(1)
        deliver()
        print("FUNCTIONALITY TEST DONE")
        running = func_mode = False
        led.value(0)
        safe_state()
        show_mode()
        return
    while True:
        if carried < WASHERS_PER_TRIP:
            search()
        else:
            deliver()

safe_state()
time.sleep_ms(200)
oc_idle = oc.calibrate()                        # motors stopped = not tripped
if OC_IDLE:
    if list(OC_IDLE) != oc_idle:
        print("Overcurrent board reads", oc_idle, "while stopped (should be", list(OC_IDLE), ") - using", list(OC_IDLE))
    oc.idle = list(OC_IDLE)
    oc.reset()
    oc_idle = oc.idle
oc_ready = True
led.value(0)
show_mode()
print("Ready. Target:", target, "| overcurrent idle levels:", oc_idle)
print("Remote: POWER = start/stop, FUNC/STOP = functionality test, 1 = Cyan, 2 = Magenta, 3 = Yellow,"
      " 9 = overcurrent test (wheels lifted)")
print("Place the rover on its start spot: back toward the bucket, square to it.")

try:
    while True:
        try:
            tick()
            if oc_test_requested and not running:
                oc_test_requested = False
                oc_test()
            if running:
                show_mode()
                run()
        except StopRequested:
            safe_state()
            show_mode()
            print("Stopped by remote. Press POWER to start again.")
        except Jammed:
            motors.stop()
        time.sleep_ms(20)
finally:
    safe_state()
    led.value(0)
    rgb.off()
    print("Program ended: everything off.")
