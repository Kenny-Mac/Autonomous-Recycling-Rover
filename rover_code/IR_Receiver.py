# IR_Receiver.py - NEC IR decoder (remote + beacons) on the TSOP38238
# Pin: GP16. Edges are timestamped by a HARD interrupt into a ring buffer, so
# the timing stays exact even while other code blocks the CPU (ultrasonic
# time_pulse_us, reflectance timing). Decoding happens in read()/clear()/broken,
# which main.py calls often (tick -> check_ir).
#
# Nov 20 (logs/ir_data_1.txt, rover still, aimed at the beacon, 8 s each):
#   old soft-IRQ decoder: idle 35 clean / 0 broken, with ultrasonic pings 0 clean / 22 broken
#   this decoder:         idle 36 clean / 0 broken, with ultrasonic pings 38 clean / 0 broken
#
# Same API as before: read() -> (address, command) or None, clear(), .codes,
# .broken (frames that started but came in garbled - like ir_beacon_test.py's
# "undecoded" count). Also .lead_us / .mark_us of the last good frame (receiver
# output pulse lengths), and .read_mark_us = mark of the code read() just returned.
# With the hood on, mark is ~585 us aimed straight at a beacon and ~480 us at the
# beam edge (logs/ir_hood_1.txt) - main.py aims by it.
from machine import Pin
from array import array
import time

_N = 256                         # ring buffer of edges (one NEC frame is ~68 edges)
_t = array("L", [0] * _N)
_lv = bytearray(_N)
_w = [0]

def _irq(p):                     # HARD IRQ: no allocation here
    i = _w[0]
    _t[i & 0xFF] = time.ticks_us()
    _lv[i & 0xFF] = p.value()
    _w[0] = i + 1

class IRReceiver:
    QUEUE = 40                   # newest codes kept until read() (~8 s of beacon frames)

    def __init__(self, pin=16):
        self.pin = Pin(pin, Pin.IN, Pin.PULL_UP)
        self.codes = []          # list of (address, command)
        self._broken = 0
        self.lead_us = 0
        self.mark_us = 0
        self._marks = []         # bit-burst length of each waiting code (same order as codes)
        self.read_mark_us = 0    # bit-burst length of the code read() just returned
        self._r = _w[0]
        self._st = 0             # 0 idle, 1 leader burst seen, 2 receiving bits
        self.pin.irq(trigger=Pin.IRQ_FALLING | Pin.IRQ_RISING, handler=_irq, hard=True)

    # ---- broken count (decodes pending edges first) ----
    @property
    def broken(self):
        self._poll()
        return self._broken

    @broken.setter
    def broken(self, v):
        self._poll()
        self._broken = v

    # ---- decoder ----
    def _fail(self):
        if self._st:
            self._broken += 1
        self._st = 0

    def _poll(self):
        w = _w[0]
        if w - self._r > _N - 4:                 # buffer overrun (not polled for ~0.5 s)
            self._r = w - 8
            self._fail()
        while self._r + 1 < w:
            a, b = self._r & 0xFF, (self._r + 1) & 0xFF
            self._step(_lv[a], time.ticks_diff(_t[b], _t[a]))
            self._r += 1

    def _step(self, lvl, d):
        """lvl = output level (0 = IR burst) that lasted d us. NEC: 9 ms burst +
        4.5 ms space, then 32 x (560 us burst + 560 / 1690 us space), LSB first."""
        if lvl == 0 and 7000 < d < 11000:        # start burst
            self._fail()
            self._st, self._lead = 1, d
            return
        st = self._st
        if st == 0:
            return
        if st == 1:
            if lvl == 1 and 3500 < d < 5500:
                self._st, self._bits, self._val, self._msum, self._want = 2, 0, 0, 0, 0
            else:
                self._st = 0                     # repeat code (2.25 ms) or junk
            return
        if lvl != self._want:
            self._fail(); return
        if lvl == 0:                             # bit burst
            if not 300 < d < 900:
                self._fail(); return
            self._msum += d
            self._want = 1
            return
        if 300 < d < 900:
            bit = 0
        elif 1300 < d < 2000:
            bit = 1
        else:
            self._fail(); return
        self._val |= bit << self._bits
        self._bits += 1
        self._want = 0
        if self._bits == 32:
            self._st = 0
            v = self._val
            addr, addr_inv = v & 0xFF, (v >> 8) & 0xFF
            cmd, cmd_inv = (v >> 16) & 0xFF, (v >> 24) & 0xFF
            if cmd ^ cmd_inv != 0xFF:
                self._broken += 1                # corrupted
                return
            if addr ^ addr_inv != 0xFF:
                addr = v & 0xFFFF                # extended NEC address
            self.lead_us, self.mark_us = self._lead, self._msum // 32
            if len(self.codes) >= self.QUEUE:
                self.codes.pop(0)
                if self._marks:
                    self._marks.pop(0)
            self.codes.append((addr, cmd))
            self._marks.append(self.mark_us)

    # ---- same API as before ----
    def read(self):
        """Oldest waiting (address, command), or None if nothing new."""
        self._poll()
        if self.codes:
            self.read_mark_us = self._marks.pop(0) if self._marks else 0
            return self.codes.pop(0)
        return None

    def clear(self):
        self._poll()
        self.codes = []
        self._marks = []
