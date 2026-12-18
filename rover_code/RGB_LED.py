# RGB_LED.py - 4-leg RGB LED that shows the rover's mode
# Wiring (each color leg through its own 220-330 ohm resistor):
#   Red   -> GP9
#   Green -> GP19   (Nov 21: the LED's green/blue legs are on 19/18 - Yellow showed
#   Blue  -> GP18    as magenta and Magenta as yellow - swapped here, no rewiring)
#   Long leg -> GND (common cathode) or 3V3 (common anode, set COMMON_ANODE)
#
# Plain ON/OFF pins, NOT PWM, on purpose:
#   GP18 shares PWM slice 1A with GP2 (right motor forward)
#   GP19 shares PWM slice 1B with GP3 (right motor backward)
# Using PWM here made the LED follow the motors and broke GP3.
# Brightness is now set only by the resistors (bigger resistor = dimmer).
from machine import Pin
import time

COMMON_ANODE = False     # True if the long leg goes to 3V3

COLORS = {               # (red, green, blue): 1 = on, 0 = off
    "Cyan":    (0, 1, 1),
    "Magenta": (1, 0, 1),
    "Yellow":  (1, 1, 0),
    "White":   (1, 1, 1),
    "Red":     (1, 0, 0),
    "Off":     (0, 0, 0),
}

class RGBLed:
    def __init__(self, r=9, g=19, b=18, brightness=None):
        # brightness is ignored now (kept so main.py doesn't need changing)
        self.pins = [Pin(p, Pin.OUT) for p in (r, g, b)]
        self.color = "Off"
        self.blinking = False
        self.alt = "Off"         # color shown in the "off" half of a blink
        self.lit = True
        self.last_flip = time.ticks_ms()
        self._show(self.color)

    def _show(self, name):
        for pin, on in zip(self.pins, COLORS.get(name, (0, 0, 0))):
            pin.value((1 - on) if COMMON_ANODE else on)

    def set(self, name, blink=False, alt="Off"):
        """Show a color: solid, or blinking (blink=True).
        alt = what shows between blinks, e.g. set("Cyan", True, "White")
        alternates Cyan / White."""
        self.color = name
        self.blinking = blink
        self.alt = alt
        self.lit = True
        self.last_flip = time.ticks_ms()
        self._show(name)

    def update(self):
        """Call often (the main loop does) to make blinking work."""
        if not self.blinking:
            return
        if time.ticks_diff(time.ticks_ms(), self.last_flip) >= 500:
            self.lit = not self.lit
            self.last_flip = time.ticks_ms()
            self._show(self.color if self.lit else self.alt)

    def flash(self, name, times=2):
        """Quick flashes (blocking, about 0.2 s each) for an event."""
        for _ in range(times):
            self._show(name)
            time.sleep_ms(100)
            self._show("Off")
            time.sleep_ms(100)
        self._show(self.color)

    def off(self):
        self.set("Off")
