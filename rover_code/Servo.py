# Servo.py - hobby servo on any pin, 50 Hz
#   Servo()                          -> GP14, 180-degree servo (bin, MG996R)
#   Servo(pin=15, range_deg=270)     -> GP15, 270-degree servo
from machine import Pin, PWM

class Servo:
    def __init__(self, pin=14, range_deg=180, min_us=500, max_us=2500):
        self.pwm = PWM(Pin(pin))
        self.pwm.freq(50)
        self.range_deg = range_deg   # full travel of this servo
        self.min_us = min_us         # pulse at 0 degrees
        self.max_us = max_us         # pulse at full travel

    def angle(self, deg):
        """0 to range_deg. 500-2500 us pulse spread over the servo's travel.
        Angles past range_deg are allowed (your bin uses 200 on a 180 servo)."""
        deg = max(0, deg)
        pulse_us = self.min_us + deg * (self.max_us - self.min_us) // self.range_deg
        self.pwm.duty_u16(pulse_us * 65535 // 20000)

    def off(self):
        """Stop sending pulses (servo goes limp)."""
        self.pwm.duty_u16(0)
