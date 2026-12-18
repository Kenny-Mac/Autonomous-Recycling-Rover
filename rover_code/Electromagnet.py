# Electromagnet.py - magnet switched by the IRLZ44N (Q5)
# Pin: GP26 (J2 ribbon pin 8)
from machine import Pin

class Electromagnet:
    def __init__(self, pin=26):
        self.pin = Pin(pin, Pin.OUT, value=0)

    def on(self):
        self.pin.value(1)

    def off(self):
        self.pin.value(0)
