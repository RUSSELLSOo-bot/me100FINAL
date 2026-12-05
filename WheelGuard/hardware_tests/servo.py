# servo.py - MG996R servo. Save this file to the board.
# Use:  from servo import Servo
#       s = Servo(12)       # signal pin
#       s.angle(30)         # move to 30 degrees (0..180)
#       s.off()             # stop driving it (servo goes limp, saves power)
# Wiring: brown->GND, red->5-6 V supply (NOT the 3V pin), orange->GPIO12.
#         MG996R can pull >1 A: use a separate 5-6 V supply (4xAA, or a 5 V
#         2 A USB supply) and connect its GND to the Feather's GND.
from machine import Pin, PWM


class Servo:
    # Tower Pro MG996R datasheet: 1.0 ms = one end, 1.5 ms = middle, 2.0 ms = other end.
    # Going outside 1-2 ms pushes it into its end stop -> strain and jitter.
    def __init__(self, pin=12, min_us=1000, max_us=2000, max_deg=180):
        self.pin = pin
        self.pwm = PWM(Pin(pin), freq=50, duty_u16=0)  # 50 Hz, no pulse yet
        self.min_us, self.max_us, self.max_deg = min_us, max_us, max_deg

    def angle(self, deg):
        deg = max(0, min(self.max_deg, deg))
        us = self.min_us + (self.max_us - self.min_us) * deg / self.max_deg
        self.pwm.duty_ns(int(us * 1000))

    def off(self):
        self.pwm.duty_u16(0)

    def deinit(self):
        self.pwm.deinit()
        Pin(self.pin, Pin.OUT, value=0)  # hold the signal low: a floating wire picks up
                                         # noise that the servo reads as pulses -> jitter
