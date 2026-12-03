# ultrasonic.py - RCWL-1601 ultrasonic sensor. Save this file to the board.
# Use:  from ultrasonic import Ultrasonic
#       us = Ultrasonic(9, 10)   # TRIG pin, ECHO pin
#       us.cm()                  # -> distance in cm, or None if no echo
# Wiring: VCC->3V, GND->GND, TRIG->GPIO9, ECHO->GPIO10.
#         Power it from 3V (not USB/5V) so ECHO stays at 3.3 V: no divider needed.
import time
from machine import Pin, time_pulse_us


class Ultrasonic:
    def __init__(self, trig_pin=9, echo_pin=10, timeout_us=25000):
        self.trig = Pin(trig_pin, Pin.OUT, value=0)
        self.echo = Pin(echo_pin, Pin.IN)
        self.timeout = timeout_us  # 25 ms covers ~4 m

    def read(self, now=None):  # same signature as wheel/sensors interface
        return self.cm()

    def cm(self):
        self.trig(1); time.sleep_us(10); self.trig(0)  # 10 us trigger pulse
        t = time_pulse_us(self.echo, 1, self.timeout)
        if t < 0:
            return None  # no echo / timeout
        return t * 0.0343 / 2  # speed of sound, there and back

    def cm_median(self, n=5):  # drops spikes; None if most readings failed
        r = []
        for _ in range(n):
            d = self.cm()
            if d is not None:
                r.append(d)
            time.sleep_ms(30)  # let echoes from the last ping die out
        return sorted(r)[len(r) // 2] if len(r) > n // 2 else None
