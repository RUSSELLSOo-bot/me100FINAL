# hx711.py - load cell through an HX711. Save this file to the board.
# Use:  from hx711 import HX711
#       lc = HX711(5, 6, cal=420)   # DT pin, SCK pin, counts per gram
#       lc.tare()                   # empty scale
#       lc.grams()                  # -> weight in grams
from machine import Pin, disable_irq, enable_irq


class HX711:
    def __init__(self, dt_pin=5, sck_pin=6, cal=1.0):
        self.dt = Pin(dt_pin, Pin.IN)
        self.sck = Pin(sck_pin, Pin.OUT, value=0)
        self.cal = cal  # counts per gram: known weight on, cal = counts / grams
        self.offset = 0
        self.read()  # first reading after power-up is unreliable

    def read(self):  # one raw signed reading
        while self.dt.value(): pass
        i = disable_irq()  # SCK high > 60 us would corrupt the reading
        v = 0
        for _ in range(24):
            self.sck(1); self.sck(0)
            v = v << 1 | self.dt.value()
        self.sck(1); self.sck(0)  # gain 128
        enable_irq(i)
        return v - (1 << 24) if v & 0x800000 else v

    def read_median(self, n=5):  # drops spikes
        return sorted(self.read() for _ in range(n))[n // 2]

    def tare(self, n=15):
        self.offset = self.read_median(n)

    def counts(self, n=5):  # raw counts minus tare (use for calibration)
        return self.read_median(n) - self.offset

    def grams(self, n=5):
        return self.counts(n) / self.cal
