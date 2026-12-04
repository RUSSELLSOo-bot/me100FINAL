# gps.py - PA1615D GPS module (NMEA over UART, 9600 baud). Save this file to the board.
# Use:  from gps import GPS
#       gps = GPS(1, 2)    # board TX pin, board RX pin
#       gps.update()       # call often: reads whatever arrived, never waits
#       gps.valid, gps.lat, gps.lon, gps.sats
# Wiring: VCC->3V, GND->GND, module TX->GPIO2 (board RX), module RX->GPIO1 (board TX).
# First fix needs open sky and can take a minute or more (the LED blinks while searching).
from machine import UART


class GPS:
    def __init__(self, tx_pin=1, rx_pin=2, baud=9600, uart_id=1):
        self.uart = UART(uart_id, baud, tx=tx_pin, rx=rx_pin)
        self.buf = b""
        self.lat = self.lon = None   # degrees, + = N / E
        self.valid = False           # True only with a real fix
        self.sats = 0                # satellites used
        self.got_data = False        # any good sentence received yet

    def update(self):
        n = self.uart.any()
        if n:
            self.buf += self.uart.read(n)
            while b"\n" in self.buf:
                line, self.buf = self.buf.split(b"\n", 1)
                self._parse(line.strip())
            if len(self.buf) > 200:  # garbage with no newline
                self.buf = b""

    def read(self, now=None):  # same format as wheel/sensors/gps.py
        self.update()
        if not self.got_data:
            return None
        return {"lat": self.lat, "lon": self.lon,
                "valid": self.valid and self.lat is not None}

    def _parse(self, line):
        try:
            s = line.decode()
            body, cs = s[1:].split("*")
        except Exception:
            return
        x = 0
        for c in body:
            x ^= ord(c)
        if not s.startswith("$") or "%02X" % x != cs[:2].upper():
            return  # bad checksum
        f = body.split(",")
        self.got_data = True
        kind = f[0][2:]  # GPRMC / GNRMC -> RMC
        if kind == "RMC" and len(f) > 6:
            self.valid = f[2] == "A"
            if self.valid:
                self.lat = _deg(f[3], f[4])
                self.lon = _deg(f[5], f[6])
        elif kind == "GGA" and len(f) > 7:
            self.sats = int(f[7] or 0)


def _deg(v, hemi):  # NMEA ddmm.mmmm -> decimal degrees
    if not v:
        return None
    d = v.find(".") - 2
    deg = int(v[:d]) + float(v[d:]) / 60
    return -deg if hemi in ("S", "W") else deg
