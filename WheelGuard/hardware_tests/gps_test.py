# gps_test.py - GPS alone, readings printed to the terminal. Run in Thonny.
# Needs gps.py on the board. Feather ESP32 V2 wiring (same as wheel_espnow.py):
#   GPS VIN -> 3V, GND -> GND, GPS TX -> board RX (GPIO7), GPS RX -> board TX (GPIO8)
# First fix needs open sky and can take 1-2 minutes (module LED blinks while searching).
import time
from gps import GPS

GPS_TX, GPS_RX = 8, 7        # board TX pin, board RX pin
SHOW_RAW = 5                 # print this many raw NMEA lines first (proves bytes arrive)

gps = GPS(GPS_TX, GPS_RX)
print("GPS test: TX=%d RX=%d, 9600 baud. Ctrl+C to stop." % (GPS_TX, GPS_RX))

# ---- 1: raw sentences, straight off the UART (before the parser sees them) ----
t0, shown, buf = time.ticks_ms(), 0, b""
while shown < SHOW_RAW and time.ticks_diff(time.ticks_ms(), t0) < 5000:
    n = gps.uart.any()
    if n:
        buf += gps.uart.read(n)
        while b"\n" in buf and shown < SHOW_RAW:
            line, buf = buf.split(b"\n", 1)
            print("raw:", line.strip())
            shown += 1
    time.sleep_ms(20)
if shown == 0:
    print("NO BYTES in 5 s -> check power, GND, and that GPS TX goes to board RX (GPIO7)")

# ---- 2: parsed readings once a second ----
start = time.ticks_ms()
first_fix = None
while True:
    t_end = time.ticks_add(time.ticks_ms(), 1000)
    while time.ticks_diff(t_end, time.ticks_ms()) > 0:
        gps.update()                     # keep draining the UART during the second
        time.sleep_ms(20)
    secs = time.ticks_diff(time.ticks_ms(), start) // 1000
    if not gps.got_data:
        print("%4ds  no valid NMEA (wiring / baud?)" % secs)
    elif not gps.valid:
        print("%4ds  searching... sats %d" % (secs, gps.sats))
    else:
        if first_fix is None:
            first_fix = secs
            print("%4ds  FIRST FIX" % secs)
        print("%4ds  lat %.6f  lon %.6f  sats %d" % (secs, gps.lat, gps.lon, gps.sats))
