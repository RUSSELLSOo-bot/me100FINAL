# gps_display.py - GPS fix on the screen. Run in Thonny.
# Needs gps.py and screen.py saved on the board.
import time
from gps import GPS
from screen import Screen

scr = Screen()
gps = GPS(1, 2)  # board TX=GPIO1, RX=GPIO2

while True:
    gps.update()
    if not gps.got_data:
        txt = "GPS\nno data\n(check\nwiring)"
    elif not gps.valid:
        txt = "GPS\nsearching\nsats %d" % gps.sats
    else:
        txt = "GPS FIX\n%.5f\n%.5f\nsats %d" % (gps.lat, gps.lon, gps.sats)
    print(txt.replace("\n", "  "))
    scr.show(txt)
    time.sleep_ms(500)
