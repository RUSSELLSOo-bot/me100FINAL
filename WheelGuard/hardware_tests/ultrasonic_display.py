# ultrasonic_display.py - ultrasonic distance on the screen. Run in Thonny.
# Needs ultrasonic.py and screen.py saved on the board.
import time
from ultrasonic import Ultrasonic
from screen import Screen

us = Ultrasonic(9, 10)  # TRIG=GPIO9, ECHO=GPIO10
scr = Screen()

while True:
    d = us.cm_median()
    print(d)
    scr.show("no echo" if d is None else "%.1f cm" % d)
    time.sleep_ms(100)
