# hx711_display.py - load cell value on the screen. Run in Thonny.
# Needs hx711.py and screen.py saved on the board.
import time
from hx711 import HX711
from screen import Screen

lc = HX711(5, 6, cal=1.0)  # DT=GPIO5, SCK=GPIO6
scr = Screen()
lc.tare()  # empty scale

while True:
    g = lc.grams()
    print(g)
    scr.show("%.1f g" % g)
    time.sleep_ms(200)
