# hx711_display.py - load cell value on the screen. Run in Thonny.
# Needs hx711.py and screen.py saved on the board.
import time, math
from machine import I2C, Pin
from loadCellFirm import HX711
from ultrasonicFirm import Ultrasonic
from lsm6dsox import LSM6DSOX
from screen import Screen

scr = Screen()  # must be first: it powers the STEMMA QT port (GPIO21) the IMU runs on
lc = HX711(5, 6, cal=1000.0)  # DT=GPIO5, SCK=GPIO6
us = Ultrasonic(9, 10)  # TRIG=GPIO9, ECHO=GPIO10
i2c = I2C(0, scl=Pin(41), sda=Pin(42))
imu = LSM6DSOX(i2c, address=0x6A if 0x6A in i2c.scan() else 0x6B)
lc.tare()  # empty scale

while True:
    g = lc.grams()
    
    d = us.cm_median()
    dist = "no echo" if d is None else "%.1f cm" % d
    
    ax, ay, az = imu.accel()  # in g (1 g = 9.81 m/s^2)
    gx, gy, gz = imu.gyro()   # in deg/s
    a = math.sqrt(ax * ax + ay * ay + az * az)  # ~1.00 when still
    w = math.sqrt(gx * gx + gy * gy + gz * gz)  # ~0 when still
    
    print(g, d, (ax, ay, az), (gx, gy, gz))
    scr.show("%.1f g\n%s\nA %.2f g\nG %.0f dps" % (g, dist, a, w))
    
    time.sleep_ms(50)

