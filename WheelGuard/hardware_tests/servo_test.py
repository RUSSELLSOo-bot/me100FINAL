# servo_test.py - sweeps the MG996R back and forth at a constant angular velocity,
# forever. Press Stop (Ctrl-C) in Thonny to stop. Needs servo.py on the board.
import time
from servo import Servo

SPEED = 30.0          # deg/s
LOW, HIGH = 0, 180    # sweep range (deg)
STEP_MS = 20          # one new position every 20 ms (= the 50 Hz servo frame)

s = Servo(12)  # signal on GPIO12
deg, direction = float(LOW), 1
try:
    while True:
        s.angle(deg)
        time.sleep_ms(STEP_MS)
        deg += direction * SPEED * STEP_MS / 1000
        if deg >= HIGH or deg <= LOW:   # turn around at the ends
            deg = max(LOW, min(HIGH, deg))
            direction = -direction
finally:
    s.off()
    s.deinit()
    print("stopped")
