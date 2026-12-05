# servo_speaker_test.py - plays the alarm tune AND sweeps the servo at the same time.
# Press Stop (Ctrl-C) in Thonny to stop both. Needs pwm_tunes.py, bachnotes.py, servo.py.
# Feather ESP32-S3 TFT: speaker GPIO11 (set in pwm_tunes.py), servo GPIO12.
import time
import pwm_tunes
from servo import Servo

SERVO_PIN = 12

SPEED = 180.0          # deg/s
LOW, HIGH = 90, 180    # sweep range (deg)
STEP_MS = 20          # one new position per 50 Hz servo frame
PAUSE_MS = 300        # rest at each end

print("speaker GPIO%d, servo GPIO%d" % (pwm_tunes.SPEAKER_PIN, SERVO_PIN))
s = Servo(SERVO_PIN)
pwm_tunes.start_tune()   # plays in the background (timer)
deg, direction = float(LOW), 1
try:
    while True:
        s.angle(deg)
        time.sleep_ms(STEP_MS)
        deg += direction * SPEED * STEP_MS / 1000
        if deg >= HIGH or deg <= LOW:   # turn around at the ends, after a short rest
            deg = max(LOW, min(HIGH, deg))
            direction = -direction
            s.angle(deg)
            time.sleep_ms(PAUSE_MS)
finally:
    pwm_tunes.stop_tune()
    s.off()
    s.deinit()
    print("stopped")
