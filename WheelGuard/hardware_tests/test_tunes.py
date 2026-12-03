# test_tunes.py - plays the alarm tune as soon as you press Run in Thonny.
# Press Stop (Ctrl-C) to stop: the speaker is switched off and cleaned up.
# Needs pwm_tunes.py and bachnotes.py on the board.
import time
import pwm_tunes

pwm_tunes.start_tune()
pwm_tunes.start_tune()  # second call must do nothing (no restart, no new timer)
print("playing:", pwm_tunes.is_playing())

try:
    while True:  # main loop stays free while the tune plays in the background
        time.sleep(1)
except KeyboardInterrupt:
    pass
finally:
    pwm_tunes.stop_tune()
    pwm_tunes.stop_tune()  # second call must be safe
    print("stopped, playing:", pwm_tunes.is_playing())
