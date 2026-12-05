# pwm_tunes.py - non-blocking alarm: highest and lowest bach note, alternating every 250 ms.
# Needs bachnotes.py (the `bach` list of frequencies) on the board.
# Use:  import pwm_tunes
#       pwm_tunes.start_tune()   # returns immediately, plays in the background
#       pwm_tunes.stop_tune()
from machine import Pin, PWM, Timer
from bachnotes import bach

SPEAKER_PIN = 25
NOTES = (max(bach), min(f for f in bach if f > 0))  # highest, lowest (0 = rest, skipped)

pwm = None
tim = None
i = 0


def tune_cb(timer):
    global i
    i = 1 - i                    # 0 -> 1 -> 0 -> ...
    pwm.freq(NOTES[i])


def start_tune():
    global pwm, tim, i
    if tim is not None:
        return  # already playing
    i = 0
    pwm = PWM(Pin(SPEAKER_PIN), freq=NOTES[0], duty=512)
    tim = Timer(1)
    tim.init(period=250, mode=Timer.PERIODIC, callback=tune_cb)


def stop_tune():
    global pwm, tim
    if tim is not None:
        tim.deinit()
        tim = None
    if pwm is not None:
        pwm.duty(0)
        pwm.deinit()
        pwm = None


def is_playing():
    return tim is not None
