# pwm_tunes.py - non-blocking alarm tune (ME100 Lab 6 PWM Tunes). Save to the board.
# Needs bachnotes.py (the `bach` list of frequencies) on the board.
# Use:  import pwm_tunes
#       pwm_tunes.start_tune()   # returns immediately, plays in the background
#       pwm_tunes.stop_tune()
from machine import Pin, PWM, Timer
from bachnotes import bach

SPEAKER_PIN = 11

pwm = None
tim = None
i = 0


def tune_cb(timer):
    global i
    pwm.freq(bach[i])
    i += 1
    if i >= len(bach):
        i = 0


def start_tune():
    global pwm, tim, i
    if tim is not None:
        return  # already playing
    i = 0
    pwm = PWM(Pin(SPEAKER_PIN), freq=131, duty=512)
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
