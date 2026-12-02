# wheel/alarm_manager.py
# -----------------------------------------------------------------------------
# Drives the LED / speaker / optional servo from the security state.
# Upload to /wheel/alarm_manager.py.
#
#   State      LED                     Speaker
#   DISARMED   off                     off
#   ARMING     double-blink pattern    off
#   IDLE       off                     off
#   TAMPERING  1 Hz slow flash         off (chirps if SPEAKER_IN_TAMPERING)
#   STOLEN     4 Hz rapid flash        repeating siren
#
# Interface:
#   update(state, now)  call every loop pass; never blocks
#   silence()           mute the speaker. Does NOT change the security state
#                       and does NOT stop sensor monitoring.
#   reset()             clear silence and restart patterns. Never clears STOLEN
#                       (the alarm simply keeps going if still STOLEN).
#
# A fresh escalation into STOLEN clears any earlier silence.
#
# Output devices are any objects with set(on) (and servo.set_position(name)).
# Mock versions that print to the Thonny console are at the bottom.
# -----------------------------------------------------------------------------

from common.constants import DISARMED, ARMING, TAMPERING, STOLEN, state_name
from common.timing import ticks_diff

# Patterns are lists of (output_on, duration_ms) segments that repeat.
P_OFF = ((False, 1000),)


def _flash(hz):
    half = int(500 // hz)
    return ((True, half), (False, half))


P_ARMING = ((True, 100), (False, 100), (True, 100), (False, 700))
P_CHIRP = ((True, 100), (False, 1900))


def pattern_value(pattern, elapsed_ms):
    """Is the output on at this point in a repeating pattern?"""
    total = 0
    for _, d in pattern:
        total += d
    t = elapsed_ms % total
    for on, d in pattern:
        if t < d:
            return on
        t -= d
    return False


class AlarmManager:

    def __init__(self, cfg, led, speaker, servo=None, log=print):
        self.cfg = cfg
        self.led = led
        self.speaker = speaker
        self.servo = servo if cfg.SERVO_ENABLED else None
        self.log = log
        self.muted = False
        self.led_on = False
        self.speaker_on = False
        self._state = None
        self._start = 0
        self._led_pattern = P_OFF
        self._spk_pattern = P_OFF
        self._p_tamper = _flash(cfg.TAMPER_LED_HZ)
        self._p_stolen = _flash(cfg.STOLEN_LED_HZ)
        self._p_siren = ((True, cfg.SPEAKER_ON_MS), (False, cfg.SPEAKER_OFF_MS))

    def update(self, state, now):
        if state != self._state:
            self._enter(state, now)

        elapsed = ticks_diff(now, self._start)
        led = pattern_value(self._led_pattern, elapsed)
        spk = pattern_value(self._spk_pattern, elapsed) and not self.muted

        # Only touch the hardware when something actually changes
        if led != self.led_on:
            self.led_on = led
            self.led.set(led)
        if spk != self.speaker_on:
            self.speaker_on = spk
            self.speaker.set(spk)

    def silence(self):
        if not self.muted:
            self.muted = True
            self.log("[ALARM] Speaker silenced (security state unchanged)")

    def reset(self):
        """Clear the silence override and restart the current patterns."""
        self.muted = False
        self._state = None       # forces _enter() on the next update
        self.log("[ALARM] Alarm outputs reset")

    # -------------------------------------------------------------------------
    def _enter(self, state, now):
        prev = self._state
        self._state = state
        self._start = now

        if state == STOLEN:
            if prev != STOLEN and self.muted:
                self.muted = False   # new escalation clears earlier silence
            self._led_pattern = self._p_stolen
            self._spk_pattern = self._p_siren
            desc = "LED rapid %d Hz, speaker siren" % self.cfg.STOLEN_LED_HZ
        elif state == TAMPERING:
            self._led_pattern = self._p_tamper
            self._spk_pattern = P_CHIRP if self.cfg.SPEAKER_IN_TAMPERING else P_OFF
            desc = "LED slow %d Hz, speaker %s" % (
                self.cfg.TAMPER_LED_HZ,
                "chirp" if self.cfg.SPEAKER_IN_TAMPERING else "off")
        elif state == ARMING:
            self._led_pattern = P_ARMING
            self._spk_pattern = P_OFF
            desc = "LED calibration blink, speaker off"
        else:   # DISARMED, IDLE
            if state == DISARMED:
                self.muted = False
            self._led_pattern = P_OFF
            self._spk_pattern = P_OFF
            desc = "LED off, speaker off"

        if self.servo is not None:
            self.servo.set_position("raised" if state == STOLEN else "rest")

        if prev is not None or state != DISARMED:
            self.log("[ALARM] %s: %s" % (state_name(state), desc))


# =============================================================================
# Mock output devices (simulation). They only print when the value changes.
# LED flashing would flood the console, so the LED is quiet unless verbose.
# =============================================================================
class MockOutput:
    def __init__(self, name, verbose=False, log=print):
        self.name = name
        self.verbose = verbose
        self.log = log
        self.on = False

    def set(self, on):
        if on != self.on:
            self.on = on
            if self.verbose:
                self.log("[%s] %s" % (self.name, "ON" if on else "OFF"))


class MockServo:
    def __init__(self, log=print):
        self.log = log
        self.position = "rest"

    def set_position(self, name):
        if name != self.position:
            self.position = name
            self.log("[SERVO] indicator -> %s" % name)
