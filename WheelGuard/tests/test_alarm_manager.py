# tests/test_alarm_manager.py — LED/speaker patterns, silence, reset.
# Run on PC:   python tests/test_alarm_manager.py
# Run on ESP:  open in Thonny and press Run

try:
    from tests.runner import add_project_root
except ImportError:  # running from inside tests/ on a PC
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from tests.runner import add_project_root
add_project_root()

from tests.runner import run, quiet
from common.constants import DISARMED, ARMING, IDLE, TAMPERING, STOLEN
from wheel import config
from wheel.alarm_manager import AlarmManager, MockOutput


class CountingOutput(MockOutput):
    def __init__(self):
        MockOutput.__init__(self, "x", log=quiet)
        self.changes = 0

    def set(self, on):
        if on != self.on:
            self.changes += 1
        MockOutput.set(self, on)


def make():
    led, spk = CountingOutput(), CountingOutput()
    return AlarmManager(config, led, spk, log=quiet), led, spk


def run_for(am, state, start, ms, dt=10):
    """Returns (led on-ms, speaker on-ms) over the period."""
    led_ms = spk_ms = 0
    for t in range(start, start + ms, dt):
        am.update(state, t)
        led_ms += dt if am.led_on else 0
        spk_ms += dt if am.speaker_on else 0
    return led_ms, spk_ms


def test_off_states():
    for st in (DISARMED, IDLE):
        am, led, spk = make()
        assert run_for(am, st, 0, 2000) == (0, 0)


def test_tampering_slow_flash_no_speaker():
    am, led, spk = make()
    led_ms, spk_ms = run_for(am, TAMPERING, 0, 4000)
    assert spk_ms == 0
    assert 1900 <= led_ms <= 2100, led_ms
    assert 7 <= led.changes <= 9, led.changes      # 4 cycles at 1 Hz


def test_stolen_rapid_flash_and_siren():
    am, led, spk = make()
    led_ms, spk_ms = run_for(am, STOLEN, 0, 4000)
    assert 31 <= led.changes <= 33, led.changes    # 16 cycles at 4 Hz
    assert spk_ms > 2000


def test_arming_pattern():
    am, led, spk = make()
    run_for(am, ARMING, 0, 1000)
    assert led.changes >= 3 and spk.changes == 0


def test_silence_keeps_led_and_state():
    am, led, spk = make()
    run_for(am, STOLEN, 0, 500)
    am.silence()
    led_ms, spk_ms = run_for(am, STOLEN, 500, 2000)
    assert spk_ms == 0 and led_ms > 0
    assert am.muted


def test_escalation_clears_silence():
    am, led, spk = make()
    run_for(am, TAMPERING, 0, 500)
    am.silence()
    led_ms, spk_ms = run_for(am, STOLEN, 500, 1000)
    assert not am.muted and spk_ms > 0


def test_reset_unmutes_but_alarm_continues_while_stolen():
    am, led, spk = make()
    run_for(am, STOLEN, 0, 500)
    am.silence()
    run_for(am, STOLEN, 500, 500)
    am.reset()
    led_ms, spk_ms = run_for(am, STOLEN, 1000, 1000)
    assert spk_ms > 0 and not am.muted


def test_disarm_turns_everything_off():
    am, led, spk = make()
    run_for(am, STOLEN, 0, 300)
    assert run_for(am, DISARMED, 300, 1000) == (0, 0)


TESTS = [test_off_states, test_tampering_slow_flash_no_speaker,
         test_stolen_rapid_flash_and_siren, test_arming_pattern,
         test_silence_keeps_led_and_state, test_escalation_clears_silence,
         test_reset_unmutes_but_alarm_continues_while_stolen,
         test_disarm_turns_everything_off]

if __name__ == "__main__":
    run("test_alarm_manager", TESTS)
