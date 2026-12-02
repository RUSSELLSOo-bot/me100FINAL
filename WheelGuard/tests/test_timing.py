# tests/test_timing.py — PersistenceTimer, Periodic, FakeClock, tick wrap-around.
# Run on PC:   python tests/test_timing.py
# Run on ESP:  open in Thonny and press Run (needs common/ and tests/ uploaded)

try:
    from tests.runner import add_project_root
except ImportError:  # running from inside tests/ on a PC
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from tests.runner import add_project_root
add_project_root()

from tests.runner import run
from common.timing import (FakeClock, PersistenceTimer, Periodic, GapTolerantTimer,
                           ticks_add, ticks_diff)


def test_fake_clock_advances():
    c = FakeClock(100)
    c.advance(50)
    assert c.now() == 150, c.now()


def test_persistence_requires_continuous_true():
    t = PersistenceTimer(500)
    assert not t.update(True, 0)
    assert not t.update(True, 499)
    assert t.update(True, 500)


def test_persistence_resets_on_false():
    t = PersistenceTimer(500)
    t.update(True, 0)
    t.update(True, 400)
    assert not t.update(False, 450)
    assert not t.update(True, 460)
    assert not t.update(True, 900)      # only 440 ms since restart
    assert t.update(True, 960)


def test_persistence_progress():
    t = PersistenceTimer(1000)
    t.update(True, 0)
    t.update(True, 250)
    p = t.progress(250)
    assert abs(p - 0.25) < 1e-6, p


def test_periodic_rate():
    p = Periodic(100)
    fired = [ms for ms in range(0, 1000, 10) if p.due(ms)]
    assert fired == [0, 100, 200, 300, 400, 500, 600, 700, 800, 900], fired


def test_periodic_resync_when_late():
    p = Periodic(100)
    p.due(0)
    assert p.due(1000)          # very late: fires once ...
    assert not p.due(1010)      # ... and does not burst to catch up
    assert p.due(1100)


def test_ticks_wraparound():
    # Close to the wrap point, the difference must still be small & positive
    big = ticks_add(0, -10)     # 10 ms before wrap
    later = ticks_add(big, 30)  # 20 ms after wrap
    assert ticks_diff(later, big) == 30, ticks_diff(later, big)
    assert ticks_diff(big, later) == -30


def test_persistence_across_wrap():
    start = ticks_add(0, -100)
    t = PersistenceTimer(150)
    t.update(True, start)
    assert t.update(True, ticks_add(start, 150))


def test_gap_timer_does_not_stretch_spike():
    t = GapTolerantTimer(300, 200)
    for ms in range(0, 160, 20):
        t.update(True, ms)          # 140 ms of true samples
    for ms in range(160, 600, 20):
        assert not t.update(False, ms), ms


def test_gap_timer_bridges_dips():
    t = GapTolerantTimer(300, 200)
    t.update(True, 0)
    t.update(False, 100)            # short dip
    t.update(True, 200)
    assert t.update(True, 300)


def test_gap_timer_long_gap_restarts():
    t = GapTolerantTimer(300, 200)
    t.update(True, 0)
    t.update(True, 250)
    t.update(False, 500)            # gap 250 > 200 -> burst over
    assert not t.update(True, 520)


TESTS = [test_gap_timer_does_not_stretch_spike, test_gap_timer_bridges_dips,
         test_gap_timer_long_gap_restarts,
         test_fake_clock_advances, test_persistence_requires_continuous_true,
         test_persistence_resets_on_false, test_persistence_progress,
         test_periodic_rate, test_periodic_resync_when_late,
         test_ticks_wraparound, test_persistence_across_wrap]

if __name__ == "__main__":
    run("test_timing", TESTS)
