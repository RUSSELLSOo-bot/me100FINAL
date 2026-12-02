# common/timing.py
# -----------------------------------------------------------------------------
# Timing helpers shared by both boards. Upload to /common/timing.py.
#
# On the ESP32 this uses MicroPython's own time.ticks_ms / ticks_diff /
# ticks_add. On a PC (desktop test bench, tests) those functions do not exist,
# so equivalent fallbacks with the same wrap-around behaviour are defined.
# The fallback code simply never runs on the ESP32.
#
# Nothing here blocks or sleeps. Every class takes "now" (a ticks_ms value)
# as an argument, which lets tests and the bench drive time with FakeClock.
# -----------------------------------------------------------------------------

import time

if hasattr(time, "ticks_ms"):
    # ---- MicroPython (the real board) ----
    ticks_ms = time.ticks_ms
    ticks_diff = time.ticks_diff
    ticks_add = time.ticks_add
else:
    # ---- CPython fallback (PC only) ----
    # MicroPython on ESP32 wraps ticks at 2**30, so mimic that.
    _TICKS_PERIOD = 1 << 30
    _TICKS_MAX = _TICKS_PERIOD - 1
    _TICKS_HALF = _TICKS_PERIOD // 2
    _start = time.monotonic()

    def ticks_ms():
        return int((time.monotonic() - _start) * 1000) & _TICKS_MAX

    def ticks_add(ticks, delta):
        return (ticks + delta) & _TICKS_MAX

    def ticks_diff(a, b):
        """Signed difference a - b, correct across wrap-around."""
        d = (a - b) & _TICKS_MAX
        if d >= _TICKS_HALF:
            d -= _TICKS_PERIOD
        return d


class Clock:
    """Real clock: now() returns the current ticks_ms()."""

    def now(self):
        return ticks_ms()


class FakeClock:
    """Manually driven clock for tests, simulation and the PC bench.

    Time only moves when you call advance(), so tests are deterministic
    and never have to wait in real time.
    """

    def __init__(self, start_ms=0):
        self._now = start_ms

    def now(self):
        return self._now

    def advance(self, ms):
        self._now = ticks_add(self._now, int(ms))
        return self._now

    def set(self, ms):
        self._now = ms


class PersistenceTimer:
    """Detects a Boolean condition that stays True continuously for a time.

        t = PersistenceTimer(500)
        active = t.update(condition, now)   # True once held >= 500 ms

    Any False sample restarts the timer.
    """

    def __init__(self, duration_ms):
        self.duration_ms = duration_ms
        self._start = None
        self.active = False

    def update(self, condition, now):
        if condition:
            if self._start is None:
                self._start = now
            self.active = ticks_diff(now, self._start) >= self.duration_ms
        else:
            self._start = None
            self.active = False
        return self.active

    def reset(self):
        self._start = None
        self.active = False

    def elapsed(self, now):
        """How long the condition has currently been True (0 if not)."""
        if self._start is None:
            return 0
        return ticks_diff(now, self._start)

    def progress(self, now):
        """0.0 .. 1.0 fraction of the required duration (for displays)."""
        if self._start is None:
            return 0.0
        if self.duration_ms <= 0:
            return 1.0
        p = self.elapsed(now) / self.duration_ms
        return 1.0 if p > 1.0 else p


class GapTolerantTimer:
    """Like PersistenceTimer, but short dips (<= gap_ms) do not restart it.

    Used for motion: real shaking passes through zero many times a second.
    Only time BETWEEN true samples counts, so the gap never makes a short
    spike look longer than it was:  a 150 ms spike counts as 150 ms.
    """

    def __init__(self, duration_ms, gap_ms):
        self.duration_ms = duration_ms
        self.gap_ms = gap_ms
        self._start = None
        self._last = None
        self.active = False

    def update(self, condition, now):
        if condition:
            if self._start is None or ticks_diff(now, self._last) > self.gap_ms:
                self._start = now           # new burst
            self._last = now
        elif self._start is not None and ticks_diff(now, self._last) > self.gap_ms:
            self._start = None              # burst ended
        self.active = (self._start is not None and
                       ticks_diff(self._last, self._start) >= self.duration_ms)
        return self.active

    def reset(self):
        self._start = None
        self._last = None
        self.active = False

    def elapsed(self, now):
        if self._start is None:
            return 0
        return ticks_diff(self._last, self._start)

    def progress(self, now):
        if self._start is None:
            return 0.0
        if self.duration_ms <= 0:
            return 1.0
        p = self.elapsed(now) / self.duration_ms
        return 1.0 if p > 1.0 else p


class Periodic:
    """Tells a subsystem when its next update is due.

        imu_timer = Periodic(1000 // 50)     # 50 Hz
        if imu_timer.due(now): read_imu()

    If the loop falls far behind, it resynchronises instead of firing a
    burst of catch-up updates.
    """

    def __init__(self, interval_ms):
        self.interval_ms = max(1, int(interval_ms))
        self._next = None

    @staticmethod
    def from_hz(hz):
        return Periodic(1000 // hz)

    def due(self, now):
        if self._next is None:
            self._next = ticks_add(now, self.interval_ms)
            return True
        late = ticks_diff(now, self._next)
        if late < 0:
            return False
        if late >= self.interval_ms:
            self._next = ticks_add(now, self.interval_ms)   # resync
        else:
            self._next = ticks_add(self._next, self.interval_ms)
        return True

    def reset(self):
        self._next = None
