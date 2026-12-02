# wheel/state_machine.py
# -----------------------------------------------------------------------------
# The security state machine. Pure decision logic: it never touches hardware.
# Upload to /wheel/state_machine.py.
#
# Inputs : the event dict from SensorManager.get_events() and the time "now".
#          ARM / DISARM requests from the command handler.
# Outputs: self.state, previous_state, state_entry_time, transition_reason,
#          a short transition log, and an optional on_transition callback
#          (used by WheelSystem to start calibration, by the bench to print).
#
#   DISARMED --ARM--> ARMING --calibration ok--> IDLE
#                        |--calibration fail/cancel--> DISARMED
#   IDLE --tampering--> TAMPERING --5 s quiet--> IDLE
#   IDLE/TAMPERING --stolen--> STOLEN   (latched: only DISARM leaves it)
#   any state --DISARM--> DISARMED
# -----------------------------------------------------------------------------

from common.constants import (
    DISARMED, ARMING, IDLE, TAMPERING, STOLEN,
    R_FORCE_WARNING, R_FORCE_CRITICAL, R_MOTION, R_SUSTAINED_MOTION,
    R_SEPARATION, R_GPS_DISPLACED, R_CMD_ARM, R_CMD_DISARM,
    R_CALIBRATION_OK, R_CALIBRATION_FAIL, R_ARM_CANCELLED,
    R_ACTIVITY_CLEARED, R_ARM_TIMEOUT, R_NONE,
    CAL_OK, CAL_FAIL,
)
from common.timing import PersistenceTimer, ticks_diff

LOG_SIZE = 20


def tampering_reasons(ev):
    """Moderate suspicious activity -> reason bits (0 = none)."""
    r = 0
    if ev.get("force_warning"):
        r |= R_FORCE_WARNING
    if ev.get("motion_detected"):
        r |= R_MOTION
    if ev.get("separation_detected"):
        r |= R_SEPARATION
    return r


def stolen_reasons(ev):
    """Strong theft evidence -> reason bits (0 = none).

    stolen = force_critical
          or (force_warning and separation_detected)
          or sustained_motion
          or (motion_detected and gps_displaced)
    """
    r = 0
    if ev.get("force_critical"):
        r |= R_FORCE_CRITICAL
    if ev.get("force_warning") and ev.get("separation_detected"):
        r |= R_FORCE_WARNING | R_SEPARATION
    if ev.get("sustained_motion"):
        r |= R_SUSTAINED_MOTION
    if ev.get("motion_detected") and ev.get("gps_displaced"):
        r |= R_MOTION | R_GPS_DISPLACED
    return r


class SecurityStateMachine:

    def __init__(self, cfg, now=0, on_transition=None):
        self.cfg = cfg
        self.state = DISARMED            # prototype default at power-up
        self.previous_state = DISARMED
        self.state_entry_time = now
        self.transition_reason = R_NONE
        self.on_transition = on_transition   # fn(old, new, reason, now)
        self.log = []                        # last LOG_SIZE (now, old, new, reason)
        self._clear_timer = PersistenceTimer(cfg.TAMPER_CLEAR_MS)

    # ---- user requests (called by the command handler) ----------------------

    def request_arm(self, now):
        """ARM is only accepted from DISARMED. Returns True if accepted."""
        if self.state != DISARMED:
            return False
        self._go(ARMING, R_CMD_ARM, now)
        return True

    def request_disarm(self, now):
        """DISARM works from every state (including the latched STOLEN)."""
        if self.state == DISARMED:
            return True
        reason = R_CMD_DISARM
        if self.state == ARMING:
            reason |= R_ARM_CANCELLED
        self._go(DISARMED, reason, now)
        return True

    # ---- periodic update ------------------------------------------------------

    def update(self, ev, now):
        s = self.state

        if s == ARMING:
            cal = ev.get("calibration")
            if cal == CAL_OK:
                self._go(IDLE, R_CALIBRATION_OK, now)
            elif cal == CAL_FAIL:
                self._go(DISARMED, R_CALIBRATION_FAIL, now)
            elif ticks_diff(now, self.state_entry_time) > self.cfg.ARM_TIMEOUT_MS:
                self._go(DISARMED, R_CALIBRATION_FAIL | R_ARM_TIMEOUT, now)
            return

        if s == IDLE or s == TAMPERING:
            stolen = stolen_reasons(ev)
            if stolen:                         # STOLEN has priority
                self._go(STOLEN, stolen, now)
                return
            tamper = tampering_reasons(ev)
            if s == IDLE:
                if tamper:
                    self._go(TAMPERING, tamper, now)
            else:  # TAMPERING: return to IDLE after a continuous quiet period
                if self._clear_timer.update(not tamper, now):
                    self._go(IDLE, R_ACTIVITY_CLEARED, now)
            return

        # DISARMED: sensors still run, but nothing raises an alarm.
        # STOLEN: latched. Normal readings do NOT clear it; only DISARM does.

    # ---- helpers ---------------------------------------------------------------

    def time_in_state(self, now):
        return ticks_diff(now, self.state_entry_time)

    def clear_progress(self, now):
        """0..1 progress of the TAMPERING -> IDLE quiet timer (for displays)."""
        if self.state != TAMPERING:
            return 0.0
        return self._clear_timer.progress(now)

    def _go(self, new, reason, now):
        old = self.state
        self.previous_state = old
        self.state = new
        self.state_entry_time = now
        self.transition_reason = reason
        self._clear_timer.reset()
        self.log.append((now, old, new, reason))
        if len(self.log) > LOG_SIZE:
            self.log.pop(0)
        if self.on_transition:
            self.on_transition(old, new, reason, now)
