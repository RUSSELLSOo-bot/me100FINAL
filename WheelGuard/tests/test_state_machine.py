# tests/test_state_machine.py — state machine on its own (fake event dicts)
# and the full wheel system with mock sensors (fake clock, no waiting).
# Run on PC:   python tests/test_state_machine.py
# Run on ESP:  open in Thonny and press Run

try:
    from tests.runner import add_project_root
except ImportError:  # running from inside tests/ on a PC
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from tests.runner import add_project_root
add_project_root()

from tests.runner import run, quiet, step
from common.constants import (
    DISARMED, ARMING, IDLE, TAMPERING, STOLEN, CAL_OK, CAL_FAIL, CAL_RUNNING,
    R_MOTION, R_SUSTAINED_MOTION, R_FORCE_CRITICAL, R_FORCE_WARNING,
    R_SEPARATION, R_GPS_DISPLACED, R_ACTIVITY_CLEARED, R_CALIBRATION_FAIL,
    R_ARM_CANCELLED, CMD_ARM, CMD_DISARM, CALFAIL_ULTRASONIC,
)
from common.protocol import encode_command
from common.timing import FakeClock
from wheel import config
from wheel.state_machine import SecurityStateMachine
from wheel.wheel_system import build_simulated_system


def quiet_events(**kw):
    ev = {"force_warning": False, "force_critical": False,
          "motion_detected": False, "sustained_motion": False,
          "separation_detected": False, "gps_displaced": False,
          "sensor_fault": False, "fault_flags": 0, "calibration": 0}
    ev.update(kw)
    return ev


def armed_sm():
    sm = SecurityStateMachine(config, 0)
    sm.request_arm(0)
    sm.update(quiet_events(calibration=CAL_OK), 10)
    assert sm.state == IDLE
    return sm


# ---- state machine alone ----------------------------------------------------

def test_starts_disarmed():
    assert SecurityStateMachine(config, 0).state == DISARMED


def test_disarmed_ignores_activity():
    sm = SecurityStateMachine(config, 0)
    sm.update(quiet_events(motion_detected=True, sustained_motion=True,
                           force_critical=True), 100)
    assert sm.state == DISARMED


def test_calibration_fail_returns_disarmed():
    sm = SecurityStateMachine(config, 0)
    sm.request_arm(0)
    sm.update(quiet_events(calibration=CAL_FAIL), 10)
    assert sm.state == DISARMED
    assert sm.transition_reason & R_CALIBRATION_FAIL


def test_arm_timeout():
    sm = SecurityStateMachine(config, 0)
    sm.request_arm(0)
    sm.update(quiet_events(calibration=CAL_RUNNING), config.ARM_TIMEOUT_MS + 1)
    assert sm.state == DISARMED


def test_cancel_arming():
    sm = SecurityStateMachine(config, 0)
    sm.request_arm(0)
    sm.request_disarm(5)
    assert sm.state == DISARMED and sm.transition_reason & R_ARM_CANCELLED


def test_idle_to_tampering():
    sm = armed_sm()
    sm.update(quiet_events(motion_detected=True), 100)
    assert sm.state == TAMPERING and sm.transition_reason == R_MOTION


def test_stolen_beats_tampering():
    sm = armed_sm()
    sm.update(quiet_events(motion_detected=True, force_critical=True), 100)
    assert sm.state == STOLEN
    assert sm.transition_reason & R_FORCE_CRITICAL


def test_combined_rules():
    sm = armed_sm()
    sm.update(quiet_events(force_warning=True, separation_detected=True), 100)
    assert sm.state == STOLEN
    assert sm.transition_reason == R_FORCE_WARNING | R_SEPARATION
    sm = armed_sm()
    sm.update(quiet_events(motion_detected=True, gps_displaced=True), 100)
    assert sm.transition_reason & R_GPS_DISPLACED


def test_gps_alone_is_not_theft():
    sm = armed_sm()
    sm.update(quiet_events(gps_displaced=True), 100)
    assert sm.state == IDLE


def test_tampering_clears_after_quiet_period():
    sm = armed_sm()
    sm.update(quiet_events(motion_detected=True), 100)
    t = 120
    while t < 100 + config.TAMPER_CLEAR_MS:
        sm.update(quiet_events(), t)
        t += 20
        assert sm.state == TAMPERING or t > 100 + config.TAMPER_CLEAR_MS
    sm.update(quiet_events(), t + 40)
    assert sm.state == IDLE and sm.transition_reason == R_ACTIVITY_CLEARED


def test_tampering_activity_restarts_quiet_timer():
    sm = armed_sm()
    sm.update(quiet_events(motion_detected=True), 0)
    sm.update(quiet_events(), 20)
    sm.update(quiet_events(), 4000)
    sm.update(quiet_events(separation_detected=True), 4010)  # brief activity
    sm.update(quiet_events(), 4020)
    sm.update(quiet_events(), 8000)
    assert sm.state == TAMPERING
    sm.update(quiet_events(), 9030)
    assert sm.state == IDLE


def test_stolen_latched():
    sm = armed_sm()
    sm.update(quiet_events(sustained_motion=True, motion_detected=True), 100)
    for t in range(200, 60000, 1000):
        sm.update(quiet_events(), t)
    assert sm.state == STOLEN


def test_disarm_from_every_state():
    for target in (DISARMED, ARMING, IDLE, TAMPERING, STOLEN):
        sm = SecurityStateMachine(config, 0)
        if target != DISARMED:
            sm.request_arm(0)
        if target in (IDLE, TAMPERING, STOLEN):
            sm.update(quiet_events(calibration=CAL_OK), 10)
        if target == TAMPERING:
            sm.update(quiet_events(motion_detected=True), 20)
        if target == STOLEN:
            sm.update(quiet_events(force_critical=True), 20)
        assert sm.state == target, (target, sm.state)
        sm.request_disarm(30)
        assert sm.state == DISARMED


def test_arm_rejected_when_armed():
    sm = armed_sm()
    assert not sm.request_arm(100)


# ---- full system with mock sensors -------------------------------------------

def new_system():
    clock = FakeClock(0)
    system, mocks = build_simulated_system(config, 0, log=quiet)
    return system, mocks, clock


_seq = [0]


def send(system, cmd):
    _seq[0] += 1
    system.comm.inject(encode_command(_seq[0], cmd), config.PAIRED_HANDHELD_MAC)


def arm(system, clock):
    send(system, CMD_ARM)
    step(system, clock, config.CALIBRATION_MS + 200)
    assert system.sm.state == IDLE, system.sm.state


def test_system_arm_and_calibrate():
    s, m, c = new_system()
    arm(s, c)
    assert abs(s.sensors.f0 - 100.0) < 1e-6


def test_system_single_spike_no_tampering():
    s, m, c = new_system()
    arm(s, c)
    m.imu.accel = (0, 0, 20.0)
    step(s, c, 100)            # 100 ms spike < 300 ms persistence
    m.still()
    step(s, c, 2000)
    assert s.sm.state == IDLE


def test_system_250ms_spike_no_tampering():
    s, m, c = new_system()
    arm(s, c)
    m.imu.accel = (0, 0, 20.0)
    step(s, c, 250)            # just under the 300 ms requirement
    m.still()
    step(s, c, 2000)
    assert s.sm.state == IDLE, "a short spike must not count as motion"


def test_system_oscillating_shake_counts_as_continuous():
    s, m, c = new_system()
    arm(s, c)
    for _ in range(40):        # 4 s of 60 ms on / 40 ms off
        m.shake()
        step(s, c, 60)
        m.still()
        step(s, c, 40)
    assert s.sm.state == STOLEN, s.sm.state


def test_system_motion_tampering_then_stolen():
    s, m, c = new_system()
    arm(s, c)
    m.shake()
    step(s, c, 600)
    assert s.sm.state == TAMPERING
    step(s, c, 3000)
    assert s.sm.state == STOLEN
    assert s.sm.transition_reason & R_SUSTAINED_MOTION


def test_system_force_critical_direct_stolen():
    s, m, c = new_system()
    arm(s, c)
    m.load_cell.force = 20.0    # 80 % loss
    step(s, c, 800)
    assert s.sm.state == STOLEN
    assert s.sm.previous_state == IDLE


def test_system_force_hysteresis():
    s, m, c = new_system()
    arm(s, c)
    m.load_cell.force = 84.0     # 16 % loss -> warning
    step(s, c, 800)
    assert s.sm.state == TAMPERING
    m.load_cell.force = 87.0     # 13 %: below 15 % but above 10 % off-level
    step(s, c, 6000)
    assert s.sm.state == TAMPERING, "hysteresis should keep warning on"
    m.load_cell.force = 95.0     # 5 % -> clears
    step(s, c, 5500)
    assert s.sm.state == IDLE


def test_system_invalid_ultrasonic_is_fault_not_theft():
    s, m, c = new_system()
    arm(s, c)
    m.ultrasonic.valid = False
    step(s, c, 3000)
    assert s.sm.state == IDLE
    assert s.sensors.get_events()["sensor_fault"]


def test_system_calibration_fails_without_ultrasonic():
    s, m, c = new_system()
    m.ultrasonic.valid = False
    send(s, CMD_ARM)
    step(s, c, config.CALIBRATION_MS + 200)
    assert s.sm.state == DISARMED
    assert s.sensors.cal_fail_reason & CALFAIL_ULTRASONIC


def test_system_arms_without_gps():
    s, m, c = new_system()
    m.gps.fix = False
    arm(s, c)


def test_system_comm_loss_does_not_trigger():
    s, m, c = new_system()
    arm(s, c)
    s.comm.link_up = False
    step(s, c, 10000)
    assert s.sm.state == IDLE
    assert not s.comm_ok


TESTS = [
    test_starts_disarmed, test_disarmed_ignores_activity,
    test_calibration_fail_returns_disarmed, test_arm_timeout, test_cancel_arming,
    test_idle_to_tampering, test_stolen_beats_tampering, test_combined_rules,
    test_gps_alone_is_not_theft, test_tampering_clears_after_quiet_period,
    test_tampering_activity_restarts_quiet_timer, test_stolen_latched,
    test_disarm_from_every_state, test_arm_rejected_when_armed,
    test_system_arm_and_calibrate, test_system_single_spike_no_tampering,
    test_system_250ms_spike_no_tampering,
    test_system_oscillating_shake_counts_as_continuous,
    test_system_motion_tampering_then_stolen,
    test_system_force_critical_direct_stolen, test_system_force_hysteresis,
    test_system_invalid_ultrasonic_is_fault_not_theft,
    test_system_calibration_fails_without_ultrasonic,
    test_system_arms_without_gps, test_system_comm_loss_does_not_trigger,
]

if __name__ == "__main__":
    run("test_state_machine", TESTS)
