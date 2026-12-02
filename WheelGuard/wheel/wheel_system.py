# wheel/wheel_system.py
# -----------------------------------------------------------------------------
# Wires all wheel subsystems together. ONE call to tick(now) is one pass of
# the main loop:
#
#     1. receive commands      (CommandHandler, bounded per tick)
#     2. read sensors          (SensorManager, each at its own rate)
#     3. state machine update  (50 Hz)
#     4. alarm outputs         (50 Hz)
#     5. telemetry             (5 Hz, or immediately after a state change)
#
# Upload to /wheel/wheel_system.py. The PC test bench, simulate_wheel.py and
# the future wheel/main.py all use this same class, so the logic you test on
# the PC is exactly the logic that runs on the board.
# -----------------------------------------------------------------------------

from common.constants import (
    ARMING, DISARMED, CMD_ARM, CMD_DISARM, CMD_SILENCE,
    CMD_RESET_ALARM, CMD_REQUEST_STATUS, ACK_OK, ACK_REJECTED,
    state_name, reasons_to_text, calfail_to_text, R_CALIBRATION_FAIL,
)
from common.protocol import encode_telemetry
from common.timing import Periodic, ticks_diff
from wheel.state_machine import SecurityStateMachine
from wheel.command_handler import CommandHandler


class WheelSystem:

    def __init__(self, cfg, sensors, alarm, comm, now=0, log=print):
        self.cfg = cfg
        self.sensors = sensors
        self.alarm = alarm
        self.comm = comm
        self.log = log
        self.listeners = []     # extra fn(old, new, reason, now) callbacks

        self.sm = SecurityStateMachine(cfg, now, on_transition=self._on_transition)
        self.commands = CommandHandler(cfg.PAIRED_HANDHELD_MAC, self._execute,
                                       lambda: self.sm.state, log=log)

        self._sm_period = Periodic.from_hz(cfg.STATE_MACHINE_HZ)
        self._alarm_period = Periodic.from_hz(cfg.ALARM_HZ)
        self._tx_period = Periodic.from_hz(cfg.TELEMETRY_HZ)
        self._send_now = False
        self.tx_seq = 0
        self.last_telemetry = None
        self.last_telemetry_bytes = None
        self.comm_ok = False      # communication health, separate from security

    # -------------------------------------------------------------------------
    def tick(self, now):
        # 1. commands (bounded so a flood of packets cannot stall the loop)
        for _ in range(self.cfg.MAX_RX_PER_TICK):
            item = self.comm.receive()
            if item is None:
                break
            ack = self.commands.handle(item[0], item[1], now)
            if ack is not None:
                self.comm.send(ack)

        # 2. sensors
        self.sensors.update(now)

        # 3. state machine
        if self._sm_period.due(now):
            self.sm.update(self.sensors.get_events(), now)

        # 4. alarm outputs (also right away after a transition)
        if self._alarm_period.due(now) or self._send_now:
            self.alarm.update(self.sm.state, now)

        # 5. telemetry
        if self._send_now or self._tx_period.due(now):
            self._send_now = False
            self._transmit()

        # communication health (never changes the security state)
        last = self.commands.last_peer_rx
        ok = last is not None and ticks_diff(now, last) < self.cfg.COMM_TIMEOUT_MS
        if ok != self.comm_ok:
            self.comm_ok = ok
            self.log("[COMM] Handheld link %s (security state stays %s)" % (
                "OK" if ok else "LOST", state_name(self.sm.state)))

    # -------------------------------------------------------------------------
    def _execute(self, cmd, now):
        """Runs a command that already passed CommandHandler's checks."""
        if cmd == CMD_ARM:
            return ACK_OK if self.sm.request_arm(now) else ACK_REJECTED
        if cmd == CMD_DISARM:
            self.sm.request_disarm(now)
            return ACK_OK
        if cmd == CMD_SILENCE:
            self.alarm.silence()
            self._send_now = True
            return ACK_OK
        if cmd == CMD_RESET_ALARM:
            self.alarm.reset()     # never clears the latched STOLEN state
            self._send_now = True
            return ACK_OK
        if cmd == CMD_REQUEST_STATUS:
            self._send_now = True
            return ACK_OK
        return ACK_REJECTED

    def _on_transition(self, old, new, reason, now):
        text = reasons_to_text(reason)
        if reason & R_CALIBRATION_FAIL and self.sensors.cal_fail_reason:
            text += " (%s)" % calfail_to_text(self.sensors.cal_fail_reason)
        self.log("[%d ms] %s -> %s\nReason: %s\n" % (
            now, state_name(old), state_name(new), text))

        # Calibration is owned by the sensor manager; the state machine only
        # decides WHEN, this glue code tells the sensors.
        if new == ARMING:
            self.sensors.start_calibration(now)
        elif old == ARMING:
            self.sensors.cancel_calibration()
        if new == DISARMED:
            self.sensors.clear_baseline()

        self._send_now = True     # important change: transmit immediately
        for fn in self.listeners:
            fn(old, new, reason, now)

    def _transmit(self):
        s = self.sensors
        tel = {
            "seq": self.tx_seq,
            "state": self.sm.state,
            "reason": self.sm.transition_reason,
            "force": s.force,
            "force_loss": s.force_loss,
            "distance": s.distance,
            "accel": s.accel,
            "gyro": s.gyro,
            "lat": s.lat,
            "lon": s.lon,
            "gps_valid": s.gps_valid,
            "alarm_muted": self.alarm.muted,
            "fault_flags": s.fault_flags,
        }
        self.tx_seq = (self.tx_seq + 1) & 0xFFFF
        data = encode_telemetry(tel)
        self.last_telemetry = tel
        self.last_telemetry_bytes = data
        self.comm.send(data)


def build_simulated_system(cfg, now=0, log=print):
    """Everything wired with mocks. Returns (system, mock_sensor_set)."""
    from wheel.sensors.mock_sensors import MockSensorSet
    from wheel.sensor_manager import SensorManager
    from wheel.alarm_manager import AlarmManager, MockOutput, MockServo
    from wheel.communication import MockCommunication

    mocks = MockSensorSet()
    sensors = SensorManager(cfg, mocks.load_cell, mocks.ultrasonic,
                            mocks.imu, mocks.gps)
    alarm = AlarmManager(cfg, MockOutput("LED", log=log),
                         MockOutput("SPEAKER", log=log), MockServo(log=log),
                         log=log)
    system = WheelSystem(cfg, sensors, alarm, MockCommunication(), now, log)
    return system, mocks
