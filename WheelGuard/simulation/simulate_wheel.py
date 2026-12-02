# simulation/simulate_wheel.py
# -----------------------------------------------------------------------------
# Scripted run through the 16 required scenarios using mock sensors, a mock
# radio and a FakeClock (so it finishes instantly; nothing waits in real time).
# Prints every transition in the format:
#
#     [3000 ms] ARMING -> IDLE
#     Reason: Calibration complete
#
# and a PASS/FAIL summary at the end.
#
# Run on PC:   python simulation/simulate_wheel.py
# Run on ESP:  upload common/, wheel/, tests/runner.py, simulation/ then Run in
#              Thonny.
# -----------------------------------------------------------------------------

try:
    from tests.runner import add_project_root
except ImportError:  # running from inside simulation/ on a PC
    import os, sys
    sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
    from tests.runner import add_project_root
add_project_root()

from tests.runner import step
from common.constants import (
    DISARMED, ARMING, IDLE, TAMPERING, STOLEN, state_name,
    CMD_ARM, CMD_DISARM, CMD_SILENCE, CMD_RESET_ALARM, CMD_REQUEST_STATUS,
    ACK_OK, ACK_DUPLICATE, ack_name, command_name,
)
from common.protocol import (encode_command, encode_heartbeat, decode_packet,
                             PKT_ACK, PKT_TELEMETRY)
from common.timing import FakeClock
from wheel import config
from wheel.wheel_system import build_simulated_system

PEER = config.PAIRED_HANDHELD_MAC
results = []


class Sim:
    """A fresh simulated wheel + a tiny fake handheld."""

    def __init__(self):
        self.clock = FakeClock(0)
        self.system, self.mocks = build_simulated_system(config, 0, log=print)
        self.seq = 0
        self.acks = []

    @property
    def state(self):
        return self.system.sm.state

    def run(self, ms):
        # Fake handheld sends a heartbeat each second so the link looks alive
        end = self.clock.now() + ms
        while self.clock.now() < end:
            if self.clock.now() % 1000 == 0:
                self.system.comm.inject(encode_heartbeat(self.seq), PEER)
            step(self.system, self.clock, 10)
            self._collect()

    def command(self, cmd, seq=None, mac=PEER, raw=None):
        if seq is None:
            self.seq += 1
            seq = self.seq
        data = raw if raw is not None else encode_command(seq, cmd)
        print("  >> handheld sends %s (seq %d)" % (command_name(cmd), seq))
        self.system.comm.inject(data, mac)
        self.run(20)
        return seq

    def _collect(self):
        for raw in self.system.comm.pop_sent():
            p = decode_packet(raw)
            if p and p["type"] == PKT_ACK:
                self.acks.append(p)
                print("  << ACK seq %d %s: %s" % (
                    p["seq"], command_name(p["cmd"]), ack_name(p["status"])))

    def arm(self):
        self.command(CMD_ARM)
        self.run(config.CALIBRATION_MS + 200)


def check(name, cond, detail=""):
    results.append((name, bool(cond)))
    print("  %s  %s %s" % ("PASS" if cond else "FAIL", name, detail))


def scenario(title):
    print("\n" + "=" * 64)
    print(title)
    print("=" * 64)


# =============================================================================

def s01_startup():
    scenario("1. Startup in DISARMED")
    s = Sim()
    s.run(500)
    check("starts DISARMED", s.state == DISARMED)


def s02_disarmed_movement():
    scenario("2. Movement while DISARMED does not alarm")
    s = Sim()
    s.mocks.shake()
    s.run(5000)
    check("still DISARMED", s.state == DISARMED)
    check("motion is still monitored", s.system.sensors.get_events()["sustained_motion"])
    check("speaker off", not s.system.alarm.speaker_on)


def s03_05_arm_calibrate_idle():
    scenario("3-5. ARM command -> calibration -> IDLE")
    s = Sim()
    s.command(CMD_ARM)
    check("ARMING after ARM", s.state == ARMING)
    s.run(config.CALIBRATION_MS + 200)
    check("IDLE after calibration", s.state == IDLE)
    check("baseline force recorded", s.system.sensors.f0 is not None,
          "(F0 = %s)" % s.system.sensors.f0)


def s06_07_tamper_and_clear():
    scenario("6-7. Moderate motion -> TAMPERING, 5 s quiet -> IDLE")
    s = Sim()
    s.arm()
    s.mocks.shake()
    s.run(1000)
    check("TAMPERING after 1 s motion", s.state == TAMPERING)
    s.mocks.still()
    s.run(config.TAMPER_CLEAR_MS - 500)
    check("still TAMPERING before 5 s", s.state == TAMPERING)
    s.run(1000)
    check("back to IDLE after 5 s quiet", s.state == IDLE)


def s08_sustained_motion():
    scenario("8. Sustained motion -> STOLEN")
    s = Sim()
    s.arm()
    s.mocks.shake()
    s.run(4000)
    check("STOLEN", s.state == STOLEN)
    check("siren pattern active", s.system.alarm._spk_pattern == s.system.alarm._p_siren)


def s09_10_critical_force_latched():
    scenario("9-10. Critical force loss -> STOLEN directly; normal readings keep it")
    s = Sim()
    s.arm()
    s.mocks.load_cell.force = 20.0
    s.run(1000)
    check("STOLEN directly from IDLE",
          s.state == STOLEN and s.system.sm.previous_state == IDLE)
    s.mocks.at_rest()
    s.run(15000)
    check("STOLEN stays latched", s.state == STOLEN)


def s11_silence():
    scenario("11. SILENCE does not change the security state")
    s = Sim()
    s.arm()
    s.mocks.load_cell.force = 0.0
    s.run(1000)
    s.command(CMD_SILENCE)
    s.run(2000)
    check("still STOLEN", s.state == STOLEN)
    check("speaker silent", not s.system.alarm.speaker_on)
    check("LED still flashing", s.system.alarm._led_pattern == s.system.alarm._p_stolen)
    s.command(CMD_RESET_ALARM)
    s.run(1000)
    check("RESET_ALARM does not clear STOLEN", s.state == STOLEN)


def s12_disarm_everywhere():
    scenario("12. DISARM from every state")
    for target in (DISARMED, ARMING, IDLE, TAMPERING, STOLEN):
        s = Sim()
        if target != DISARMED:
            s.command(CMD_ARM)
        if target in (IDLE, TAMPERING, STOLEN):
            s.run(config.CALIBRATION_MS + 200)
        if target == TAMPERING:
            s.mocks.shake()
            s.run(600)
        if target == STOLEN:
            s.mocks.load_cell.force = 0.0
            s.run(1000)
        reached = s.state == target
        s.command(CMD_DISARM)
        check("DISARM from %s" % state_name(target),
              reached and s.state == DISARMED)


def s13_comm_loss():
    scenario("13. Communication loss while armed")
    s = Sim()
    s.arm()
    s.system.comm.link_up = False
    s.run(10000)
    check("link reported lost", not s.system.comm_ok)
    check("no STOLEN from comm loss alone", s.state == IDLE)
    s.mocks.load_cell.force = 0.0
    s.run(1000)
    check("still detects theft with no link", s.state == STOLEN)


def s14_invalid_sensors():
    scenario("14. Invalid sensor measurements")
    s = Sim()
    s.arm()
    s.mocks.ultrasonic.valid = False
    s.mocks.gps.fix = False
    s.run(3000)
    ev = s.system.sensors.get_events()
    check("sensor_fault raised", ev["sensor_fault"])
    check("no theft from invalid data", s.state == IDLE)
    s.mocks.load_cell.valid = False
    s.mocks.imu.valid = False
    s.run(3000)
    check("still IDLE with all sensors invalid", s.state == IDLE)


def s15_calibration_failure():
    scenario("15. Calibration failure")
    s = Sim()
    s.mocks.load_cell.valid = False
    s.arm()
    check("back to DISARMED (load cell invalid)", s.state == DISARMED)
    s = Sim()
    s.mocks.shake()
    s.arm()
    check("back to DISARMED (moving while arming)", s.state == DISARMED)


def s16_bad_commands():
    scenario("16. Repeated and malformed commands")
    s = Sim()
    seq = s.command(CMD_ARM)
    s.run(config.CALIBRATION_MS + 200)
    s.command(CMD_DISARM)
    n_before = len(s.system.sm.log)
    s.command(CMD_ARM, seq=seq)          # replay old ARM
    check("duplicate ARM not executed", s.state == DISARMED
          and len(s.system.sm.log) == n_before)
    check("duplicate ACKed as DUPLICATE", s.acks[-1]["status"] == ACK_DUPLICATE)
    s.command(CMD_ARM, raw=b'{"t":"C","s":')            # truncated
    s.command(CMD_ARM, raw=b'{"t":"C","s":99,"c":42}')  # unknown command
    s.command(CMD_ARM, raw=b'\xff\xfe garbage')
    s.command(CMD_ARM, mac=b"\x66\x66\x66\x66\x66\x66")  # stranger
    check("malformed/unauthorised ignored", s.state == DISARMED)
    h = s.system.commands
    check("counters", h.count_malformed == 3 and h.count_unauthorized == 1,
          "(malformed=%d unauthorized=%d)" % (h.count_malformed,
                                              h.count_unauthorized))
    s.command(CMD_REQUEST_STATUS)
    check("REQUEST_STATUS acknowledged", s.acks[-1]["status"] == ACK_OK)


def main():
    for fn in (s01_startup, s02_disarmed_movement, s03_05_arm_calibrate_idle,
               s06_07_tamper_and_clear, s08_sustained_motion,
               s09_10_critical_force_latched, s11_silence, s12_disarm_everywhere,
               s13_comm_loss, s14_invalid_sensors, s15_calibration_failure,
               s16_bad_commands):
        fn()
    passed = len([r for r in results if r[1]])
    print("\n" + "=" * 64)
    print("SIMULATION SUMMARY: %d / %d checks passed" % (passed, len(results)))
    for name, ok in results:
        if not ok:
            print("  FAILED: " + name)
    print("=" * 64)


main()
