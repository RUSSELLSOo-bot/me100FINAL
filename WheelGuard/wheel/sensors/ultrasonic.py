# wheel/sensors/ultrasonic.py
# -----------------------------------------------------------------------------
# Ultrasonic distance interface. Upload to /wheel/sensors/ultrasonic.py.
#
# Any ultrasonic class (mock or real) must provide:
#     read(now) -> distance in centimetres (float), or None on timeout/no echo
#
# read() must never block for long. A real driver should use a short echo
# timeout (e.g. machine.time_pulse_us with a timeout of a few ms).
# Out-of-range values are judged invalid by SensorManager using
# config.ULTRASONIC_MIN_CM / ULTRASONIC_MAX_CM.
# -----------------------------------------------------------------------------


class Ultrasonic:
    """Interface. Subclass this for the real driver."""

    def read(self, now):
        raise NotImplementedError


class HardwareUltrasonic(Ultrasonic):
    """PLACEHOLDER for the real driver (pass 2).

    Use config.ULTRASONIC_TRIG_PIN / ULTRASONIC_ECHO_PIN
    (>>> REQUIRES CONFIGURATION <<<).
    """

    def __init__(self, cfg):
        raise NotImplementedError("Ultrasonic driver not written yet: "
                                  "set SIMULATION_MODE = True")
