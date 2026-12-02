# wheel/sensors/mock_sensors.py
# -----------------------------------------------------------------------------
# Simulated sensors. They implement exactly the same read(now) interface as
# the real drivers, so SensorManager cannot tell the difference.
#
# Set the public attributes to whatever you want the "sensor" to report:
#     lc = MockLoadCell();  lc.force = 40.0     # clamp loosened
#     lc.valid = False                          # reading fails -> None
#
# Used by the PC test bench, the tests and simulate_wheel.py. Optional on the
# ESP32 (only needed if you want to run the simulation on the board).
# -----------------------------------------------------------------------------

from wheel.sensors.load_cell import LoadCell
from wheel.sensors.ultrasonic import Ultrasonic
from wheel.sensors.imu import Imu
from wheel.sensors.gps import Gps, offset_latlon

DEFAULT_FORCE = 100.0          # N
DEFAULT_DISTANCE = 10.0        # cm
DEFAULT_ACCEL = (0.0, 0.0, 9.81)
DEFAULT_GYRO = (0.0, 0.0, 0.0)
HOME_LAT = 37.8719             # arbitrary example coordinates
HOME_LON = -122.2585


class MockLoadCell(LoadCell):
    def __init__(self, force=DEFAULT_FORCE):
        self.force = force
        self.valid = True

    def read(self, now):
        return self.force if self.valid else None


class MockUltrasonic(Ultrasonic):
    def __init__(self, distance=DEFAULT_DISTANCE):
        self.distance = distance
        self.valid = True

    def read(self, now):
        return self.distance if self.valid else None


class MockImu(Imu):
    def __init__(self):
        self.accel = DEFAULT_ACCEL
        self.gyro = DEFAULT_GYRO
        self.valid = True

    def read(self, now):
        if not self.valid:
            return None
        return (tuple(self.accel), tuple(self.gyro))


class MockGps(Gps):
    """Position is set as metres north/east of HOME for convenience."""

    def __init__(self):
        self.north_m = 0.0
        self.east_m = 0.0
        self.fix = True

    def read(self, now):
        lat, lon = offset_latlon(HOME_LAT, HOME_LON, self.north_m, self.east_m)
        return {"lat": lat, "lon": lon, "valid": self.fix}


class MockSensorSet:
    """Convenience bundle of all four mocks, with handy presets."""

    def __init__(self):
        self.load_cell = MockLoadCell()
        self.ultrasonic = MockUltrasonic()
        self.imu = MockImu()
        self.gps = MockGps()

    def at_rest(self):
        self.load_cell.force = DEFAULT_FORCE
        self.load_cell.valid = True
        self.ultrasonic.distance = DEFAULT_DISTANCE
        self.ultrasonic.valid = True
        self.imu.accel = DEFAULT_ACCEL
        self.imu.gyro = DEFAULT_GYRO
        self.imu.valid = True
        self.gps.north_m = 0.0
        self.gps.east_m = 0.0
        self.gps.fix = True

    def shake(self):
        """Moderate continuous motion (above both IMU thresholds)."""
        self.imu.accel = (4.0, 0.0, 9.81)
        self.imu.gyro = (0.0, 0.0, 60.0)

    def still(self):
        self.imu.accel = DEFAULT_ACCEL
        self.imu.gyro = DEFAULT_GYRO
