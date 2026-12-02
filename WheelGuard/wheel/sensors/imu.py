# wheel/sensors/imu.py
# -----------------------------------------------------------------------------
# IMU interface (accelerometer + gyroscope). Upload to /wheel/sensors/imu.py.
#
# Any IMU class (mock or real) must provide:
#     read(now) -> ((ax, ay, az), (gx, gy, gz))  or None if the read failed
#         accel in m/s^2  (at rest, magnitude is about 9.81)
#         gyro  in deg/s
#
# A real driver must convert from the chip's raw units into these units.
# -----------------------------------------------------------------------------


class Imu:
    """Interface. Subclass this for the real driver."""

    def read(self, now):
        raise NotImplementedError


class HardwareImu(Imu):
    """PLACEHOLDER for the real driver (pass 2).

    IMU model and I2C wiring are not decided: see config.IMU_MODEL,
    IMU_I2C_ID, IMU_SDA_PIN, IMU_SCL_PIN (>>> REQUIRES CONFIGURATION <<<).
    """

    def __init__(self, cfg):
        raise NotImplementedError("IMU driver not written yet: "
                                  "set SIMULATION_MODE = True")
