# wheel/sensor_manager.py
# -----------------------------------------------------------------------------
# Turns RAW sensor readings into processed EVENT FLAGS for the state machine.
# Upload to /wheel/sensor_manager.py.
#
#   raw readings  (force N, distance cm, accel m/s^2, gyro deg/s, lat/lon)
#        |  validity checks  -> fault_flags
#        |  baselines (F0, d0, gravity direction, armed GPS position)
#        |  thresholds + hysteresis
#        |  PersistenceTimer (must stay true for N ms)
#        v
#   events = {force_warning, force_critical, motion_detected, sustained_motion,
#             separation_detected, gps_displaced, sensor_fault,
#             fault_flags, calibration}
#
# Each sensor is read at its own rate (config.*_HZ). Sensors are passed in as
# objects with a read(now) method, so mock and real drivers are swappable
# without touching this file or the state machine.
#
# Calibration (during ARMING) is non-blocking: start_calibration(now) begins
# collecting samples, every update() adds new samples, and after
# config.CALIBRATION_MS the result appears in events["calibration"].
# -----------------------------------------------------------------------------

import math

from common.constants import (
    CAL_IDLE, CAL_RUNNING, CAL_OK, CAL_FAIL,
    CALFAIL_LOAD_CELL, CALFAIL_LOW_FORCE, CALFAIL_ULTRASONIC, CALFAIL_IMU,
    CALFAIL_MOTION,
    FAULT_LOAD_CELL, FAULT_ULTRASONIC, FAULT_IMU, FAULT_GPS_NO_FIX,
    SENSOR_FAULT_MASK,
)
from common.timing import PersistenceTimer, GapTolerantTimer, Periodic, ticks_diff
from wheel.sensors.gps import distance_m


def _bad_number(x):
    # NaN is the only value not equal to itself; also reject +/- infinity.
    return x != x or x in (float("inf"), float("-inf"))


class Hysteresis:
    """Turns on at >= on_level, turns off only below off_level."""

    def __init__(self, on_level, off_level):
        self.on_level = on_level
        self.off_level = off_level
        self.on = False

    def update(self, value):
        if self.on:
            if value < self.off_level:
                self.on = False
        elif value >= self.on_level:
            self.on = True
        return self.on

    def reset(self):
        self.on = False


class SensorManager:

    def __init__(self, cfg, load_cell, ultrasonic, imu, gps):
        self.cfg = cfg
        self.load_cell = load_cell
        self.ultrasonic = ultrasonic
        self.imu = imu
        self.gps = gps

        # How often each sensor is read
        self._lc_period = Periodic.from_hz(cfg.LOAD_CELL_HZ)
        self._us_period = Periodic.from_hz(cfg.ULTRASONIC_HZ)
        self._imu_period = Periodic.from_hz(cfg.IMU_HZ)
        self._gps_period = Periodic.from_hz(cfg.GPS_HZ)

        # ---- latest RAW measurements (None = never read / invalid) ----
        self.force = None
        self.distance = None
        self.accel = None
        self.gyro = None
        self.lat = None
        self.lon = None
        self.gps_valid = False
        self.fault_flags = FAULT_GPS_NO_FIX   # nothing read yet

        # ---- baselines (set by calibration) ----
        self.baseline_ready = False
        self.f0 = None
        self.d0 = None
        self.g0 = None            # gravity vector at rest when armed
        self.gps0 = None          # (lat, lon) when armed, may arrive later

        # ---- derived values (for display / telemetry) ----
        self.force_loss = None
        self.distance_dev = None
        self.accel_disturbance = None
        self.gyro_mag = None
        self.tilt_deg = None
        self.gps_disp_m = None

        # ---- hysteresis + persistence ----
        self._warn_h = Hysteresis(cfg.FORCE_WARNING_LOSS,
                                  cfg.FORCE_WARNING_LOSS - cfg.FORCE_HYSTERESIS)
        self._crit_h = Hysteresis(cfg.FORCE_CRITICAL_LOSS,
                                  cfg.FORCE_CRITICAL_LOSS - cfg.FORCE_HYSTERESIS)
        self._sep_h = Hysteresis(cfg.SEPARATION_CM,
                                 cfg.SEPARATION_CM - cfg.SEPARATION_HYSTERESIS_CM)
        self.t_force_warn = PersistenceTimer(cfg.FORCE_PERSIST_MS)
        self.t_force_crit = PersistenceTimer(cfg.FORCE_PERSIST_MS)
        # Motion timers tolerate brief dips (shaking passes through zero)
        self.t_motion = GapTolerantTimer(cfg.MOTION_PERSIST_MS, cfg.MOTION_GAP_MS)
        self.t_sustained = GapTolerantTimer(cfg.SUSTAINED_MOTION_MS, cfg.MOTION_GAP_MS)
        self.t_separation = PersistenceTimer(cfg.SEPARATION_PERSIST_MS)
        self.t_gps = PersistenceTimer(cfg.GPS_PERSIST_MS)
        self.moving_raw = False   # instantaneous "above threshold" (for display)

        # ---- calibration ----
        self.cal_status = CAL_IDLE
        self.cal_fail_reason = 0
        self._cal_start = 0

        # The event dict is reused every update (avoids garbage on the ESP32)
        self.events = {
            "force_warning": False,
            "force_critical": False,
            "motion_detected": False,
            "sustained_motion": False,
            "separation_detected": False,
            "gps_displaced": False,
            "sensor_fault": False,
            "fault_flags": self.fault_flags,
            "calibration": CAL_IDLE,
        }

    # =========================================================================
    # Main entry point, called every loop pass
    # =========================================================================
    def update(self, now):
        new_lc = new_us = new_imu = False
        if self._lc_period.due(now):
            self._read_load_cell(now)
            new_lc = True
        if self._us_period.due(now):
            self._read_ultrasonic(now)
            new_us = True
        if self._imu_period.due(now):
            self._read_imu(now)
            new_imu = True
        if self._gps_period.due(now):
            self._read_gps(now)

        self._process(now)

        if self.cal_status == CAL_RUNNING:
            self._calibration_step(now, new_lc, new_us, new_imu)

        ev = self.events
        ev["fault_flags"] = self.fault_flags
        ev["sensor_fault"] = bool(self.fault_flags & SENSOR_FAULT_MASK)
        ev["calibration"] = self.cal_status

    def get_events(self):
        return self.events

    # =========================================================================
    # Raw reads + validity
    # =========================================================================
    def _set_fault(self, bit, bad):
        if bad:
            self.fault_flags |= bit
        else:
            self.fault_flags &= ~bit

    def _read_load_cell(self, now):
        f = self.load_cell.read(now)
        bad = (f is None or _bad_number(f) or f < self.cfg.LOAD_CELL_MIN_VALID)
        self._set_fault(FAULT_LOAD_CELL, bad)
        self.force = None if bad else float(f)

    def _read_ultrasonic(self, now):
        d = self.ultrasonic.read(now)
        bad = (d is None or _bad_number(d) or d < self.cfg.ULTRASONIC_MIN_CM
               or d > self.cfg.ULTRASONIC_MAX_CM)
        self._set_fault(FAULT_ULTRASONIC, bad)
        self.distance = None if bad else float(d)

    def _read_imu(self, now):
        r = self.imu.read(now)
        bad = r is None
        if not bad:
            try:
                a, g = r
                bad = len(a) != 3 or len(g) != 3
                for v in a + g:
                    if _bad_number(v):
                        bad = True
            except Exception:
                bad = True
        self._set_fault(FAULT_IMU, bad)
        if bad:
            self.accel = None
            self.gyro = None
        else:
            self.accel = (float(a[0]), float(a[1]), float(a[2]))
            self.gyro = (float(g[0]), float(g[1]), float(g[2]))

    def _read_gps(self, now):
        r = self.gps.read(now)
        ok = (r is not None and r.get("valid")
              and not _bad_number(r.get("lat", float("nan")))
              and not _bad_number(r.get("lon", float("nan"))))
        self._set_fault(FAULT_GPS_NO_FIX, not ok)
        self.gps_valid = bool(ok)
        if ok:
            self.lat = r["lat"]
            self.lon = r["lon"]

    # =========================================================================
    # Raw -> events
    # =========================================================================
    def _process(self, now):
        cfg = self.cfg
        ev = self.events

        # ---- load cell: force_loss = (F0 - F) / F0 ----
        warn = crit = False
        if self.baseline_ready and self.force is not None and self.f0:
            self.force_loss = (self.f0 - self.force) / self.f0
            warn = self._warn_h.update(self.force_loss)
            crit = self._crit_h.update(self.force_loss)
        else:
            self.force_loss = None
            self._warn_h.reset()
            self._crit_h.reset()
        ev["force_warning"] = self.t_force_warn.update(warn, now)
        ev["force_critical"] = self.t_force_crit.update(crit, now)

        # ---- IMU: disturbance, rotation rate, tilt ----
        above = False
        if self.accel is not None:
            ax, ay, az = self.accel
            gx, gy, gz = self.gyro
            amag = math.sqrt(ax * ax + ay * ay + az * az)
            self.accel_disturbance = abs(amag - cfg.GRAVITY)
            self.gyro_mag = math.sqrt(gx * gx + gy * gy + gz * gz)
            above = (self.accel_disturbance > cfg.ACCEL_MOTION_THRESHOLD
                     or self.gyro_mag > cfg.GYRO_MOTION_THRESHOLD)
            self.tilt_deg = None
            if self.baseline_ready and self.g0 is not None and amag > 0.1:
                g0 = self.g0
                g0mag = math.sqrt(g0[0] ** 2 + g0[1] ** 2 + g0[2] ** 2)
                if g0mag > 0.1:
                    c = (ax * g0[0] + ay * g0[1] + az * g0[2]) / (amag * g0mag)
                    c = max(-1.0, min(1.0, c))
                    self.tilt_deg = math.degrees(math.acos(c))
                    if self.tilt_deg > cfg.TILT_THRESHOLD_DEG:
                        above = True
        else:
            self.accel_disturbance = None
            self.gyro_mag = None
            self.tilt_deg = None
        self.moving_raw = above
        ev["motion_detected"] = self.t_motion.update(above, now)
        ev["sustained_motion"] = self.t_sustained.update(above, now)

        # ---- ultrasonic: deviation from baseline distance ----
        sep = False
        if self.baseline_ready and self.distance is not None and self.d0 is not None:
            self.distance_dev = abs(self.distance - self.d0)
            sep = self._sep_h.update(self.distance_dev)
        else:
            # Invalid reading -> fault flag only, never "separated"
            self.distance_dev = None
            self._sep_h.reset()
        ev["separation_detected"] = self.t_separation.update(sep, now)

        # ---- GPS: displacement from armed position ----
        if self.baseline_ready and self.gps0 is None and self.gps_valid:
            self.gps0 = (self.lat, self.lon)   # first fix after arming
        disp = False
        if self.gps0 is not None and self.gps_valid:
            self.gps_disp_m = distance_m(self.gps0[0], self.gps0[1],
                                         self.lat, self.lon)
            disp = self.gps_disp_m > cfg.GPS_DISPLACEMENT_M
        else:
            self.gps_disp_m = None             # no fix is NOT theft
        ev["gps_displaced"] = self.t_gps.update(disp, now)

    # =========================================================================
    # Calibration (non-blocking)
    # =========================================================================
    def start_calibration(self, now):
        self.cal_status = CAL_RUNNING
        self.cal_fail_reason = 0
        self._cal_start = now
        self._cal_moved = False
        self._f_sum = 0.0
        self._f_n = 0
        self._d_sum = 0.0
        self._d_n = 0
        self._a_sum = [0.0, 0.0, 0.0]
        self._a_n = 0
        self.clear_baseline()
        self.events["calibration"] = CAL_RUNNING

    def cancel_calibration(self):
        if self.cal_status == CAL_RUNNING:
            self.cal_status = CAL_IDLE
            self.events["calibration"] = CAL_IDLE

    def calibration_progress(self, now):
        if self.cal_status != CAL_RUNNING:
            return 1.0 if self.cal_status == CAL_OK else 0.0
        return min(1.0, ticks_diff(now, self._cal_start) / self.cfg.CALIBRATION_MS)

    def clear_baseline(self):
        """Forget F0/d0/orientation/GPS reference (called on DISARM)."""
        self.baseline_ready = False
        self.f0 = self.d0 = self.g0 = self.gps0 = None

    def _calibration_step(self, now, new_lc, new_us, new_imu):
        cfg = self.cfg
        if new_lc and self.force is not None:
            self._f_sum += self.force
            self._f_n += 1
        if new_us and self.distance is not None:
            self._d_sum += self.distance
            self._d_n += 1
        if new_imu and self.accel is not None:
            for i in range(3):
                self._a_sum[i] += self.accel[i]
            self._a_n += 1
        if self.events["motion_detected"]:
            self._cal_moved = True

        if ticks_diff(now, self._cal_start) < cfg.CALIBRATION_MS:
            return

        # ---- finished: judge the samples ----
        secs = cfg.CALIBRATION_MS / 1000.0
        frac = cfg.CAL_MIN_VALID_FRACTION

        def need(hz):
            return max(1, int(hz * secs * frac))

        fail = 0
        if self._f_n < need(cfg.LOAD_CELL_HZ):
            fail |= CALFAIL_LOAD_CELL
        elif self._f_sum / self._f_n < cfg.MIN_BASELINE_FORCE:
            fail |= CALFAIL_LOW_FORCE
        if self._d_n < need(cfg.ULTRASONIC_HZ):
            fail |= CALFAIL_ULTRASONIC
        if self._a_n < need(cfg.IMU_HZ):
            fail |= CALFAIL_IMU
        if cfg.CAL_FAIL_ON_MOTION and self._cal_moved:
            fail |= CALFAIL_MOTION

        if fail:
            self.cal_status = CAL_FAIL
            self.cal_fail_reason = fail
            return

        self.f0 = self._f_sum / self._f_n
        self.d0 = self._d_sum / self._d_n
        n = self._a_n
        self.g0 = (self._a_sum[0] / n, self._a_sum[1] / n, self._a_sum[2] / n)
        self.gps0 = (self.lat, self.lon) if self.gps_valid else None  # optional
        self.baseline_ready = True
        self._reset_detectors()
        self.cal_status = CAL_OK

    def _reset_detectors(self):
        for t in (self.t_force_warn, self.t_force_crit, self.t_motion,
                  self.t_sustained, self.t_separation, self.t_gps):
            t.reset()
        for h in (self._warn_h, self._crit_h, self._sep_h):
            h.reset()
        for k in ("force_warning", "force_critical", "motion_detected",
                  "sustained_motion", "separation_detected", "gps_displaced"):
            self.events[k] = False
