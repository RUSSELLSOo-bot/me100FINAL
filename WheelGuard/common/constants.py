# common/constants.py
# -----------------------------------------------------------------------------
# Shared constants for BOTH ESP32 boards (wheel + handheld).
# Upload this file to each board at /common/constants.py.
#
# Contents:
#   * Security state ids and names
#   * Reason codes (bitmask) explaining why a transition happened
#   * Calibration status + calibration-failure codes
#   * Sensor fault flags (bitmask)
#   * Command ids and ACK status codes used over the radio link
# -----------------------------------------------------------------------------

# ---- Security states --------------------------------------------------------
DISARMED = 0
ARMING = 1
IDLE = 2        # armed, monitoring, nothing suspicious
TAMPERING = 3
STOLEN = 4      # latched until an explicit DISARM

STATE_NAMES = ("DISARMED", "ARMING", "IDLE", "TAMPERING", "STOLEN")


def state_name(state):
    if 0 <= state < len(STATE_NAMES):
        return STATE_NAMES[state]
    return "UNKNOWN(%d)" % state


# ---- Reason codes (bitmask) -------------------------------------------------
# Several reasons can be true at once, so they are OR-ed together into a
# single integer. Example: R_FORCE_WARNING | R_SEPARATION == 0b10001.
R_NONE = 0
R_FORCE_WARNING = 1 << 0      # moderate clamp force loss (persisted)
R_FORCE_CRITICAL = 1 << 1     # critical clamp force loss (persisted)
R_MOTION = 1 << 2             # moderate motion (persisted)
R_SUSTAINED_MOTION = 1 << 3   # sustained significant motion (persisted)
R_SEPARATION = 1 << 4         # ultrasonic distance moved away from baseline
R_GPS_DISPLACED = 1 << 5      # GPS position moved away from armed position
R_CMD_ARM = 1 << 6            # user ARM command
R_CMD_DISARM = 1 << 7         # user DISARM command
R_CALIBRATION_OK = 1 << 8
R_CALIBRATION_FAIL = 1 << 9
R_ARM_CANCELLED = 1 << 10     # DISARM received while still ARMING
R_ACTIVITY_CLEARED = 1 << 11  # TAMPERING quiet long enough -> back to IDLE
R_ARM_TIMEOUT = 1 << 12       # calibration never finished (safety net)

_REASON_TEXT = (
    (R_FORCE_WARNING, "Moderate clamp force loss"),
    (R_FORCE_CRITICAL, "Critical clamp force loss"),
    (R_MOTION, "Moderate motion detected"),
    (R_SUSTAINED_MOTION, "Sustained motion detected"),
    (R_SEPARATION, "Wheel separation detected"),
    (R_GPS_DISPLACED, "GPS displacement"),
    (R_CMD_ARM, "ARM command"),
    (R_CMD_DISARM, "DISARM command"),
    (R_CALIBRATION_OK, "Calibration complete"),
    (R_CALIBRATION_FAIL, "Calibration failed"),
    (R_ARM_CANCELLED, "Arming cancelled"),
    (R_ACTIVITY_CLEARED, "Suspicious activity cleared"),
    (R_ARM_TIMEOUT, "Arming timed out"),
)


def reasons_to_text(mask):
    """Turn a reason bitmask into readable text, e.g. 'A + B'."""
    if not mask:
        return "None"
    parts = [text for bit, text in _REASON_TEXT if mask & bit]
    return " + ".join(parts) if parts else "Unknown(0x%X)" % mask


# ---- Calibration ------------------------------------------------------------
CAL_IDLE = 0      # no calibration in progress
CAL_RUNNING = 1
CAL_OK = 2
CAL_FAIL = 3

CAL_STATUS_NAMES = ("IDLE", "RUNNING", "OK", "FAIL")

# Why calibration failed (bitmask)
CALFAIL_LOAD_CELL = 1 << 0    # not enough valid load-cell samples
CALFAIL_LOW_FORCE = 1 << 1    # baseline force too small to divide by safely
CALFAIL_ULTRASONIC = 1 << 2   # not enough valid ultrasonic samples
CALFAIL_IMU = 1 << 3          # not enough valid IMU samples
CALFAIL_MOTION = 1 << 4       # bike was moving during calibration

_CALFAIL_TEXT = (
    (CALFAIL_LOAD_CELL, "load cell invalid"),
    (CALFAIL_LOW_FORCE, "baseline force too low"),
    (CALFAIL_ULTRASONIC, "ultrasonic invalid"),
    (CALFAIL_IMU, "IMU invalid"),
    (CALFAIL_MOTION, "motion during calibration"),
)


def calfail_to_text(mask):
    if not mask:
        return "None"
    return ", ".join([t for bit, t in _CALFAIL_TEXT if mask & bit])


# ---- Sensor fault flags (bitmask) -------------------------------------------
# Sensor health is reported separately from the security state.
FAULT_LOAD_CELL = 1 << 0
FAULT_ULTRASONIC = 1 << 1
FAULT_IMU = 1 << 2
FAULT_GPS_NO_FIX = 1 << 3     # informational only: NOT counted as sensor_fault

# Faults that count towards the sensor_fault event flag
SENSOR_FAULT_MASK = FAULT_LOAD_CELL | FAULT_ULTRASONIC | FAULT_IMU

_FAULT_TEXT = (
    (FAULT_LOAD_CELL, "LOAD_CELL"),
    (FAULT_ULTRASONIC, "ULTRASONIC"),
    (FAULT_IMU, "IMU"),
    (FAULT_GPS_NO_FIX, "GPS_NO_FIX"),
)


def faults_to_text(mask):
    if not mask:
        return "None"
    return ", ".join([t for bit, t in _FAULT_TEXT if mask & bit])


# ---- Commands (handheld -> wheel) -------------------------------------------
CMD_ARM = 1
CMD_DISARM = 2
CMD_SILENCE = 3
CMD_RESET_ALARM = 4         # clears silence/restarts patterns; NEVER clears STOLEN
CMD_REQUEST_STATUS = 5      # asks the wheel to send telemetry right now

VALID_COMMANDS = (CMD_ARM, CMD_DISARM, CMD_SILENCE, CMD_RESET_ALARM,
                  CMD_REQUEST_STATUS)

_CMD_NAMES = {
    CMD_ARM: "ARM",
    CMD_DISARM: "DISARM",
    CMD_SILENCE: "SILENCE",
    CMD_RESET_ALARM: "RESET_ALARM",
    CMD_REQUEST_STATUS: "REQUEST_STATUS",
}


def command_name(cmd):
    return _CMD_NAMES.get(cmd, "UNKNOWN(%s)" % cmd)


# ---- ACK status codes (wheel -> handheld) -----------------------------------
ACK_OK = 0
ACK_DUPLICATE = 1   # same sequence number seen before; effect NOT repeated
ACK_REJECTED = 2    # valid command, but not allowed now (e.g. ARM while armed)

_ACK_NAMES = {ACK_OK: "OK", ACK_DUPLICATE: "DUPLICATE", ACK_REJECTED: "REJECTED"}


def ack_name(code):
    return _ACK_NAMES.get(code, "UNKNOWN(%s)" % code)
