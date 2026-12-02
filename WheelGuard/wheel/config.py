# wheel/config.py
# -----------------------------------------------------------------------------
# Every tunable number for the WHEEL board lives here. Upload to
# /wheel/config.py. Change values here, never inside the logic files.
#
# Anything marked  >>> REQUIRES CONFIGURATION <<<  is unknown hardware info
# that the team still has to fill in (pins, MAC addresses, sensor details).
# -----------------------------------------------------------------------------

# True  -> mock sensors / printed actuators / mock radio (no hardware needed)
# False -> real drivers (to be written in pass 2)
SIMULATION_MODE = True

# ---- Update rates (Hz) ------------------------------------------------------
IMU_HZ = 50
STATE_MACHINE_HZ = 50
ALARM_HZ = 50
LOAD_CELL_HZ = 10
ULTRASONIC_HZ = 10
TELEMETRY_HZ = 5
GPS_HZ = 1

# ---- Arming / calibration ---------------------------------------------------
CALIBRATION_MS = 3000            # how long baselines are averaged
ARM_TIMEOUT_MS = 6000            # safety net: give up arming after this long
CAL_MIN_VALID_FRACTION = 0.6     # need >= 60 % valid samples per sensor
CAL_FAIL_ON_MOTION = True        # fail arming if the bike moves while calibrating

# ---- Load cell (clamping force) --------------------------------------------
# Units: whatever the load-cell driver returns (assumed Newtons here).
MIN_BASELINE_FORCE = 5.0         # F0 below this -> calibration fails (avoid /0)
LOAD_CELL_MIN_VALID = -5.0       # readings below this are treated as invalid
FORCE_WARNING_LOSS = 0.15        # 15 % force loss  -> force_warning
FORCE_CRITICAL_LOSS = 0.60       # 60 % force loss  -> force_critical
FORCE_HYSTERESIS = 0.05          # must drop 5 % below a threshold to clear
FORCE_PERSIST_MS = 500

# ---- IMU --------------------------------------------------------------------
GRAVITY = 9.81                   # m/s^2
ACCEL_MOTION_THRESHOLD = 1.5     # m/s^2   |‖a‖ - 9.81| above this = "moving"
GYRO_MOTION_THRESHOLD = 30.0     # deg/s   ‖gyro‖ above this = "moving"
TILT_THRESHOLD_DEG = 15.0        # degrees of tilt from armed orientation = "moving"
MOTION_GAP_MS = 200              # brief dips below threshold shorter than this
                                 # do not reset the motion timers (real shaking
                                 # oscillates through zero)
MOTION_PERSIST_MS = 300          # -> motion_detected
SUSTAINED_MOTION_MS = 3000       # -> sustained_motion

# ---- Ultrasonic -------------------------------------------------------------
ULTRASONIC_MIN_CM = 2.0          # readings outside [min, max] are invalid
ULTRASONIC_MAX_CM = 400.0        # >>> REQUIRES CONFIGURATION (sensor's real range)
SEPARATION_CM = 3.0              # deviation from baseline that means "separated"
SEPARATION_HYSTERESIS_CM = 1.0
SEPARATION_PERSIST_MS = 500

# ---- GPS --------------------------------------------------------------------
GPS_DISPLACEMENT_M = 30.0        # metres from the armed position
GPS_PERSIST_MS = 2000            # ~2 consecutive fixes at 1 Hz

# ---- State machine ----------------------------------------------------------
TAMPER_CLEAR_MS = 5000           # quiet this long in TAMPERING -> back to IDLE

# ---- Alarm outputs ----------------------------------------------------------
TAMPER_LED_HZ = 1                # slow flash
STOLEN_LED_HZ = 4                # rapid flash
SPEAKER_IN_TAMPERING = False     # short chirps during TAMPERING if True
SPEAKER_ON_MS = 400              # STOLEN siren: on for ... ms
SPEAKER_OFF_MS = 200             # ... then off for ... ms
SPEAKER_FREQ_HZ = 2700           # tone frequency for the PWM speaker driver
SERVO_ENABLED = False            # optional harmless "flag up" indicator only

# ---- Communication ----------------------------------------------------------
COMM_TIMEOUT_MS = 3000           # no packet from handheld for this long = link lost
MAX_RX_PER_TICK = 4              # never process more than this per loop pass
WIFI_CHANNEL = 1                 # >>> REQUIRES CONFIGURATION (same on both boards)
# MAC of the handheld board (6 bytes).  >>> REQUIRES CONFIGURATION <<<
# Find it on the handheld with:  import network; network.WLAN(network.STA_IF).config('mac')
PAIRED_HANDHELD_MAC = b"\x02\x00\x00\x00\x00\x02"   # placeholder used by the simulation
# Optional ESP-NOW encryption keys (16 bytes each) or None.
# >>> REQUIRES CONFIGURATION <<<  Must match the handheld's config.
ESPNOW_PMK = None
ESPNOW_LMK = None

# ---- Hardware pins / models (pass 2) ----------------------------------------
# All None until the team decides the wiring.  >>> REQUIRES CONFIGURATION <<<
LED_PIN = None
SPEAKER_PIN = None
SERVO_PIN = None
IMU_I2C_ID = None
IMU_SDA_PIN = None
IMU_SCL_PIN = None
IMU_MODEL = None
LOAD_CELL_DATA_PIN = None
LOAD_CELL_CLOCK_PIN = None
LOAD_CELL_SCALE = None           # raw counts -> Newtons
ULTRASONIC_TRIG_PIN = None
ULTRASONIC_ECHO_PIN = None
GPS_UART_ID = None
GPS_TX_PIN = None
GPS_RX_PIN = None
GPS_BAUD = None
