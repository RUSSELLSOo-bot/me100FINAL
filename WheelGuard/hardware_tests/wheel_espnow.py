# wheel_espnow.py - WHEEL board: sensors + state machine + alarm, talks to the handheld
# over ESP-NOW. Run in Thonny (or save as main.py). Pair with handheld_espnow.py.
# Needs loadCellFirm.py, ultrasonicFirm.py, lsm6dsox.py, screen.py, pwm_tunes.py,
# bachnotes.py, servo.py on the board (screen.py only on the S3 TFT). Pins: see below.
#
# Radio: sends its screen text to the handheld 4x a second.
#        receives b"ARM" / b"DISARM" from the handheld.
# ARM (or this board's BOOT): DISARMED -> ARMING (3 s calibration, keep still) -> IDLE
# DISARM (or BOOT):           any other state -> DISARMED (only way out of STOLEN)
#
# Load cell and ultrasonic each keep a moving average (seeded during ARMING). A reading
# "out of band" = further than LC_BAND / US_BAND from its sensor's average. While armed,
# out-of-band samples are NOT added to the average, so a real change can't be absorbed.
#
#   IDLE/TAMPERING -> STOLEN     load cell out of band for LC_MS
#                                OR ultrasonic out of band for US_MS
#                                OR sustained motion
#                                OR (motion AND GPS > GPS_DISP_M from the armed spot
#                                    for GPS_MS)                (checked first)
#   IDLE -> TAMPERING            any out-of-band reading OR motion
#                                OR tilt > TILT_DEG for TILT_MS (tilt alone never -> STOLEN)
#   TAMPERING -> IDLE            none of those for 5 s
#
# Tilt = angle between the (smoothed) accelerometer vector now and its average during
# ARMING, i.e. how far gravity's direction has moved in any axis. Rotation about the
# vertical axis can't be seen this way (the gyro still sees it as motion).
#   STOLEN                       latched, tune plays + servo sweeps until disarmed
#
# Screen/handheld text (7 lines): state, load g + distance cm, tilt deg + gyro, lat, lon,
# GPS status (distance from home + satellites), and why:
#   STOLEN     "why LC+GPS"  latched cause(s), kept until disarmed
#   TAMPERING  "? US"        what is out of range right now
#   codes: LC load cell, US ultrasonic, MOT motion, GPS moved from home (with motion),
#          TILT tilted (TAMPERING only)
# Load in grams: abs(raw) / lc.cal (no tare).
# The state machine itself works on raw counts.
#
# GPS (PA1615D, gps.py) is optional: no fix (e.g. indoors) never blocks arming and never
# counts as theft. The armed position is the fix at the end of ARMING; if there was no
# fix then, the first fix after arming is used.
import sys, time, math, network, espnow
from time import ticks_ms, ticks_diff
from machine import I2C, Pin
from loadCellFirm import HX711
from ultrasonicFirm import Ultrasonic
from lsm6dsox import LSM6DSOX
from servo import Servo
from gps import GPS
import pwm_tunes

# ---- Pins: Feather ESP32 V2 (no screen). 34-39 = input only.
# Speaker pin is SPEAKER_PIN in pwm_tunes.py (25).
SERVO_PIN = 12
HX_DT, HX_SCK = 32, 33        # HX711 DT, SCK
US_TRIG, US_ECHO = 26, 4      # RCWL-1601 Trig, Echo
I2C_SCL, I2C_SDA = 20, 22     # LSM6DSOX on the STEMMA QT port
QT_POWER = 2                  # V2: GPIO2 switches the STEMMA QT port's power on
BTN_PIN = 38                  # V2 user button SW38 (has its own pull-up)
GPS_TX, GPS_RX = 8, 7         # board TX -> GPS RX, board RX <- GPS TX (pins labelled TX/RX)
HAS_SCREEN = "ESP32S3" in sys.implementation._machine  # only the S3 TFT has the screen

# ---- Thresholds -----------------------------------
CAL_MS = 3000
AVG_N = 100                   # moving-average window, samples (both sensors ~10 Hz -> ~5 s)
MIN_CAL_SAMPLES = 5          # arming fails with fewer readings than this from a sensor
LC_BAND = 50000               # raw HX711 counts from the average (2 g at cal=1000)
LC_MS = 500                  # load cell must stay out of band this long -> STOLEN
US_BAND = 10.0                # cm from the average
US_MS = 500                  # ultrasonic must stay out of band this long -> STOLEN
ACCEL_TH = 0.15              # g above/below 1 g  (= 1.5 m/s^2)
GYRO_TH = 10.0               # deg/s
MOTION_MS, SUSTAINED_MS, GAP_MS = 300, 1000, 200
CLEAR_MS = 5000
GPS_DISP_M = 30.0            # metres from the armed position (GPS noise is ~5-10 m)
GPS_MS = 2000                # displaced this long (~2 fixes at 1 Hz)
TILT_DEG = 5.0              # degrees from the armed orientation -> TAMPERING
TILT_MS = 500                # tilted this long (ignores bumps)
TILT_SMOOTH = 0.2            # accel low-pass per loop (0..1, smaller = smoother)

# ---- Servo sweep while STOLEN (same as servo_speaker_test.py) --------------
SERVO_SPEED = 180.0          # deg/s
SERVO_LOW, SERVO_HIGH = 90, 180
SERVO_STEP_MS = 20           # one new position per 50 Hz servo frame
SERVO_PAUSE_MS = 300         # rest at each end

# ---- Hardware ---------------------------------------------------------------
servo = Servo(SERVO_PIN)     # no pulses until STOLEN
scr = None
if HAS_SCREEN:
    from screen import Screen
    scr = Screen()           # first: powers the IMU's STEMMA QT port (GPIO21)
    I2C_SCL, I2C_SDA, BTN_PIN = 41, 42, 0
    GPS_TX, GPS_RX = 1, 2    # S3 TFT wiring (same as gps_display.py)
else:
    Pin(QT_POWER, Pin.OUT, value=1)  # power the STEMMA QT port before talking to the IMU
    time.sleep_ms(100)


def show(text):              # screen if there is one; the terminal always
    print(text.replace("\n", " | "))
    if scr:
        scr.show(text)       # picks the text size from the number of lines


show("STARTING\nIMU...")
i2c = I2C(0, scl=Pin(I2C_SCL), sda=Pin(I2C_SDA), freq=100000)  # 100 kHz: more robust


def imu_init():  # None if the IMU doesn't answer; the loop retries every second
    try:
        return LSM6DSOX(i2c, address=0x6A if 0x6A in i2c.scan() else 0x6B)
    except OSError as err:
        print("IMU not responding:", err)
        return None


imu = imu_init()
last_imu_try = ticks_ms()
us = Ultrasonic(US_TRIG, US_ECHO)
btn = Pin(BTN_PIN, Pin.IN, Pin.PULL_UP if BTN_PIN == 0 else None)  # 38 has no internal pull-up
show("STARTING\nLOAD CELL\n(waiting\nfor HX711)")
lc = HX711(HX_DT, HX_SCK, cal=1000.0)  # hangs here if the HX711 is not answering
# no tare: grams shown = raw / cal (offset 0), so a clamp already loaded at power-up
# still reads its real force. The state machine compares raw counts.
gps = GPS(GPS_TX, GPS_RX)    # never waits: gps.update() reads what has arrived
show("DISARMED\nBOOT=arm")

# ---- ESP-NOW ----------------------------------------------------------------
BCAST = b"\xff" * 6
HANDHELD_MAC = b'\xb8\xf8b\xd7\x80\xfc'  # handheld's MAC (BCAST = accept anyone)
sta = network.WLAN(network.STA_IF)
sta.active(True)
sta.disconnect()
sta.config(channel=1)        # both boards must use the same channel
print("wheel MAC:", sta.config("mac"))
e = espnow.ESPNow()
e.active(True)
e.add_peer(HANDHELD_MAC)

# ---- State ------------------------------------------------------------------
state, entered = "DISARMED", ticks_ms()
since = {}                   # persistence timers: name -> time condition became true


def held(name, cond, now):
    """How long (ms) cond has been continuously true."""
    if not cond:
        since.pop(name, None)
        return 0
    return ticks_diff(now, since.setdefault(name, now))


class MovingAvg:
    """Mean of the last n samples (ring buffer)."""
    def __init__(self, n):
        self.buf, self.n = [0.0] * n, n
        self.reset()

    def reset(self):
        self.i = self.count = 0

    def add(self, x):
        self.buf[self.i] = x
        self.i = (self.i + 1) % self.n
        self.count = min(self.count + 1, self.n)

    def mean(self):  # None until the first sample
        return sum(self.buf[:self.count]) / self.count if self.count else None


def out_of_band(avg, x, band):
    m = avg.mean()
    return x is not None and m is not None and abs(x - m) > band


def dist_m(lat1, lon1, lat2, lon2):  # metres; flat-earth is fine over a few km
    dy = (lat2 - lat1) * 111320.0
    dx = (lon2 - lon1) * 111320.0 * math.cos(math.radians((lat1 + lat2) / 2))
    return math.sqrt(dx * dx + dy * dy)


def angle_deg(u, v):  # angle between two 3-vectors, degrees
    nu = math.sqrt(u[0] * u[0] + u[1] * u[1] + u[2] * u[2])
    nv = math.sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2])
    if nu == 0 or nv == 0:
        return None
    c = (u[0] * v[0] + u[1] * v[1] + u[2] * v[2]) / (nu * nv)
    return math.degrees(math.acos(max(-1.0, min(1.0, c))))


def go(new, why):
    global state, entered, servo_deg, servo_dir
    print("%s -> %s: %s" % (state, new, why))
    state, entered = new, ticks_ms()
    if new == "STOLEN":
        pwm_tunes.start_tune()
        servo_deg, servo_dir = float(SERVO_LOW), 1  # every alarm starts the sweep at LOW
    else:
        pwm_tunes.stop_tune()
        servo.off()          # stop sweeping (signal held low)


raw = dist = None            # raw = latest HX711 counts, dist = latest good cm
a = w = 0.0
lc_avg, us_avg = MovingAvg(AVG_N), MovingAvg(AVG_N)
cal_moved = False
acc_f = None                 # smoothed accel vector [x, y, z] in g
g_ref = None                 # armed orientation: average accel vector during ARMING
cal_acc = [0.0, 0.0, 0.0, 0] # running x, y, z sums + count during ARMING
tilt = None                  # degrees from g_ref (None before arming / no IMU)
stolen_codes = []            # why it went STOLEN (kept until disarmed): LC US MOT GPS
tamper_codes = []            # what is out of range right now while TAMPERING
home = None                  # (lat, lon) where it was armed; None = no fix yet
gps_m = None                 # metres from home (None = unknown)
move_start, last_move = None, 0
last_ping = last_draw = last_servo = 0
servo_deg, servo_dir = float(SERVO_LOW), 1
btn_prev = 1
print("DISARMED - press BOOT to arm")

try:
    while True:
        now = ticks_ms()

        # ---- Sensors (none of these block for long) ----
        # Each new sample goes into its moving average, except out-of-band samples while
        # armed (IDLE/TAMPERING): those must not drag the baseline toward the thief.
        armed = state in ("IDLE", "TAMPERING")
        if lc.dt.value() == 0:                  # HX711 has a new sample
            raw = lc.read()
            if not (armed and out_of_band(lc_avg, raw, LC_BAND)):
                lc_avg.add(raw)
        if ticks_diff(now, last_ping) >= 100:   # ultrasonic at 10 Hz
            last_ping = now
            d = us.cm()
            if d is not None:
                dist = d                        # keep last good reading
                if not (armed and out_of_band(us_avg, d, US_BAND)):
                    us_avg.add(d)
        gps.update()                            # non-blocking UART read + NMEA parse
        fix = gps.valid and gps.lat is not None
        # distance from home: kept up to date in every state, so it tracks a thief while STOLEN
        gps_m = dist_m(home[0], home[1], gps.lat, gps.lon) if fix and home else None
        # IMU: a timeout must not stop the loop. On error: no motion data, retry in 1 s.
        a = w = 0.0
        if imu is None and ticks_diff(now, last_imu_try) >= 1000:
            last_imu_try = now
            imu = imu_init()
        if imu is not None:
            try:
                ax, ay, az = imu.accel()
                gx, gy, gz = imu.gyro()
                a = abs(math.sqrt(ax * ax + ay * ay + az * az) - 1.0)
                w = math.sqrt(gx * gx + gy * gy + gz * gz)
                if acc_f is None:
                    acc_f = [ax, ay, az]
                else:                           # low-pass: vibration/bumps average out
                    acc_f[0] += TILT_SMOOTH * (ax - acc_f[0])
                    acc_f[1] += TILT_SMOOTH * (ay - acc_f[1])
                    acc_f[2] += TILT_SMOOTH * (az - acc_f[2])
                if state == "ARMING":           # armed orientation = average while arming
                    cal_acc[0] += ax; cal_acc[1] += ay; cal_acc[2] += az; cal_acc[3] += 1
            except OSError as err:
                print("IMU read failed:", err)
                imu, last_imu_try = None, now
        tilt = angle_deg(acc_f, g_ref) if (acc_f and g_ref and imu is not None) else None

        # Motion time; dips shorter than GAP_MS don't restart it (shaking crosses zero)
        if a > ACCEL_TH or w > GYRO_TH:
            last_move = now
            if move_start is None:
                move_start = now
        elif move_start is not None and ticks_diff(now, last_move) > GAP_MS:
            move_start = None
        motion_ms = 0 if move_start is None else ticks_diff(last_move, move_start)

        # ---- Arm / disarm: handheld over ESP-NOW, or this board's BOOT button ----
        cmd = None
        host, msg = e.irecv(0)               # 0 = don't wait
        if msg and (HANDHELD_MAC == BCAST or host == HANDHELD_MAC):
            cmd, src = msg, "handheld"
        b = btn.value()
        if b == 0 and btn_prev == 1:
            cmd, src = (b"ARM" if state == "DISARMED" else b"DISARM"), "button"
        btn_prev = b
        if cmd == b"ARM" and state == "DISARMED":
            lc_avg.reset()                      # fresh baseline: clamp may have changed
            us_avg.reset()
            cal_moved = False
            home = gps_m = None
            g_ref, cal_acc = None, [0.0, 0.0, 0.0, 0]
            go("ARMING", src)
        elif cmd == b"DISARM" and state != "DISARMED":
            go("DISARMED", src)

        # ---- State machine ----
        if state == "ARMING":
            # the moving averages fill up from the sensor block above
            cal_moved = cal_moved or motion_ms > MOTION_MS
            if ticks_diff(now, entered) >= CAL_MS:
                if imu is None or cal_acc[3] == 0:
                    go("DISARMED", "IMU not responding")
                elif cal_moved:
                    go("DISARMED", "moved while arming")
                elif us_avg.count < MIN_CAL_SAMPLES:
                    go("DISARMED", "no ultrasonic reading")
                elif lc_avg.count < MIN_CAL_SAMPLES:
                    go("DISARMED", "no load cell reading")
                else:
                    since.clear()
                    n = cal_acc[3]
                    g_ref = (cal_acc[0] / n, cal_acc[1] / n, cal_acc[2] / n)
                    home = (gps.lat, gps.lon) if fix else None
                    go("IDLE", "LC avg=%d, US avg=%.1f cm, GPS %s" % (
                        lc_avg.mean(), us_avg.mean(), "home set" if home else "no fix yet"))

        elif state in ("IDLE", "TAMPERING"):
            if fix and home is None:            # no fix at arming: first fix becomes home
                home = (gps.lat, gps.lon)
                print("GPS home set: %.5f, %.5f" % home)
            gps_trip = held("gps", gps_m is not None and gps_m > GPS_DISP_M, now) >= GPS_MS
            lc_out = out_of_band(lc_avg, raw, LC_BAND)
            us_out = out_of_band(us_avg, dist, US_BAND)
            lc_trip = held("lc", lc_out, now) >= LC_MS
            us_trip = held("us", us_out, now) >= US_MS
            motion = motion_ms >= MOTION_MS
            sustained = motion_ms >= SUSTAINED_MS
            tilted = held("tilt", tilt is not None and tilt > TILT_DEG, now) >= TILT_MS
            why = ", ".join(n for n, v in (("load cell", lc_trip), ("ultrasonic", us_trip),
                                           ("sustained motion", sustained), ("motion", motion),
                                           ("GPS moved", gps_trip),
                                           ("tilt %.0f deg" % (tilt or 0), tilted),
                                           ("load cell blip", lc_out), ("ultrasonic blip", us_out))
                            if v)
            tamper_codes = [c for c, v in (("LC", lc_out), ("US", us_out), ("MOT", motion),
                                           ("TILT", tilted)) if v]
            if lc_trip or us_trip or sustained or (motion and gps_trip):
                stolen_codes = [c for c, v in (("LC", lc_trip), ("US", us_trip), ("MOT", sustained),
                                               ("GPS", motion and gps_trip)) if v]
                go("STOLEN", why)
            elif state == "IDLE" and (lc_out or us_out or motion or tilted):  # tilt: never STOLEN
                go("TAMPERING", why)
            elif state == "TAMPERING" and held("quiet", not (lc_out or us_out or motion or tilted),
                                               now) >= CLEAR_MS:
                go("IDLE", "quiet for 5 s")

        # ---- Servo sweep while STOLEN (non-blocking, like the tune) ----
        dt = ticks_diff(now, last_servo)       # negative while pausing at an end
        if state == "STOLEN" and dt >= SERVO_STEP_MS:
            last_servo = now
            servo.angle(servo_deg)
            servo_deg += servo_dir * SERVO_SPEED * min(dt, 100) / 1000  # real elapsed time
            if servo_deg >= SERVO_HIGH or servo_deg <= SERVO_LOW:     # turn around at the ends
                servo_deg = max(SERVO_LOW, min(SERVO_HIGH, servo_deg))
                servo_dir = -servo_dir
                servo.angle(servo_deg)
                last_servo = time.ticks_add(now, SERVO_PAUSE_MS)  # rest, then carry on

        # ---- Screen + radio (4 Hz): the handheld shows the same text ----
        if ticks_diff(now, last_draw) >= 250:
            last_draw = now
            # 7 lines, max 15 chars each (handheld text size 2):
            #   state / load + distance / tilt + gyro / lat / lon / GPS status / why
            if not gps.got_data:
                lat_s, lon_s, gps_s = "--", "--", "GPS no data"   # check wiring / baud
            elif not fix:
                lat_s, lon_s, gps_s = "--", "--", "GPS srch sat%d" % gps.sats
            else:
                lat_s, lon_s = "%.5f" % gps.lat, "%.5f" % gps.lon
                gps_s = ("sat%d" % gps.sats if gps_m is None
                         else "%dm sat%d" % (gps_m, gps.sats))     # m = distance from home
            if state == "STOLEN":
                why_s = "why " + "+".join(stolen_codes)
            elif state == "TAMPERING":
                why_s = "? " + ("+".join(tamper_codes) or "quiet")
            else:
                why_s = ""
            text = "\n".join((
                state,
                "%sg %s" % ("--" if raw is None else "%.0f" % abs(raw / lc.cal),
                            "no echo" if dist is None else "%.1fcm" % dist),
                "IMU ERR" if imu is None else "%s G%.0f" % (   # T = tilt deg since armed
                    "T--" if tilt is None else "T%.0f" % tilt, w),
                lat_s, lon_s, gps_s, why_s))
            show(text)                             # screen + terminal
            try:
                e.send(HANDHELD_MAC, text, False)  # False = don't wait for an ack
            except OSError:
                pass                               # radio hiccup: next send in 250 ms
finally:
    pwm_tunes.stop_tune()
    servo.off()
    servo.deinit()           # leaves GPIO12 held low (no jitter)


