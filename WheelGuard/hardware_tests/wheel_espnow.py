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
#   IDLE/TAMPERING -> STOLEN     force critical OR (force warning AND separation)
#                                OR sustained motion            (checked first)
#   IDLE -> TAMPERING            force warning OR motion OR separation
#   TAMPERING -> IDLE            none of those for 5 s
#   STOLEN                       latched, tune plays + servo sweeps until disarmed
import sys, time, math, network, espnow
from time import ticks_ms, ticks_diff
from machine import I2C, Pin
from loadCellFirm import HX711
from ultrasonicFirm import Ultrasonic
from lsm6dsox import LSM6DSOX
from servo import Servo
import pwm_tunes

# ---- Pins: Feather ESP32 V2 (no screen). 34-39 = input only.
# Speaker pin is SPEAKER_PIN in pwm_tunes.py (25).
SERVO_PIN = 12
HX_DT, HX_SCK = 32, 33        # HX711 DT, SCK
US_TRIG, US_ECHO = 26, 4      # RCWL-1601 Trig, Echo
I2C_SCL, I2C_SDA = 20, 22     # LSM6DSOX on the STEMMA QT port
QT_POWER = 2                  # V2: GPIO2 switches the STEMMA QT port's power on
BTN_PIN = 38                  # V2 user button SW38 (has its own pull-up)
HAS_SCREEN = "ESP32S3" in sys.implementation._machine  # only the S3 TFT has the screen

# ---- Thresholds -----------------------------------
CAL_MS = 3000
MIN_FORCE = 0.0             # should be 50 g: clamp baseline below this -> arming fails
WARN_LOSS, CRIT_LOSS = 0.15, 0.60
FORCE_MS = 500
ACCEL_TH = 0.15              # g above/below 1 g  (= 1.5 m/s^2)
GYRO_TH = 10.0               # deg/s
MOTION_MS, SUSTAINED_MS, GAP_MS = 300, 1000, 200
SEP_CM, SEP_MS = 3.0, 500
CLEAR_MS = 5000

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
else:
    Pin(QT_POWER, Pin.OUT, value=1)  # power the STEMMA QT port before talking to the IMU
    time.sleep_ms(100)


def show(text):              # screen if there is one; the terminal always
    print(text.replace("\n", " | "))
    if scr:
        scr.show(text)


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
# no tare: force is the raw reading / cal (offset 0), so a clamp already
# loaded at power-up still reads its real force
show("DISARMED\nBOOT=arm")

# ---- ESP-NOW ----------------------------------------------------------------
BCAST = b"\xff" * 6
HANDHELD_MAC = b'\xd0\xcf\x13\t\x82@'  # handheld's MAC (BCAST = accept anyone)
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


force = dist = None
a = w = 0.0
f0 = d0 = None
cal_f, cal_d, cal_moved = [], [], False
move_start, last_move = None, 0
last_ping = last_draw = last_servo = 0
servo_deg, servo_dir = float(SERVO_LOW), 1
btn_prev = 1
print("DISARMED - press BOOT to arm")

try:
    while True:
        now = ticks_ms()

        # ---- Sensors (none of these block for long) ----
        if lc.dt.value() == 0:                  # HX711 has a new sample
            force = abs(lc.grams(1))            # direction of the load doesn't matter
        if ticks_diff(now, last_ping) >= 100:   # ultrasonic at 10 Hz
            last_ping = now
            d = us.cm()
            if d is not None:
                dist = d                        # keep last good reading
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
            except OSError as err:
                print("IMU read failed:", err)
                imu, last_imu_try = None, now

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
            cal_f, cal_d, cal_moved = [], [], False
            go("ARMING", src)
        elif cmd == b"DISARM" and state != "DISARMED":
            go("DISARMED", src)

        # ---- State machine ----
        if state == "ARMING":
            if force is not None:
                cal_f.append(force)
            if dist is not None:
                cal_d.append(dist)
            cal_moved = cal_moved or motion_ms > MOTION_MS
            if ticks_diff(now, entered) >= CAL_MS:
                if imu is None:
                    go("DISARMED", "IMU not responding")
                elif cal_moved:
                    go("DISARMED", "moved while arming")
                elif not cal_d:
                    go("DISARMED", "no ultrasonic reading")
                elif not cal_f or sum(cal_f) / len(cal_f) < MIN_FORCE:
                    go("DISARMED", "clamp force below %.0f g" % MIN_FORCE)
                else:
                    f0 = sum(cal_f) / len(cal_f)
                    d0 = sum(cal_d) / len(cal_d)
                    since.clear()
                    go("IDLE", "F0=%.0f g, d0=%.1f cm" % (f0, d0))

        elif state in ("IDLE", "TAMPERING"):
            loss = (f0 - force) / f0 if f0 > 0 else 0  # f0 = 0 possible while MIN_FORCE = 0
            warn = held("warn", loss >= WARN_LOSS, now) >= FORCE_MS
            crit = held("crit", loss >= CRIT_LOSS, now) >= FORCE_MS
            sep = held("sep", abs(dist - d0) >= SEP_CM, now) >= SEP_MS
            motion = motion_ms >= MOTION_MS
            sustained = motion_ms >= SUSTAINED_MS
            why = ", ".join(n for n, v in (("force critical", crit), ("force warning", warn),
                                           ("separation", sep), ("sustained motion", sustained),
                                           ("motion", motion)) if v)
            if crit or (warn and sep) or sustained:
                go("STOLEN", why)
            elif state == "IDLE" and (warn or sep or motion):
                go("TAMPERING", why)
            elif state == "TAMPERING" and held("quiet", not (warn or sep or motion), now) >= CLEAR_MS:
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
            text = "%s\n%s g\n%s\n%s" % (
                state[:10],
                "--" if force is None else "%.0f" % force,
                "no echo" if dist is None else "%.1f cm" % dist,
                "IMU ERR" if imu is None else "A%.2f G%.0f" % (a, w))
            show(text)                             # screen + terminal
            try:
                e.send(HANDHELD_MAC, text, False)  # False = don't wait for an ack
            except OSError:
                pass                               # radio hiccup: next send in 250 ms
finally:
    pwm_tunes.stop_tune()
    servo.off()
    servo.deinit()           # leaves GPIO12 held low (no jitter)

