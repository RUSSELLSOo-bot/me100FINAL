# bench/wheel_bench.py
# -----------------------------------------------------------------------------
# WheelGuard LOGIC TEST BENCH  (PC only, never uploaded to an ESP32)
#
# A desktop window to play with the wheel's security logic before any
# hardware exists:
#   * drag sliders to change what the (mock) sensors report
#   * untick "valid" to make a sensor fail
#   * press ARM / DISARM / SILENCE ... (sent as real encoded radio packets)
#   * cut the radio link, send duplicates, malformed or foreign packets
#   * watch the state, reasons, event flags, timers, LED and speaker
#
# It runs the SAME WheelSystem / SecurityStateMachine / SensorManager /
# AlarmManager code that goes onto the ESP32, driven by a simulated clock
# that you can pause, step and speed up.
#
# Run:  python bench/wheel_bench.py      (or double-click run_bench.bat)
# -----------------------------------------------------------------------------

import os
import sys
import time
import tkinter as tk
from tkinter import ttk
from tkinter.scrolledtext import ScrolledText

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from common.constants import (                                  # noqa: E402
    STATE_NAMES, DISARMED, ARMING, IDLE, TAMPERING, STOLEN,
    CMD_ARM, CMD_DISARM, CMD_SILENCE, CMD_RESET_ALARM, CMD_REQUEST_STATUS,
    CAL_STATUS_NAMES, reasons_to_text, faults_to_text, calfail_to_text,
    command_name, ack_name, state_name,
)
from common.protocol import (                                   # noqa: E402
    encode_command, encode_heartbeat, decode_packet, PKT_ACK, PKT_TELEMETRY,
)
from common.timing import FakeClock                             # noqa: E402
from wheel import config                                        # noqa: E402
from wheel.wheel_system import build_simulated_system           # noqa: E402
from wheel.sensors import mock_sensors as ms                    # noqa: E402

TICK_MS = 10            # simulated loop period
FRAME_MS = 30           # GUI refresh period (real time)
HEARTBEAT_MS = 1000     # fake handheld heartbeat period
STRANGER_MAC = b"\x66\x66\x66\x66\x66\x66"

STATE_COLORS = {
    DISARMED: "#9e9e9e", ARMING: "#1e88e5", IDLE: "#43a047",
    TAMPERING: "#fb8c00", STOLEN: "#e53935",
}
FLAGS = ("force_warning", "force_critical", "motion_detected",
         "sustained_motion", "separation_detected", "gps_displaced",
         "sensor_fault")


class Bench:

    def __init__(self, root):
        self.root = root
        root.title("WheelGuard - Logic Test Bench (simulated wheel ESP32)")
        self.running = True
        self.speed = tk.IntVar(value=1)
        self.link_up = tk.BooleanVar(value=True)
        self.heartbeat_on = tk.BooleanVar(value=True)
        self.show_telemetry = tk.BooleanVar(value=False)
        self.vars = {}
        self._scheduled = []     # [(sim_ms, fn)] for timed presets

        self._build_ui()
        self._new_system()
        self._last_wall = time.perf_counter()
        self._carry = 0.0
        root.after(FRAME_MS, self._frame)

    # =========================================================================
    # Simulation core
    # =========================================================================
    def _new_system(self):
        self.clock = FakeClock(0)
        self.system, self.mocks = build_simulated_system(config, 0, log=self.log)
        self.hh_seq = 0
        self.last_cmd_packet = None
        self._next_hb = 0
        self._scheduled = []
        self.last_ack = "-"
        self.last_tel = None
        self._sync_link()
        self.preset_at_rest()
        self.log("=== New simulated wheel: starts DISARMED. Press ARM. ===")

    def _frame(self):
        now_wall = time.perf_counter()
        elapsed = (now_wall - self._last_wall) * 1000.0
        self._last_wall = now_wall
        if self.running:
            # Real time x speed, capped so a slow frame cannot jump too far
            self._carry += min(elapsed, 200) * self.speed.get()
            n = int(self._carry // TICK_MS)
            self._carry -= n * TICK_MS
            for _ in range(n):
                self._tick()
        self._refresh()
        self.root.after(FRAME_MS, self._frame)

    def _tick(self):
        now = self.clock.advance(TICK_MS)
        # timed preset actions (e.g. end of a bump)
        due = [a for a in self._scheduled if a[0] <= now]
        if due:
            self._scheduled = [a for a in self._scheduled if a[0] > now]
            for _, fn in due:
                fn()
        # fake handheld heartbeat keeps the link "alive"
        if self.heartbeat_on.get() and now >= self._next_hb:
            self._next_hb = now + HEARTBEAT_MS
            self.system.comm.inject(encode_heartbeat(self.hh_seq), config.PAIRED_HANDHELD_MAC)
        self.system.tick(now)
        for raw in self.system.comm.pop_sent():
            p = decode_packet(raw)
            if p is None:
                continue
            if p["type"] == PKT_ACK:
                self.last_ack = "seq %d %s -> %s (wheel state %s)" % (
                    p["seq"], command_name(p["cmd"]), ack_name(p["status"]),
                    state_name(p["state"]))
                self.log("  << ACK " + self.last_ack)
            elif p["type"] == PKT_TELEMETRY:
                self.last_tel = (p, len(raw), raw)
                if self.show_telemetry.get():
                    self.log("  << TEL " + raw.decode())

    def step(self, ms):
        for _ in range(ms // TICK_MS):
            self._tick()
        self._refresh()

    def schedule(self, delay_ms, fn):
        self._scheduled.append((self.clock.now() + delay_ms, fn))

    # =========================================================================
    # Commands from the fake handheld
    # =========================================================================
    def send_cmd(self, cmd):
        self.hh_seq = (self.hh_seq + 1) & 0xFFFF
        raw = encode_command(self.hh_seq, cmd)
        self.last_cmd_packet = raw
        self._inject(raw, config.PAIRED_HANDHELD_MAC,
                     ">> %s (seq %d)" % (command_name(cmd), self.hh_seq))

    def send_duplicate(self):
        if self.last_cmd_packet is None:
            self.log("(no command sent yet)")
            return
        self._inject(self.last_cmd_packet, config.PAIRED_HANDHELD_MAC,
                     ">> DUPLICATE of last command")

    def send_malformed(self):
        self._inject(b'{"t":"C","s":', config.PAIRED_HANDHELD_MAC,
                     ">> MALFORMED packet")

    def send_foreign(self):
        self.hh_seq = (self.hh_seq + 1) & 0xFFFF
        self._inject(encode_command(self.hh_seq, CMD_DISARM), STRANGER_MAC,
                     ">> DISARM from UNPAIRED device")

    def _inject(self, raw, mac, text):
        if self.system.comm.inject(raw, mac):
            self.log(text)
        else:
            self.log(text + "  [LOST: radio link is down]")

    def _sync_link(self):
        self.system.comm.link_up = self.link_up.get()

    # =========================================================================
    # Sensor values <-> sliders
    # =========================================================================
    def set_var(self, key, value):
        self.vars[key].set(value)      # trace pushes it to the mock

    def _push(self, *_):
        if not hasattr(self, "mocks"):
            return
        m = self.mocks
        g = self._get
        m.load_cell.force = g("force")
        m.load_cell.valid = self.vars["lc_valid"].get()
        m.ultrasonic.distance = g("dist")
        m.ultrasonic.valid = self.vars["us_valid"].get()
        m.imu.accel = (g("ax"), g("ay"), g("az"))
        m.imu.gyro = (g("gx"), g("gy"), g("gz"))
        m.imu.valid = self.vars["imu_valid"].get()
        m.gps.north_m = g("north")
        m.gps.east_m = g("east")
        m.gps.fix = self.vars["gps_fix"].get()

    def _get(self, key):
        try:
            return float(self.vars[key].get())
        except (tk.TclError, ValueError):
            return 0.0

    # ---- presets ----
    def preset_at_rest(self):
        self._scheduled = []
        for k, v in (("force", ms.DEFAULT_FORCE), ("dist", ms.DEFAULT_DISTANCE),
                     ("ax", 0.0), ("ay", 0.0), ("az", 9.81),
                     ("gx", 0.0), ("gy", 0.0), ("gz", 0.0),
                     ("north", 0.0), ("east", 0.0)):
            self.set_var(k, v)
        for k in ("lc_valid", "us_valid", "imu_valid", "gps_fix"):
            self.vars[k].set(True)

    def preset_still(self):
        for k, v in (("ax", 0.0), ("ay", 0.0), ("az", 9.81),
                     ("gx", 0.0), ("gy", 0.0), ("gz", 0.0)):
            self.set_var(k, v)

    def preset_bump(self):
        self.set_var("az", 9.81 + 8.0)
        self.schedule(150, lambda: self.set_var("az", 9.81))
        self.log("Preset: 150 ms bump (single spike, should NOT alarm)")

    def preset_shake(self, ms_=None):
        self.set_var("ax", 4.0)
        self.set_var("gz", 60.0)
        if ms_:
            self.schedule(ms_, self.preset_still)
            self.log("Preset: shake for %d ms" % ms_)
        else:
            self.log("Preset: shake (until 'Hold still')")

    def preset_ride_away(self):
        self.set_var("ax", 2.5)
        self.set_var("gz", 200.0)
        self.set_var("north", 100.0)
        self.log("Preset: ride away (motion + 100 m GPS move)")

    def preset_force(self, frac):
        self.set_var("force", round(ms.DEFAULT_FORCE * frac, 1))
        self.log("Preset: clamp force -> %d %% of normal" % int(frac * 100))

    def preset_wheel_removed(self):
        self.set_var("force", 40.0)
        self.set_var("dist", ms.DEFAULT_DISTANCE + 15.0)
        self.log("Preset: wheel pulled out (force 40 %, distance +15 cm)")

    # =========================================================================
    # UI construction
    # =========================================================================
    def _build_ui(self):
        root = self.root
        root.columnconfigure(0, weight=0)
        root.columnconfigure(1, weight=1)
        root.rowconfigure(1, weight=1)

        left = ttk.Frame(root, padding=6)
        left.grid(row=0, column=0, rowspan=2, sticky="nsw")
        right = ttk.Frame(root, padding=6)
        right.grid(row=0, column=1, sticky="nsew")
        right.columnconfigure(0, weight=1)
        right.columnconfigure(1, weight=1)

        self._build_sensors(left)
        self._build_presets(left)
        self._build_status(right)
        self._build_controls(right)
        self._build_log(root)

    def _slider(self, parent, row, key, label, lo, hi, res, unit):
        var = tk.DoubleVar(value=0.0)
        self.vars[key] = var
        ttk.Label(parent, text=label, width=12).grid(row=row, column=0, sticky="w")
        tk.Scale(parent, variable=var, from_=lo, to=hi, resolution=res,
                 orient="horizontal", length=230, showvalue=False
                 ).grid(row=row, column=1)
        ttk.Entry(parent, textvariable=var, width=8).grid(row=row, column=2)
        ttk.Label(parent, text=unit, width=6).grid(row=row, column=3, sticky="w")
        var.trace_add("write", self._push)

    def _check(self, parent, row, key, text):
        var = tk.BooleanVar(value=True)
        self.vars[key] = var
        ttk.Checkbutton(parent, text=text, variable=var, command=self._push
                        ).grid(row=row, column=0, columnspan=4, sticky="w")

    def _build_sensors(self, parent):
        f = ttk.LabelFrame(parent, text="Sensor readings (what the mock sensors report)",
                           padding=6)
        f.grid(row=0, column=0, sticky="new")
        r = 0
        ttk.Label(f, text="Load cell", font=("", 9, "bold")).grid(row=r, column=0, sticky="w"); r += 1
        self._slider(f, r, "force", "Clamp force", 0, 150, 0.5, "N"); r += 1
        self._check(f, r, "lc_valid", "load cell reading valid"); r += 1

        ttk.Label(f, text="Ultrasonic", font=("", 9, "bold")).grid(row=r, column=0, sticky="w"); r += 1
        self._slider(f, r, "dist", "Distance", 0, 60, 0.1, "cm"); r += 1
        self._check(f, r, "us_valid", "ultrasonic reading valid (echo received)"); r += 1

        ttk.Label(f, text="IMU", font=("", 9, "bold")).grid(row=r, column=0, sticky="w"); r += 1
        for k, lab in (("ax", "Accel X"), ("ay", "Accel Y"), ("az", "Accel Z")):
            self._slider(f, r, k, lab, -30, 30, 0.1, "m/s²"); r += 1
        for k, lab in (("gx", "Gyro X"), ("gy", "Gyro Y"), ("gz", "Gyro Z")):
            self._slider(f, r, k, lab, -300, 300, 1, "deg/s"); r += 1
        self._check(f, r, "imu_valid", "IMU reading valid"); r += 1

        ttk.Label(f, text="GPS", font=("", 9, "bold")).grid(row=r, column=0, sticky="w"); r += 1
        self._slider(f, r, "north", "North of home", -200, 200, 1, "m"); r += 1
        self._slider(f, r, "east", "East of home", -200, 200, 1, "m"); r += 1
        self._check(f, r, "gps_fix", "GPS has a valid fix"); r += 1

    def _build_presets(self, parent):
        f = ttk.LabelFrame(parent, text="Quick scenarios", padding=6)
        f.grid(row=1, column=0, sticky="new", pady=(6, 0))
        buttons = (
            ("At rest (all normal)", self.preset_at_rest),
            ("Hold still (IMU only)", self.preset_still),
            ("Bump: 150 ms spike", self.preset_bump),
            ("Shake 1 s", lambda: self.preset_shake(1000)),
            ("Shake (hold)", self.preset_shake),
            ("Ride away", self.preset_ride_away),
            ("Clamp loosened (80 %)", lambda: self.preset_force(0.8)),
            ("Clamp cut (20 %)", lambda: self.preset_force(0.2)),
            ("Wheel pulled out", self.preset_wheel_removed),
        )
        for i, (text, fn) in enumerate(buttons):
            ttk.Button(f, text=text, command=fn, width=22).grid(
                row=i // 2, column=i % 2, padx=2, pady=2, sticky="ew")

    def _build_status(self, parent):
        # ---- big state banner ----
        self.state_lbl = tk.Label(parent, text="DISARMED", font=("", 26, "bold"),
                                  fg="white", bg=STATE_COLORS[DISARMED], pady=6)
        self.state_lbl.grid(row=0, column=0, columnspan=2, sticky="ew")
        self.reason_lbl = ttk.Label(parent, text="", font=("", 10))
        self.reason_lbl.grid(row=1, column=0, columnspan=2, sticky="w", pady=(2, 6))

        # ---- event flags + timers ----
        ef = ttk.LabelFrame(parent, text="Event flags (after validity + persistence)",
                            padding=6)
        ef.grid(row=2, column=0, sticky="nsew", padx=(0, 4))
        self.flag_lbls = {}
        self.bars = {}
        timer_for = {"force_warning": "t_force_warn", "force_critical": "t_force_crit",
                     "motion_detected": "t_motion", "sustained_motion": "t_sustained",
                     "separation_detected": "t_separation", "gps_displaced": "t_gps"}
        for i, name in enumerate(FLAGS):
            lbl = tk.Label(ef, text=" " + name + " ", width=20, anchor="w",
                           bg="#e0e0e0", font=("Consolas", 9))
            lbl.grid(row=i, column=0, sticky="w", pady=1)
            self.flag_lbls[name] = lbl
            if name in timer_for:
                bar = ttk.Progressbar(ef, length=120, maximum=1.0)
                bar.grid(row=i, column=1, padx=4)
                self.bars[name] = (bar, timer_for[name])
        ttk.Label(ef, text="bars = persistence timer progress").grid(
            row=len(FLAGS), column=0, columnspan=2, sticky="w")
        ttk.Label(ef, text="TAMPERING -> IDLE quiet timer (5 s):").grid(
            row=len(FLAGS) + 1, column=0, sticky="w")
        self.clear_bar = ttk.Progressbar(ef, length=120, maximum=1.0)
        self.clear_bar.grid(row=len(FLAGS) + 1, column=1, padx=4)
        ttk.Label(ef, text="Calibration progress:").grid(
            row=len(FLAGS) + 2, column=0, sticky="w")
        self.cal_bar = ttk.Progressbar(ef, length=120, maximum=1.0)
        self.cal_bar.grid(row=len(FLAGS) + 2, column=1, padx=4)

        # ---- derived values ----
        dv = ttk.LabelFrame(parent, text="Processed values", padding=6)
        dv.grid(row=2, column=1, sticky="nsew")
        self.derived = ttk.Label(dv, text="", font=("Consolas", 9), justify="left")
        self.derived.grid(row=0, column=0, sticky="nw")

        # ---- actuators ----
        af = ttk.LabelFrame(parent, text="Alarm outputs (virtual)", padding=6)
        af.grid(row=3, column=0, sticky="nsew", padx=(0, 4), pady=(6, 0))
        self.led_canvas = tk.Canvas(af, width=44, height=44, highlightthickness=0)
        self.led_canvas.grid(row=0, column=0, rowspan=2)
        self.led_dot = self.led_canvas.create_oval(4, 4, 40, 40, fill="#400", outline="#222")
        ttk.Label(af, text="LED").grid(row=2, column=0)
        self.spk_lbl = tk.Label(af, text="speaker: off", width=16, font=("", 11, "bold"))
        self.spk_lbl.grid(row=0, column=1, padx=8, sticky="w")
        self.mute_lbl = ttk.Label(af, text="")
        self.mute_lbl.grid(row=1, column=1, padx=8, sticky="w")

        # ---- comm ----
        cf = ttk.LabelFrame(parent, text="Radio / commands", padding=6)
        cf.grid(row=3, column=1, sticky="nsew", pady=(6, 0))
        self.comm_lbl = ttk.Label(cf, text="", font=("Consolas", 9), justify="left")
        self.comm_lbl.grid(row=0, column=0, sticky="nw")

    def _build_controls(self, parent):
        # ---- handheld commands ----
        hf = ttk.LabelFrame(parent, text="Fake handheld: send command", padding=6)
        hf.grid(row=4, column=0, sticky="nsew", padx=(0, 4), pady=(6, 0))
        for i, (text, cmd) in enumerate((("ARM", CMD_ARM), ("DISARM", CMD_DISARM),
                                         ("SILENCE", CMD_SILENCE),
                                         ("RESET_ALARM", CMD_RESET_ALARM),
                                         ("REQUEST_STATUS", CMD_REQUEST_STATUS))):
            ttk.Button(hf, text=text, width=15,
                       command=lambda c=cmd: self.send_cmd(c)).grid(
                row=i // 3, column=i % 3, padx=2, pady=2)
        ttk.Separator(hf).grid(row=2, column=0, columnspan=3, sticky="ew", pady=4)
        ttk.Button(hf, text="Resend last (dup)", width=15,
                   command=self.send_duplicate).grid(row=3, column=0, padx=2)
        ttk.Button(hf, text="Malformed pkt", width=15,
                   command=self.send_malformed).grid(row=3, column=1, padx=2)
        ttk.Button(hf, text="From stranger", width=15,
                   command=self.send_foreign).grid(row=3, column=2, padx=2)
        ttk.Checkbutton(hf, text="Radio link up", variable=self.link_up,
                        command=self._sync_link).grid(row=4, column=0, sticky="w", pady=(4, 0))
        ttk.Checkbutton(hf, text="Handheld heartbeat", variable=self.heartbeat_on
                        ).grid(row=4, column=1, columnspan=2, sticky="w", pady=(4, 0))

        # ---- time ----
        tf = ttk.LabelFrame(parent, text="Simulated time", padding=6)
        tf.grid(row=4, column=1, sticky="nsew", pady=(6, 0))
        self.time_lbl = ttk.Label(tf, text="t = 0 ms", font=("Consolas", 12, "bold"))
        self.time_lbl.grid(row=0, column=0, columnspan=4, sticky="w")
        self.run_btn = ttk.Button(tf, text="Pause", width=8, command=self.toggle_run)
        self.run_btn.grid(row=1, column=0, padx=2)
        for i, s in enumerate((1, 5, 20)):
            ttk.Radiobutton(tf, text="x%d" % s, value=s, variable=self.speed
                            ).grid(row=1, column=1 + i)
        ttk.Button(tf, text="Step 100 ms", command=lambda: self.step(100)).grid(
            row=2, column=0, columnspan=2, padx=2, pady=2, sticky="ew")
        ttk.Button(tf, text="Step 1 s", command=lambda: self.step(1000)).grid(
            row=2, column=2, columnspan=2, padx=2, pady=2, sticky="ew")
        ttk.Button(tf, text="Restart wheel (power cycle)", command=self._new_system
                   ).grid(row=3, column=0, columnspan=4, sticky="ew", pady=(4, 0))

    def _build_log(self, root):
        lf = ttk.LabelFrame(root, text="Event log (same text the ESP32 prints in Thonny)",
                            padding=4)
        lf.grid(row=1, column=1, sticky="nsew", padx=6, pady=(0, 6))
        lf.rowconfigure(0, weight=1)
        lf.columnconfigure(0, weight=1)
        self.log_box = ScrolledText(lf, height=12, font=("Consolas", 9), wrap="word")
        self.log_box.grid(row=0, column=0, sticky="nsew")
        bar = ttk.Frame(lf)
        bar.grid(row=1, column=0, sticky="ew")
        ttk.Checkbutton(bar, text="Log every telemetry packet (5 Hz)",
                        variable=self.show_telemetry).pack(side="left")
        ttk.Button(bar, text="Clear log",
                   command=lambda: self.log_box.delete("1.0", "end")).pack(side="right")

    def toggle_run(self):
        self.running = not self.running
        self.run_btn.config(text="Pause" if self.running else "Run")
        self._last_wall = time.perf_counter()

    def log(self, text):
        if not hasattr(self, "log_box"):
            return
        self.log_box.insert("end", text.rstrip("\n") + "\n")
        self.log_box.see("end")

    # =========================================================================
    # Refresh display
    # =========================================================================
    def _refresh(self):
        now = self.clock.now()
        sysm = self.system
        sm = sysm.sm
        sen = sysm.sensors
        ev = sen.get_events()

        self.time_lbl.config(text="t = %d ms  (%.1f s)" % (now, now / 1000.0))
        self.state_lbl.config(text=STATE_NAMES[sm.state], bg=STATE_COLORS[sm.state])
        self.reason_lbl.config(text="%s for %.1f s   |   was %s   |   reason: %s" % (
            STATE_NAMES[sm.state], sm.time_in_state(now) / 1000.0,
            STATE_NAMES[sm.previous_state], reasons_to_text(sm.transition_reason)))

        for name, lbl in self.flag_lbls.items():
            on = ev[name]
            color = "#e53935" if on and name == "sensor_fault" else ("#ffb300" if on else "#e0e0e0")
            lbl.config(bg=color)
        for name, (bar, attr) in self.bars.items():
            bar["value"] = getattr(sen, attr).progress(now)
        self.clear_bar["value"] = sm.clear_progress(now)
        self.cal_bar["value"] = sen.calibration_progress(now) if sm.state == ARMING else 0

        def f(x, fmt="%.2f"):
            return "-" if x is None else fmt % x

        cal = CAL_STATUS_NAMES[sen.cal_status]
        if sen.cal_fail_reason:
            cal += " (%s)" % calfail_to_text(sen.cal_fail_reason)
        lines = [
            "Baselines        : %s" % ("set" if sen.baseline_ready else "none (not armed)"),
            "  F0 (force)     : %s N" % f(sen.f0),
            "  d0 (distance)  : %s cm" % f(sen.d0),
            "  GPS home       : %s" % ("set" if sen.gps0 else "-"),
            "Force            : %s N" % f(sen.force),
            "  force loss     : %s %%   (warn %d%%, crit %d%%)" % (
                f(None if sen.force_loss is None else sen.force_loss * 100, "%.1f"),
                config.FORCE_WARNING_LOSS * 100, config.FORCE_CRITICAL_LOSS * 100),
            "Distance         : %s cm, dev %s (limit %.1f)" % (
                f(sen.distance, "%.1f"), f(sen.distance_dev, "%.1f"), config.SEPARATION_CM),
            "Accel disturbance: %s m/s² (limit %.1f)" % (
                f(sen.accel_disturbance), config.ACCEL_MOTION_THRESHOLD),
            "Gyro magnitude   : %s deg/s (limit %.0f)" % (
                f(sen.gyro_mag, "%.1f"), config.GYRO_MOTION_THRESHOLD),
            "Tilt from armed  : %s deg (limit %.0f)" % (
                f(sen.tilt_deg, "%.1f"), config.TILT_THRESHOLD_DEG),
            "Moving right now : %s" % ("YES" if sen.moving_raw else "no"),
            "GPS displacement : %s m (limit %.0f)" % (
                f(sen.gps_disp_m, "%.1f"), config.GPS_DISPLACEMENT_M),
            "Calibration      : %s" % cal,
            "Fault flags      : %s" % faults_to_text(sen.fault_flags),
        ]
        self.derived.config(text="\n".join(lines))

        al = sysm.alarm
        self.led_canvas.itemconfig(self.led_dot, fill="#ff1744" if al.led_on else "#400")
        self.spk_lbl.config(text="speaker: BEEP" if al.speaker_on else "speaker: off",
                            bg="#ffeb3b" if al.speaker_on else self.root.cget("bg"))
        self.mute_lbl.config(text="SILENCED (state unchanged)" if al.muted else "not silenced")

        h = sysm.commands
        tel = ""
        if self.last_tel:
            p, size, _ = self.last_tel
            tel = "last telemetry   : #%d, %d bytes (limit 250)" % (p["seq"], size)
        self.comm_lbl.config(text="\n".join([
            "Radio link       : %s" % ("UP" if self.link_up.get() else "DOWN"),
            "Wheel sees peer  : %s" % ("OK" if sysm.comm_ok else "LOST (timeout %d ms)"
                                        % config.COMM_TIMEOUT_MS),
            "Last ACK         : %s" % self.last_ack,
            "Commands ok/dup  : %d / %d" % (h.count_ok, h.count_duplicate),
            "Malformed/unauth : %d / %d" % (h.count_malformed, h.count_unauthorized),
            tel,
        ]))


def main():
    root = tk.Tk()
    try:
        ttk.Style().theme_use("vista" if sys.platform == "win32" else "clam")
    except tk.TclError:
        pass
    Bench(root)
    root.mainloop()


if __name__ == "__main__":
    main()
