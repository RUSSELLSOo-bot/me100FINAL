# hx711_diag.py - step-by-step HX711 / load cell check. Run in Thonny.
# Self-contained (no loadCellFirm.py needed). Feather ESP32 V2: DT=32, SCK=33.
# Read the printed verdicts top to bottom; the first FAIL is the problem.
import time
from machine import Pin, disable_irq, enable_irq

DT_PIN, SCK_PIN = 32, 33

dt = Pin(DT_PIN, Pin.IN)
sck = Pin(SCK_PIN, Pin.OUT, value=0)


def wait_ready(timeout_ms=500):
    t0 = time.ticks_ms()
    while dt.value():
        if time.ticks_diff(time.ticks_ms(), t0) > timeout_ms:
            return False
    return True


def read_raw():
    if not wait_ready():
        return None
    i = disable_irq()
    v = 0
    for _ in range(24):
        sck(1); sck(0)
        v = v << 1 | dt.value()
    sck(1); sck(0)            # 25th pulse -> channel A, gain 128
    enable_irq(i)
    return v - (1 << 24) if v & 0x800000 else v


print("\n=== STEP 1: DT pin idle level ===")
# HX711 pulls DT low when a sample is ready (~10 or 80 Hz). Sample it for 1 s.
lows = highs = 0
t0 = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), t0) < 1000:
    if dt.value(): highs += 1
    else: lows += 1
print("DT high %d, low %d" % (highs, lows))
if lows == 0:
    print("FAIL: DT never goes low -> HX711 unpowered, DT not connected, or DT/SCK swapped")
elif highs == 0:
    print("WARN: DT always low -> DT shorted to GND, or SCK stuck high / board not clocking")
else:
    print("OK: HX711 is toggling DT")

print("\n=== STEP 2: power-down / wake test (proves SCK is wired) ===")
sck(1); time.sleep_us(100)    # SCK high >60 us -> HX711 powers down, DT goes high
pd = dt.value()
sck(0); time.sleep_ms(500)    # wake up
woke = wait_ready(1000)
print("DT during power-down:", pd, " ready after wake:", woke)
if pd == 1 and woke:
    print("OK: SCK controls the chip")
else:
    print("FAIL: SCK doesn't reach the HX711 (check pin 33 wire, or DT/SCK swapped)")

print("\n=== STEP 3: raw readings, NO load (20 samples) ===")
read_raw()                    # discard first after wake
vals = [read_raw() for _ in range(20)]
print(vals)
good = [v for v in vals if v is not None]
if not good:
    print("FAIL: no readings (timeouts)")
else:
    mn, mx = min(good), max(good)
    avg = sum(good) // len(good)
    print("min %d  max %d  avg %d  spread %d" % (mn, mx, avg, mx - mn))
    if mn in (8388607, -8388608) or mx in (8388607, -8388608):
        print("FAIL: saturated -> a bridge wire (E+/E-/A+/A-) is open or miswired")
    elif all(v in (0, -1) for v in good):
        print("FAIL: all 0/-1 -> DT reads constant; check DT wire / HX711 power")
    elif mx - mn > 20000:
        print("WARN: very noisy -> loose wire, missing common GND, or long unshielded leads")
    else:
        print("OK: plausible idle readings")
    base = avg

print("\n=== STEP 4: press / load the cell now (10 s) ===")
print("Watch 'delta' - it should change clearly and return when released.")
t0 = time.ticks_ms()
while time.ticks_diff(time.ticks_ms(), t0) < 10000:
    v = read_raw()
    if v is None:
        print("timeout")
    else:
        print("raw %9d   delta %8d" % (v, v - base))
    time.sleep_ms(200)

print("\nIf delta barely moves: cell mounted wrong (force not bending it),")
print("A+/A- on wrong wires, or wrong cell colour mapping. If delta goes")
print("negative under load: swap A+/A- (or just use abs()). Done.")
