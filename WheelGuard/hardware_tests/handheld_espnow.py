# handheld_espnow.py - HANDHELD board: shows the wheel's screen and arms/disarms it
# over ESP-NOW. Run in Thonny (or save as main.py). Pair with wheel_espnow.py.
# Needs screen.py on the board.
#
# BOOT button: wheel DISARMED -> sends ARM, anything else -> sends DISARM.
# If nothing has arrived from the wheel for 3 s the last readings stay on screen and
# the top line becomes "NO LINK <last state>".
import network, espnow
from time import ticks_ms, ticks_diff
from machine import Pin
from screen import Screen

BCAST = b"\xff" * 6
WHEEL_MAC = b'\xb8\xf8b\xd7\x84\x04'  # wheel's MAC (BCAST = accept anyone)
LINK_TIMEOUT_MS = 3000

scr = Screen()
scr.show("NO LINK\nyet")
sta = network.WLAN(network.STA_IF)
sta.active(True)
sta.disconnect()
sta.config(channel=1)        # both boards must use the same channel
print("handheld MAC:", sta.config("mac"))
e = espnow.ESPNow()
e.active(True)
e.add_peer(WHEEL_MAC)
btn = Pin(0, Pin.IN, Pin.PULL_UP)

state = None                 # wheel state, from the first line of its screen text
last_rx = None
last_text = "?"              # last screen text from the wheel (kept if the link drops)
linked = False
btn_prev = 1

while True:
    host, msg = e.irecv(50)  # wait up to 50 ms for the wheel's screen text
    if msg and not (WHEEL_MAC == BCAST or bytes(host) == WHEEL_MAC):
        print("ignored message from", bytes(host), "(not WHEEL_MAC)")
    elif msg:
        text = bytes(msg).decode()
        if not linked:
            print("link up, wheel says:", text.replace("\n", " | "))
        state = text.split("\n")[0]
        last_rx, linked = ticks_ms(), True
        last_text = text
        scr.show(text)       # picks the text size from the number of lines
    elif linked and ticks_diff(ticks_ms(), last_rx) > LINK_TIMEOUT_MS:
        linked, state = False, None
        # keep the last readings on screen; only the top line changes
        lines = last_text.split("\n")
        lines[0] = "NO LINK " + lines[0]
        scr.show("\n".join(lines))
        print("link lost")

    b = btn.value()
    if b == 0 and btn_prev == 1:
        cmd = b"ARM" if state == "DISARMED" else b"DISARM"
        try:
            e.send(WHEEL_MAC, cmd)
            print("sent", cmd)
        except OSError as err:
            print("send failed:", err)
    btn_prev = b
