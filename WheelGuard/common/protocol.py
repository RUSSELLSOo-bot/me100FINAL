# common/protocol.py
# -----------------------------------------------------------------------------
# Radio packet format shared by both boards. Upload to /common/protocol.py.
#
# Packets are small JSON objects (easy to read while debugging). Every packet
# has a type field "t":
#     "C" command    handheld -> wheel
#     "A" ACK        wheel -> handheld
#     "T" telemetry  wheel -> handheld
#     "H" heartbeat  handheld -> wheel (lets the wheel know the link is alive)
#
# Telemetry uses short keys on the wire so it stays under the ESP-NOW payload
# limit (250 bytes); decode_packet() turns it back into the readable dict
# described in the spec. If a packet would exceed the limit, the encoder
# raises ValueError (switch to struct.pack() in that case).
#
# decode_packet() NEVER raises on bad input: malformed / unknown packets come
# back as None, so they cannot affect the security state.
# -----------------------------------------------------------------------------

import json

from common.constants import VALID_COMMANDS

MAX_PAYLOAD = 250   # ESP-NOW v1 payload limit in bytes

PKT_COMMAND = "C"
PKT_ACK = "A"
PKT_TELEMETRY = "T"
PKT_HEARTBEAT = "H"

MAX_SEQ = 0xFFFF    # sequence numbers wrap at 16 bits


def _finish(obj):
    data = json.dumps(obj).replace(" ", "").encode()
    if len(data) > MAX_PAYLOAD:
        raise ValueError("packet too large: %d bytes" % len(data))
    return data


def _r(x, nd):
    """Round a float for the wire (None -> 0)."""
    if x is None:
        return 0
    return round(float(x), nd)


# ---- Encoders ---------------------------------------------------------------

def encode_command(seq, cmd):
    return _finish({"t": PKT_COMMAND, "s": seq & MAX_SEQ, "c": cmd})


def encode_heartbeat(seq):
    return _finish({"t": PKT_HEARTBEAT, "s": seq & MAX_SEQ})


def encode_ack(seq, cmd, status, state):
    return _finish({"t": PKT_ACK, "s": seq & MAX_SEQ, "c": cmd,
                    "k": status, "st": state})


def encode_telemetry(tel):
    """tel is the readable dict from the spec (seq, state, reason, ...)."""
    a = tel.get("accel") or (0, 0, 0)
    g = tel.get("gyro") or (0, 0, 0)
    return _finish({
        "t": PKT_TELEMETRY,
        "q": tel["seq"] & MAX_SEQ,
        "st": tel["state"],
        "r": tel["reason"],
        "f": _r(tel.get("force"), 2),
        "fl": _r(tel.get("force_loss"), 3),
        "d": _r(tel.get("distance"), 1),
        "a": [_r(a[0], 2), _r(a[1], 2), _r(a[2], 2)],
        "g": [_r(g[0], 1), _r(g[1], 1), _r(g[2], 1)],
        "la": _r(tel.get("lat"), 6),
        "lo": _r(tel.get("lon"), 6),
        "gv": 1 if tel.get("gps_valid") else 0,
        "m": 1 if tel.get("alarm_muted") else 0,
        "ff": tel.get("fault_flags", 0),
    })


# ---- Decoder ----------------------------------------------------------------

def _is_int(x):
    return isinstance(x, int) and not isinstance(x, bool)


def _seq_ok(x):
    return _is_int(x) and 0 <= x <= MAX_SEQ


def decode_packet(data):
    """Return a validated dict, or None if the packet is malformed."""
    try:
        if isinstance(data, (bytes, bytearray)):
            if len(data) > MAX_PAYLOAD:
                return None
            data = data.decode()
        obj = json.loads(data)
    except Exception:
        return None
    if not isinstance(obj, dict):
        return None

    t = obj.get("t")
    try:
        if t == PKT_COMMAND:
            seq, cmd = obj.get("s"), obj.get("c")
            if not _seq_ok(seq) or not _is_int(cmd) or cmd not in VALID_COMMANDS:
                return None
            return {"type": PKT_COMMAND, "seq": seq, "cmd": cmd}

        if t == PKT_HEARTBEAT:
            if not _seq_ok(obj.get("s")):
                return None
            return {"type": PKT_HEARTBEAT, "seq": obj["s"]}

        if t == PKT_ACK:
            for k in ("s", "c", "k", "st"):
                if not _is_int(obj.get(k)):
                    return None
            return {"type": PKT_ACK, "seq": obj["s"], "cmd": obj["c"],
                    "status": obj["k"], "state": obj["st"]}

        if t == PKT_TELEMETRY:
            a, g = obj["a"], obj["g"]
            if len(a) != 3 or len(g) != 3:
                return None
            return {
                "type": PKT_TELEMETRY,
                "seq": int(obj["q"]),
                "state": int(obj["st"]),
                "reason": int(obj["r"]),
                "force": float(obj["f"]),
                "force_loss": float(obj["fl"]),
                "distance": float(obj["d"]),
                "accel": [float(v) for v in a],
                "gyro": [float(v) for v in g],
                "lat": float(obj["la"]),
                "lon": float(obj["lo"]),
                "gps_valid": bool(obj["gv"]),
                "alarm_muted": bool(obj["m"]),
                "fault_flags": int(obj["ff"]),
            }
    except Exception:
        return None
    return None


def mac_to_str(mac):
    """b'\\xaa\\xbb..' -> 'AA:BB:..' for printing."""
    if mac is None:
        return "None"
    if isinstance(mac, str):
        return mac
    return ":".join(["%02X" % b for b in mac])
