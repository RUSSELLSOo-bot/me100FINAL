# wheel/command_handler.py
# -----------------------------------------------------------------------------
# Checks incoming radio packets before anything can affect the security state.
# Upload to /wheel/command_handler.py.
#
#   1. Malformed packet            -> dropped, counted, no reply
#   2. Not from the paired MAC     -> dropped, counted, no reply
#   3. Heartbeat from paired peer  -> just marks the link as alive
#   4. Command seen before (same sequence number) -> ACK_DUPLICATE is sent
#      again with the ORIGINAL result, the command is NOT executed twice
#   5. Otherwise                   -> executor(cmd, now) runs it, ACK returned
#
# SECURITY NOTE: checking the sender MAC is only *peer filtering*. MAC
# addresses can be spoofed, so it is NOT authentication. Real protection
# needs ESP-NOW encryption (PMK/LMK in config) and/or a shared-secret message
# code - see README "Security limitations".
# -----------------------------------------------------------------------------

from common.constants import ACK_DUPLICATE
from common.protocol import (decode_packet, encode_ack, PKT_COMMAND,
                             PKT_HEARTBEAT)

RECENT_SEQS = 8   # how many recent command sequence numbers are remembered


class CommandHandler:

    def __init__(self, paired_mac, executor, get_state, log=print):
        self.paired_mac = paired_mac
        self.executor = executor      # fn(cmd, now) -> ACK status
        self.get_state = get_state    # fn() -> current security state
        self.log = log
        self.last_peer_rx = None      # ticks_ms of last valid packet from peer
        self._recent = []             # [(seq, cmd, status)]
        self.count_ok = 0
        self.count_duplicate = 0
        self.count_malformed = 0
        self.count_unauthorized = 0

    def handle(self, raw, mac, now):
        """Process one packet. Returns ACK bytes to send back, or None."""
        pkt = decode_packet(raw)
        if pkt is None:
            self.count_malformed += 1
            self.log("[CMD] Malformed packet ignored")
            return None
        if mac != self.paired_mac:
            self.count_unauthorized += 1
            self.log("[CMD] Packet from unpaired device ignored")
            return None

        self.last_peer_rx = now

        if pkt["type"] == PKT_HEARTBEAT:
            return None
        if pkt["type"] != PKT_COMMAND:
            return None     # wheel ignores ACK/telemetry packets

        seq, cmd = pkt["seq"], pkt["cmd"]
        for s, c, status in self._recent:
            if s == seq and c == cmd:
                self.count_duplicate += 1
                self.log("[CMD] Duplicate seq %d ignored (re-sending ACK)" % seq)
                return encode_ack(seq, cmd, ACK_DUPLICATE, self.get_state())

        status = self.executor(cmd, now)
        self.count_ok += 1
        self._recent.append((seq, cmd, status))
        if len(self._recent) > RECENT_SEQS:
            self._recent.pop(0)
        return encode_ack(seq, cmd, status, self.get_state())
