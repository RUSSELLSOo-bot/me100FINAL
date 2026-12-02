# wheel/communication.py
# -----------------------------------------------------------------------------
# Radio transport for the wheel. Upload to /wheel/communication.py.
#
# Any transport must provide:
#     receive()   -> (raw_bytes, mac) or None    never blocks
#     send(raw)   -> True if handed to the radio
#
# MockCommunication (below) keeps packets in memory so everything can be
# tested on a PC or a single ESP32. The "other side" (the bench / simulated
# handheld) calls inject() to deliver a packet and pop_sent() to read what
# the wheel transmitted.
#
# EspNowCommunication is a pass-2 placeholder.
# -----------------------------------------------------------------------------

MAX_QUEUE = 32


class MockCommunication:

    def __init__(self):
        self.link_up = True      # set False to simulate radio loss
        self._inbox = []
        self._outbox = []
        self.dropped = 0

    # ---- wheel side ----
    def receive(self):
        if self._inbox:
            return self._inbox.pop(0)
        return None

    def send(self, raw):
        if not self.link_up:
            self.dropped += 1
            return False
        self._outbox.append(raw)
        if len(self._outbox) > MAX_QUEUE:
            self._outbox.pop(0)
        return True

    # ---- "handheld" side (bench / simulation / tests) ----
    def inject(self, raw, mac):
        """Deliver a packet to the wheel, as if received over the air."""
        if not self.link_up:
            self.dropped += 1
            return False
        self._inbox.append((raw, mac))
        if len(self._inbox) > MAX_QUEUE:
            self._inbox.pop(0)
        return True

    def pop_sent(self):
        """Everything the wheel has sent since the last call."""
        out = self._outbox
        self._outbox = []
        return out


class EspNowCommunication:
    """PLACEHOLDER (pass 2): real ESP-NOW link.

    Will use network.WLAN(STA_IF) on config.WIFI_CHANNEL, espnow.ESPNow(),
    add_peer(config.PAIRED_HANDHELD_MAC, lmk=config.ESPNOW_LMK) and
    irecv(0) (timeout 0 = never block) inside receive().
    """

    def __init__(self, cfg):
        raise NotImplementedError("ESP-NOW transport comes in pass 2: "
                                  "use MockCommunication for now")
