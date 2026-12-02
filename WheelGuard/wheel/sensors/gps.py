# wheel/sensors/gps.py
# -----------------------------------------------------------------------------
# GPS interface. Upload to /wheel/sensors/gps.py.
#
# Any GPS class (mock or real) must provide:
#     read(now) -> {"lat": float_deg, "lon": float_deg, "valid": bool}
#                  or None if nothing has been received yet
#
# "valid" False means no fix. An invalid fix is NEVER treated as theft and
# GPS is not required for arming.
#
# A real driver should read whatever bytes are waiting on the UART
# (uart.any()) and parse complete NMEA sentences, without waiting.
# -----------------------------------------------------------------------------

import math

EARTH_RADIUS_M = 6371000.0


def distance_m(lat1, lon1, lat2, lon2):
    """Great-circle distance between two lat/lon points in metres."""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_RADIUS_M * math.asin(math.sqrt(min(1.0, a)))


def offset_latlon(lat, lon, north_m, east_m):
    """Move a lat/lon point by a few metres north/east (used by the mocks)."""
    dlat = north_m / EARTH_RADIUS_M
    dlon = east_m / (EARTH_RADIUS_M * math.cos(math.radians(lat)))
    return lat + math.degrees(dlat), lon + math.degrees(dlon)


class Gps:
    """Interface. Subclass this for the real driver."""

    def read(self, now):
        raise NotImplementedError


class HardwareGps(Gps):
    """PLACEHOLDER for the real driver (pass 2).

    GPS module and UART wiring not decided: see config.GPS_UART_ID,
    GPS_TX_PIN, GPS_RX_PIN, GPS_BAUD (>>> REQUIRES CONFIGURATION <<<).
    """

    def __init__(self, cfg):
        raise NotImplementedError("GPS driver not written yet: "
                                  "set SIMULATION_MODE = True")
