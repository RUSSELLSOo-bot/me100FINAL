# wheel/sensors/load_cell.py
# -----------------------------------------------------------------------------
# Load-cell interface (clamping force). Upload to /wheel/sensors/load_cell.py.
#
# Any load-cell class (mock or real) must provide:
#     read(now) -> force as a float (Newtons), or None if the reading failed
#
# read() must return quickly: if the amplifier has no new sample ready, return
# the previous value or None instead of waiting.
# -----------------------------------------------------------------------------


class LoadCell:
    """Interface. Subclass this for the real driver."""

    def read(self, now):
        raise NotImplementedError


class HardwareLoadCell(LoadCell):
    """PLACEHOLDER for the real driver (pass 2).

    The amplifier chip / model has not been chosen yet, so nothing is
    implemented. Use config.LOAD_CELL_DATA_PIN, LOAD_CELL_CLOCK_PIN and
    LOAD_CELL_SCALE (>>> REQUIRES CONFIGURATION <<<).
    """

    def __init__(self, cfg):
        raise NotImplementedError("Load-cell driver not written yet: "
                                  "set SIMULATION_MODE = True")
