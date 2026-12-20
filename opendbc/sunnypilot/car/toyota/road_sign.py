"""
HL-FEAT(stop-sign): the car camera's own stop-sign report, read from raw frames.

The Highlander's forward camera sends 0x36D on bus 2 about once a second and once more at each change (8 bytes, no DBC
entry). Byte 3 is the sign the dash shows: 0x71 = stop sign on the owner's logs (277 episodes, 2026-12-19); 0x72 is
probably yield and counts as no sign. This reader keeps the latest frame and says "stop sign" only while that frame is
0x71 and under STALE_S old. Anything else is no sign: no frame yet, a stale frame, a wrong length, another bus, another
value. It reads raw frames (like low_set_speed.py), so a missing message can never become a CAN error, and it sends
nothing. Never raises.
"""
SIGN_ADDR = 0x36D
SIGN_BUS = 2
SIGN_LEN = 8
SIGN_BYTE = 3
STOP_SIGN_CODE = 0x71
STALE_S = 2.5            # the message comes every 1.01 s: two missed frames and a margin
STALE_UPDATES = 300      # the same limit counted in carstate updates (100 Hz), for a clock that does not advance


class RoadSign:
  def __init__(self):
    self._code = 0
    self._t_frame: int | None = None   # nanos of the update that carried the latest frame
    self._t_now = 0
    self._updates = STALE_UPDATES
    self.stop_sign = False
    self.code = 0

  def feed_frames(self, can_packets) -> None:
    """Every frame of one update, [(nanos, [(address, dat, src), ...]), ...], before it is parsed."""
    try:
      for nanos, frames in can_packets:
        self._t_now = max(self._t_now, int(nanos))
        for address, dat, src in frames:
          if address == SIGN_ADDR and src == SIGN_BUS:
            if len(dat) == SIGN_LEN:
              self._code = int(dat[SIGN_BYTE])
              self._t_frame = int(nanos)
              self._updates = 0
            else:  # a malformed frame is no reading: fail closed until a good one comes
              self._t_frame = None
    except Exception:
      self._t_frame = None

  def update(self) -> None:
    """One carstate update: publishes stop_sign and code (the raw byte while fresh, else 0)."""
    self._updates = min(self._updates + 1, STALE_UPDATES)
    fresh = (self._t_frame is not None and self._updates < STALE_UPDATES and
             0 <= self._t_now - self._t_frame < int(STALE_S * 1e9))
    self.code = self._code if fresh else 0
    self.stop_sign = fresh and self._code == STOP_SIGN_CODE
