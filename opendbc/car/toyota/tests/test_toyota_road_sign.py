"""HL-FEAT(stop-sign): the camera's stop-sign report from raw 0x36D frames (opendbc/sunnypilot/car/toyota/road_sign.py)
and its wiring into the Toyota carstate (the Highlander TSS2 only)."""
import unittest

from opendbc.car.structs import CarStateSP
from opendbc.car.toyota.values import CAR
from opendbc.sunnypilot.car.toyota.road_sign import SIGN_ADDR, SIGN_BUS, STALE_UPDATES, RoadSign

MS = 1_000_000


def frame(code, n=8):
  d = bytearray(n)
  if n > 3:
    d[3] = code
  return bytes(d)


class TestRoadSign(unittest.TestCase):
  def run_updates(self, r, t_ms, frames=(), n=1):
    """n carstate updates 10 ms apart, the frames in the first one; returns the time after them."""
    for k in range(n):
      r.feed_frames([(t_ms * MS, list(frames) if k == 0 else [])])
      r.update()
      t_ms += 10
    return t_ms

  def test_stop_sign_fresh_then_stale(self):
    r = RoadSign()
    r.update()
    self.assertEqual((r.stop_sign, r.code), (False, 0))            # no frame yet
    t = self.run_updates(r, 1000, [(SIGN_ADDR, frame(0x71), SIGN_BUS)], n=249)
    self.assertEqual((r.stop_sign, r.code), (True, 0x71))          # 2.48 s old
    self.run_updates(r, t, n=2)
    self.assertEqual((r.stop_sign, r.code), (False, 0))            # 2.5 s: stale

  def test_other_codes_buses_lengths(self):
    for fr in ((SIGN_ADDR, frame(0x72), SIGN_BUS), (SIGN_ADDR, frame(0x00), SIGN_BUS), (SIGN_ADDR, frame(0x71), 0),
               (SIGN_ADDR, frame(0x71), 130), (SIGN_ADDR + 1, frame(0x71), SIGN_BUS), (SIGN_ADDR, frame(0x71, 7), SIGN_BUS),
               (SIGN_ADDR, b"", SIGN_BUS)):
      r = RoadSign()
      self.run_updates(r, 1000, [fr])
      self.assertFalse(r.stop_sign, fr)
    r = RoadSign()
    self.run_updates(r, 1000, [(SIGN_ADDR, frame(0x72), SIGN_BUS)])
    self.assertEqual(r.code, 0x72)                                  # logged, but no stop sign

  def test_latest_frame_wins_and_a_malformed_one_fails_closed(self):
    r = RoadSign()
    self.run_updates(r, 1000, [(SIGN_ADDR, frame(0x00), SIGN_BUS), (SIGN_ADDR, frame(0x71), SIGN_BUS)])
    self.assertTrue(r.stop_sign)
    self.run_updates(r, 1010, [(SIGN_ADDR, frame(0x71), SIGN_BUS), (SIGN_ADDR, frame(0x00), SIGN_BUS)])
    self.assertFalse(r.stop_sign)
    self.run_updates(r, 1020, [(SIGN_ADDR, frame(0x71), SIGN_BUS)])
    self.run_updates(r, 1030, [(SIGN_ADDR, frame(0x71, 4), SIGN_BUS)])
    self.assertFalse(r.stop_sign)

  def test_a_clock_that_stands_still_goes_stale_and_garbage_never_raises(self):
    r = RoadSign()
    r.feed_frames([(0, [(SIGN_ADDR, frame(0x71), SIGN_BUS)])])
    for _ in range(STALE_UPDATES - 1):
      r.update()
    self.assertTrue(r.stop_sign)
    r.update()
    self.assertFalse(r.stop_sign)
    for junk in (None, [None], [(1, None)], [(1, [(1, 2)])], "x"):
      r.feed_frames(junk)
      r.update()
      self.assertFalse(r.stop_sign)

  def test_wiring(self):
    from opendbc.car.toyota.interface import CarInterface
    self.assertEqual((CarStateSP().stopSignCam, CarStateSP().roadSignCode), (False, 0))
    for car, expect in ((CAR.TOYOTA_HIGHLANDER_TSS2, True), (CAR.TOYOTA_RAV4_TSS2, False)):
      CP = CarInterface.get_non_essential_params(car)
      CP_SP = CarInterface.get_non_essential_params_sp(CP, car)
      ci = CarInterface(CP, CP_SP)
      self.assertEqual(ci.CS.road_sign is not None, expect, car)
      for k in range(3):
        cs, cs_sp = ci.update([((1000 + 10 * k) * MS, [(SIGN_ADDR, frame(0x71), SIGN_BUS)] if k == 0 else [])])
      self.assertEqual((cs_sp.stopSignCam, cs_sp.roadSignCode), ((True, 0x71) if expect else (False, 0)), car)


if __name__ == "__main__":
  unittest.main()
