"""HL-FEAT(torque-cap): the car-start latch of ToyotaSteerTorqueMax, its safetyParam bits, the shared decode, and the shared
opposing-driver ease (opendbc/sunnypilot/car/toyota/torque_cap.py).

The latch writes code = (L - 1500) / 50 into CarParamsSP.safetyParam bits 7-12, only on the torque-steered Highlander TSS2
without SecOC, and only for a value on the 1550..3800 grid of 50. Everything else sets nothing: 1500, today's limit.
"""
import unittest

import numpy as np

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_torque_cap, setup_interfaces
from opendbc.sunnypilot.car.toyota.torque_cap import (EASE_OFF_FRAMES, EASE_OFF_TORQUE, EASE_ON_FRAMES, EASE_ON_TORQUE,
                                                      TORQUE_CAP_BASE, TORQUE_CAP_CODE_MAX, TORQUE_CAP_MASK, TORQUE_CAP_MAX,
                                                      TORQUE_CAP_SHIFT, TORQUE_CAP_STEP, OpposingEase, torque_cap_code,
                                                      torque_cap_from_safety_param, torque_cap_supported)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
KEY = "ToyotaSteerTorqueMax"
FINGERPRINT = {i: {} for i in range(7)}
BRAKE_HOLD_ON = {"ToyotaStandstillBrakeHold": True, "DisengageOnAccelerator": False}
BRAKE_HOLD_BITS = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES  # 0x6000 on the car
INT16_MAX = 0x7FFF  # CarParamsSP.safetyParam is Int16 in custom.capnp: 0x8000 raises in pycapnp at car start
GRID = range(TORQUE_CAP_BASE + TORQUE_CAP_STEP, TORQUE_CAP_MAX + 1, TORQUE_CAP_STEP)  # 1550..3800


def build_interface(car=HIGHLANDER, params=None):
  """A real CarInterface as card builds it at car start (the brake-hold tests' pattern), hybrid like the owner's car."""
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if CP.brand == "toyota":
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if params is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  return CarInterface(CP, CP_SP)


def latch_code(CP, value) -> int:
  """The torque-cap code the latch writes for one stored value into a fresh CarParamsSP."""
  CP_SP = structs.CarParamsSP()
  _initialize_toyota_torque_cap(CP, CP_SP, {KEY: value})
  assert CP_SP.safetyParam & ~TORQUE_CAP_MASK == 0, "the latch touched a bit outside 7-12"
  assert CP_SP.flags == 0, "the latch touched CarParamsSP.flags"
  return CP_SP.safetyParam >> TORQUE_CAP_SHIFT


class TestTorqueCapLatch(unittest.TestCase):
  def setUp(self):
    self.CP = build_interface().CP
    self.assertTrue(torque_cap_supported(self.CP))

  def test_grid_values_map_to_codes(self):
    for value in GRID:
      code = (value - TORQUE_CAP_BASE) // TORQUE_CAP_STEP
      self.assertEqual(code, latch_code(self.CP, value), value)
      self.assertEqual(code, latch_code(self.CP, str(value)), value)  # the same value stored as text
    self.assertEqual(12, latch_code(self.CP, 2100))  # the first road value: 0x600
    self.assertEqual(TORQUE_CAP_CODE_MAX, latch_code(self.CP, TORQUE_CAP_MAX))  # 46

  def test_1500_sets_nothing(self):
    for value in (1500, "1500", b"1500"):
      self.assertEqual(0, latch_code(self.CP, value), repr(value))

  def test_off_grid_and_invalid_values_set_nothing(self):
    for value in (1525, 1499, 3850, "x", True, False, None, 0, -2100, 1450, 2101, 2125, 3801, 3825, 2100.0, "2100.0", "-2100", "",
                  "0x834", b"x"):
      self.assertEqual(0, latch_code(self.CP, value), repr(value))
    # text that str.isdigit() calls digits but that is not ASCII: a superscript two and a circled one make int() raise, and a
    # full-width 2100 stays at 1500 as its UTF-8 bytes do
    for value in ("\u00b2", "\u2460", "\uff12\uff11\uff10\uff10", "\uff12\uff11\uff10\uff10".encode(), "\u00b2".encode()):
      self.assertEqual(0, latch_code(self.CP, value), repr(value))
      self.assertEqual(0, torque_cap_code(value), repr(value))

  def test_missing_sets_nothing(self):
    CP_SP = structs.CarParamsSP()
    _initialize_toyota_torque_cap(self.CP, CP_SP, {})
    self.assertEqual(0, CP_SP.safetyParam)
    self.assertEqual(0, build_interface(params={}).CP_SP.safetyParam & TORQUE_CAP_MASK)

  def test_car_start_end_to_end(self):
    # through setup_interfaces and the real CarInterface: the car controller decodes the same limit
    for value, param in ((1550, 0x80), (2100, 0x600), (3800, 0x1700)):
      CI = build_interface(params={KEY: value})
      self.assertEqual(param, CI.CP_SP.safetyParam, value)
      self.assertEqual(value, torque_cap_from_safety_param(CI.CP_SP.safetyParam))
      self.assertEqual(value, CI.CC.torque_cap)
    for value in (1500, 1525, "x"):
      CI = build_interface(params={KEY: value})
      self.assertEqual(0, CI.CP_SP.safetyParam, value)
      self.assertEqual(TORQUE_CAP_BASE, CI.CC.torque_cap)

  def test_other_platforms_set_nothing(self):
    for car in ("TOYOTA_HIGHLANDER", "TOYOTA_RAV4_TSS2", "TOYOTA_COROLLA_TSS2", "TOYOTA_CAMRY_TSS2", "LEXUS_RX_TSS2", "LEXUS_NX_TSS2",
                "TOYOTA_SIENNA", "TOYOTA_RAV4_TSS2_2023", "TOYOTA_RAV4_PRIME", "TOYOTA_SIENNA_4TH_GEN", "HONDA_CIVIC", "HYUNDAI_SONATA"):
      for value in (2100, 3800):
        CI = build_interface(car, params={KEY: value})
        self.assertFalse(torque_cap_supported(CI.CP), car)
        self.assertEqual(0, CI.CP_SP.safetyParam & TORQUE_CAP_MASK, car)
        if CI.CP.brand == "toyota":
          self.assertEqual(TORQUE_CAP_BASE, CI.CC.torque_cap, car)
          self.assertIs(CI.CC.params, CI.CC.steer_limits, car)

  def test_lta_sets_nothing(self):
    # angle steering (LTA) on the Highlander itself, by the steer type, the panda's LTA bit, or both
    for steer_type, lta_bit in ((structs.CarParams.SteerControlType.angle, True), (structs.CarParams.SteerControlType.angle, False),
                                (structs.CarParams.SteerControlType.torque, True)):
      CP = build_interface().CP
      CP.steerControlType = steer_type
      if lta_bit:
        CP.safetyConfigs[0].safetyParam |= ToyotaSafetyFlags.LTA.value
      self.assertFalse(torque_cap_supported(CP))
      self.assertEqual(0, latch_code(CP, 2100))
    # an angle-steered platform at car start
    CI = build_interface("TOYOTA_RAV4_TSS2_2023", params={KEY: 2100})
    self.assertTrue(CI.CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
    self.assertEqual(0, CI.CP_SP.safetyParam & TORQUE_CAP_MASK)

  def test_secoc_sets_nothing(self):
    CP = build_interface().CP
    CP.flags |= ToyotaFlags.SECOC.value
    self.assertFalse(torque_cap_supported(CP))
    self.assertEqual(0, latch_code(CP, 2100))
    CI = build_interface("TOYOTA_RAV4_PRIME", params={KEY: 2100})
    self.assertTrue(CI.CP.flags & ToyotaFlags.SECOC)
    self.assertEqual(0, CI.CP_SP.safetyParam & TORQUE_CAP_MASK)

  def test_not_tss2_sets_nothing(self):
    CP = build_interface().CP
    CP.flags &= ~ToyotaFlags.TSS2.value
    self.assertFalse(torque_cap_supported(CP))
    self.assertEqual(0, latch_code(CP, 2100))

  def test_brake_hold_bits_stay(self):
    # the car runs brake hold (0x6000): the torque cap adds its code and changes nothing else
    hold = build_interface(params=BRAKE_HOLD_ON).CP_SP
    self.assertEqual(BRAKE_HOLD_BITS, hold.safetyParam)
    for value, expected in ((1500, 0x6000), (1525, 0x6000), (2100, 0x6600), (3800, 0x7700)):
      CP_SP = build_interface(params={**BRAKE_HOLD_ON, KEY: value}).CP_SP
      self.assertEqual(expected, CP_SP.safetyParam, value)
      self.assertEqual(hold.flags, CP_SP.flags, value)
      self.assertTrue(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD and CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
    # and without brake hold the same code lands alone
    self.assertEqual(0x600, build_interface(params={KEY: 2100}).CP_SP.safetyParam)

  def test_latch_only_sets_bits(self):
    # every other SP bit, set before the latch, survives it
    others = 0
    for name, bit in vars(ToyotaSafetyFlagsSP).items():
      if not name.startswith("_"):
        others |= bit
    CP_SP = structs.CarParamsSP(safetyParam=others)
    _initialize_toyota_torque_cap(self.CP, CP_SP, {KEY: 3800})
    self.assertEqual(others | (TORQUE_CAP_CODE_MAX << TORQUE_CAP_SHIFT), CP_SP.safetyParam)


class TestTorqueCapBits(unittest.TestCase):
  def test_bits_7_to_12(self):
    self.assertEqual(7, TORQUE_CAP_SHIFT)
    self.assertEqual(0x1F80, TORQUE_CAP_MASK)
    self.assertEqual(46, TORQUE_CAP_CODE_MAX)
    self.assertEqual(TORQUE_CAP_MAX, TORQUE_CAP_BASE + TORQUE_CAP_CODE_MAX * TORQUE_CAP_STEP)
    self.assertEqual(TORQUE_CAP_MASK, 63 << TORQUE_CAP_SHIFT)  # 6 bits: codes 47-63 exist and mean 1500

  def test_no_overlap_with_sp_flags(self):
    members = {name: bit for name, bit in vars(ToyotaSafetyFlagsSP).items() if not name.startswith("_")}
    self.assertIn("STANDSTILL_BRAKE_HOLD", members)
    for name, bit in members.items():
      self.assertEqual(0, bit & TORQUE_CAP_MASK, name)
    for bit in (1, 2, 4):  # upstream sunnypilot's UNSUPPORTED_DSU, GAS_INTERCEPTOR, ENHANCED_BSM
      self.assertEqual(0, bit & TORQUE_CAP_MASK, bit)

  def test_mask_stays_out_of_the_single_bit_class(self):
    # test_toyota_brake_hold.py requires every ToyotaSafetyFlagsSP member to be a single bit: the 6-bit field lives outside it
    for name, bit in vars(ToyotaSafetyFlagsSP).items():
      if not name.startswith("_") and bit:
        self.assertEqual(0, bit & (bit - 1), name)
        self.assertNotEqual(TORQUE_CAP_MASK, bit, name)

  def test_fits_int16(self):
    self.assertEqual(0x7F80, TORQUE_CAP_MASK | BRAKE_HOLD_BITS)
    self.assertLessEqual(TORQUE_CAP_MASK | BRAKE_HOLD_BITS, INT16_MAX)
    everything = TORQUE_CAP_MASK
    for name, bit in vars(ToyotaSafetyFlagsSP).items():
      if not name.startswith("_"):
        everything |= bit
    self.assertLessEqual(everything, INT16_MAX)
    self.assertEqual(0x7700, BRAKE_HOLD_BITS | (TORQUE_CAP_CODE_MAX << TORQUE_CAP_SHIFT))  # 3800 with brake hold, the car's highest


class TestTorqueCapDecode(unittest.TestCase):
  def test_codes_0_to_63(self):
    for code in range(64):
      expected = TORQUE_CAP_BASE + code * TORQUE_CAP_STEP if 1 <= code <= TORQUE_CAP_CODE_MAX else TORQUE_CAP_BASE
      self.assertEqual(expected, torque_cap_from_safety_param(code << TORQUE_CAP_SHIFT), code)
      # the other SP bits never change the decode
      self.assertEqual(expected, torque_cap_from_safety_param((code << TORQUE_CAP_SHIFT) | BRAKE_HOLD_BITS | 0x7), code)

  def test_round_trip(self):
    for value in GRID:
      self.assertEqual(value, torque_cap_from_safety_param(torque_cap_code(value) << TORQUE_CAP_SHIFT))
    self.assertEqual(TORQUE_CAP_BASE, torque_cap_from_safety_param(0))
    self.assertEqual(TORQUE_CAP_BASE, torque_cap_from_safety_param(BRAKE_HOLD_BITS))  # r85's car: 1500


class TestOpposingEase(unittest.TestCase):
  """carState.steeringTorque is positive for a push to the left (the sign of actuators.torque). A push to the right
  (negative) is against the LEFT side, a push to the left against the RIGHT side."""

  def setUp(self):
    self.ease = OpposingEase()

  def run_frames(self, torques):
    return [self.ease.update(t) for t in torques]

  def test_three_frames_in(self):
    self.assertEqual(3, EASE_ON_FRAMES)
    self.assertEqual(100, EASE_ON_TORQUE)
    out = self.run_frames([-(EASE_ON_TORQUE + 1)] * 3)
    self.assertEqual([(False, False), (False, False), (True, False)], out)  # a push to the right lowers the left side
    ease = OpposingEase()
    out = [ease.update(EASE_ON_TORQUE + 1) for _ in range(3)]
    self.assertEqual([(False, False), (False, False), (False, True)], out)  # a push to the left lowers the right side

  def test_exactly_100_never_eases(self):
    self.assertFalse(any(any(f) for f in self.run_frames([-EASE_ON_TORQUE] * 500 + [EASE_ON_TORQUE] * 500)))

  def test_a_dip_restarts_the_count(self):
    out = self.run_frames([-150, -150, -99, -150, -150])
    self.assertFalse(any(left for left, _ in out))
    self.assertEqual((True, False), self.ease.update(-150))

  def test_one_second_out(self):
    self.assertEqual(100, EASE_OFF_FRAMES)
    self.assertEqual(50, EASE_OFF_TORQUE)
    self.run_frames([-150] * 10)
    self.assertTrue(self.ease.left_eased)
    out = self.run_frames([-(EASE_OFF_TORQUE - 1)] * (EASE_OFF_FRAMES - 1))
    self.assertTrue(all(left for left, _ in out), "still eased for 0.99 s under 50")
    self.assertEqual((False, False), self.ease.update(0))  # the 100th frame under 50: the side comes back

  def test_50_against_holds_the_ease(self):
    self.run_frames([-150] * 10)
    self.run_frames([-30] * 90 + [-EASE_OFF_TORQUE] + [-30] * 99)  # one frame at 50 restarts the second
    self.assertTrue(self.ease.left_eased)
    self.assertEqual((False, False), self.ease.update(-30))

  def test_never_lowers_the_side_a_helping_push_is_on(self):
    # a push to the left helps a left command: it may lower only the right side, never the left one, however hard or long
    out = self.run_frames([300] * 1000 + [EASE_ON_TORQUE + 1] * 1000)
    self.assertFalse(any(left for left, _ in out))
    self.assertTrue(all(right for _, right in out[2:]))
    ease = OpposingEase()
    out = [ease.update(-t) for t in [300] * 1000 + [EASE_ON_TORQUE + 1] * 1000]
    self.assertFalse(any(right for _, right in out))
    self.assertTrue(all(left for left, _ in out[2:]))

  def test_no_flicker_with_a_hand_at_90_110(self):
    rng = np.random.default_rng(86)
    hand = rng.uniform(90, 110, 3000)
    out = self.run_frames(-hand)
    lefts = [left for left, _ in out]
    self.assertTrue(lefts[-1], "a hand that keeps crossing 100 eases the side once")
    first = lefts.index(True)
    self.assertTrue(all(lefts[first:]), "and it never comes back while the hand stays at 90-110")
    self.assertFalse(any(right for _, right in out))
    # a hand that never stays above 100 for 3 frames in a row never eases, however long
    ease = OpposingEase()
    pattern = [-101, -101, -99, -95, -110, -105, -90]
    self.assertFalse(any(ease.update(t)[0] for t in pattern * 500))

  def test_both_sides_can_be_eased(self):
    self.run_frames([-150] * 5 + [150] * 5)  # a push right, then left within the second
    self.assertEqual((True, True), (self.ease.left_eased, self.ease.right_eased))
    self.assertEqual((TORQUE_CAP_BASE, TORQUE_CAP_BASE), self.ease.ceilings(2100))

  def test_ceilings(self):
    self.assertEqual((2100, 2100), self.ease.ceilings(2100))
    self.run_frames([-150] * 3)
    self.assertEqual((TORQUE_CAP_BASE, 3800), self.ease.ceilings(3800))
    self.run_frames([0] * EASE_OFF_FRAMES + [150] * 3)
    self.assertEqual((2100, TORQUE_CAP_BASE), self.ease.ceilings(2100))


if __name__ == "__main__":
  unittest.main()
