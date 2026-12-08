"""HL-FEAT(brake-hold): car-start gating, the flag bits, and the car controller's cancel suppression.

The car controller keeps back the CANCEL_REQ (and so TWO_BEEPS) only while armed, i.e. after the driver's own brake press
ended openpilot at a standstill with PCM cruise on, and only while the PCM holds in state 7, plus BRAKE_HOLD_GRACE_FRAMES
after an exit that met the hand-back rule. Everything else keeps today's cancel.
"""
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import BRAKE_CLEAR_MIN_FRAMES, BRAKE_HOLD_GRACE_FRAMES, CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_brake_hold, setup_interfaces
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

ACC_CONTROL_ADDR = 0x343  # CANCEL_REQ = data[3] & 0x01
LKAS_HUD_ADDR = 0x412     # TWO_BEEPS = data[1] bit 4
GearShifter = structs.CarState.GearShifter
FINGERPRINT = {i: {} for i in range(7)}
HOLD_FLAGS = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES


def build_interface(car="TOYOTA_HIGHLANDER_TSS2", flags_sp=0, hybrid=True, params=None):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if params is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  CP_SP.flags |= int(flags_sp)
  return CarInterface(CP, CP_SP)


class TestBrakeHoldFlags(unittest.TestCase):
  def test_safety_flag_bits(self):
    # CarParamsSP.safetyParam is Int16: 0x8000 raises in pycapnp at car start. Bits distinct, single, and clear of the
    # existing ones
    bits = [v for k, v in vars(ToyotaSafetyFlagsSP).items() if not k.startswith("_") and v]
    self.assertEqual(len(bits), len(set(bits)))
    for b in bits:
      self.assertTrue(0 < b < 0x8000 and b & (b - 1) == 0, hex(b))
    self.assertEqual(0x4000, ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD)
    self.assertEqual(0x2000, ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES)

  def test_flags_sp_bits(self):
    self.assertEqual(2 ** 20, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD.value)
    self.assertEqual(2 ** 21, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value)
    self.assertLess(ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value, 2 ** 32)  # CarParamsSP.flags is UInt32


class TestBrakeHoldCarStart(unittest.TestCase):
  ON = {"ToyotaStandstillBrakeHold": True, "DisengageOnAccelerator": False}

  def _flags(self, car="TOYOTA_HIGHLANDER_TSS2", hybrid=True, **params):
    CI = build_interface(car, hybrid=hybrid, params={**self.ON, **params})
    return (bool(CI.CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD), bool(CI.CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES),
            CI.CP_SP.safetyParam & (ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES))

  def test_highlander_hybrid(self):
    self.assertEqual((True, True, 0x6000), self._flags())

  def test_param_off(self):
    self.assertEqual((False, False, 0), self._flags(ToyotaStandstillBrakeHold=False))
    self.assertEqual((False, False, 0), self._flags(ToyotaStandstillBrakeHold=0))

  def test_disengage_on_accelerator(self):
    self.assertEqual((False, False, 0), self._flags(DisengageOnAccelerator=True))

  def test_stock_longitudinal(self):
    self.assertEqual((False, False, 0), self._flags(ToyotaEnforceStockLongitudinal=True))

  def test_not_hybrid(self):
    self.assertEqual((False, False, 0), self._flags(hybrid=False))

  def test_not_tss2(self):
    self.assertEqual((False, False, 0), self._flags("TOYOTA_COROLLA"))

  def test_alt_brake_never(self):
    # the Python twin reads BRAKE_MODULE at 0x226: an ALT_BRAKE (0x224) car is never flagged (none of them is TSS2 today)
    CI = build_interface()
    CI.CP.safetyConfigs[0].safetyParam |= ToyotaSafetyFlags.ALT_BRAKE.value
    CP_SP = structs.CarParamsSP()
    _initialize_toyota_brake_hold(CI.CP, CP_SP, self.ON)
    self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_res_path_needs_the_plain_rx_set(self):
    # angle-control (LTA) TSS2: accelerator path only
    CI = build_interface("TOYOTA_RAV4_TSS2_2023", params=self.ON)
    if CI.CP.flags & ToyotaFlags.SECOC or not CI.CP.openpilotLongitudinalControl:
      self.skipTest("platform not usable for this check")
    self.assertTrue(CI.CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
    self.assertTrue(CI.CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD)
    self.assertFalse(CI.CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES)


class TestBrakeHoldCancel(unittest.TestCase):
  def setUp(self):
    self.CI = build_interface(flags_sp=HOLD_FLAGS)
    self.assertTrue(self.CI.CC.brake_hold)
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.CI.update([])
    out = self.CI.CS.out
    out.gearShifter = GearShifter.drive
    out.standstill = True
    out.cruiseState.enabled = True
    self.CI.CS.pcm_acc_status = 8
    self.enabled = True

  def _step(self, pcm=None, brake=None, grant=False, enabled=None, **out):
    if pcm is not None:
      self.CI.CS.pcm_acc_status = pcm
    if brake is not None:
      self.CI.CS.out.brakePressed = brake
    if enabled is not None:
      self.enabled = enabled
    for k, v in out.items():
      setattr(self.CI.CS.out, k, v)
    self.CI.CS.brake_hold_grant = grant
    CC = structs.CarControl()
    CC.enabled = self.enabled
    # controlsd asks for the cancel whenever PCM cruise is on and openpilot is not
    CC.cruiseControl.cancel = self.CI.CS.out.cruiseState.enabled and not self.enabled
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += 10_000_000
    cancel = any(a == ACC_CONTROL_ADDR and d[3] & 0x01 for a, d, _ in msgs)
    beeps = any(a == LKAS_HUD_ADDR and d[1] & 0x10 for a, d, _ in msgs)
    return cancel or beeps

  def _run(self, n, **kw):
    return [self._step(**kw) for _ in range(n)]

  def _brake_into_hold(self):
    """openpilot holds the stop (PCM 8), the driver brakes: openpilot off one frame later, PCM 8 -> 11 -> 7."""
    self._run(5)
    self._step(brake=True)          # the brake edge, CC still enabled from the previous frame
    self._step(enabled=False)       # selfdrived disengaged
    self._run(3, pcm=11)
    self._run(50, pcm=7)
    self._run(1, brake=False)

  def test_no_cancel_during_long_hold(self):
    self._brake_into_hold()
    self.assertFalse(any(self._run(6000, pcm=7)), "no CANCEL_REQ or beeps for 60 s of hold")

  def test_grace_then_fallback(self):
    self._brake_into_hold()
    self._run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7)
    self.assertFalse(any(self._run(1, pcm=11, gasPressed=True, grant=True)))
    fired = self._run(200, pcm=8)  # openpilot never comes back
    first = fired.index(True)
    self.assertGreaterEqual(first, BRAKE_HOLD_GRACE_FRAMES - 1 + CRUISE_CANCEL_DELAY_FRAMES)
    self.assertLessEqual(first, BRAKE_HOLD_GRACE_FRAMES + CRUISE_CANCEL_DELAY_FRAMES + 3)

  def test_hand_back_never_cancels(self):
    self._brake_into_hold()
    self._run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7)
    fired = self._run(1, pcm=11, grant=True) + self._run(30, pcm=8) + self._run(500, pcm=8, enabled=True)
    self.assertFalse(any(fired))

  def test_exit_without_grant_cancels_as_today(self):
    self._brake_into_hold()
    self._run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7)
    fired = self._run(100, pcm=8)  # left the hold, rule not met (e.g. no grant on this panda)
    first = fired.index(True)
    self.assertGreaterEqual(first, CRUISE_CANCEL_DELAY_FRAMES)
    self.assertLessEqual(first, CRUISE_CANCEL_DELAY_FRAMES + 3)

  def test_not_armed_without_a_brake_disengagement(self):
    # openpilot ended some other way during a hold (fault, door): today's cancel, no suppression
    self._run(5)
    self._step(enabled=False, pcm=7)
    fired = self._run(BRAKE_CLEAR_MIN_FRAMES + 50, pcm=7)
    self.assertTrue(any(fired))

  def test_not_armed_when_moving(self):
    self._run(5, standstill=False)
    self._step(brake=True)
    self._step(enabled=False)
    self._run(5, brake=False, pcm=8)
    self.CI.CS.out.standstill = True
    self.assertTrue(any(self._run(BRAKE_CLEAR_MIN_FRAMES + 50, pcm=7)))

  def test_disarms(self):
    cases = {"door": ("doorOpen", True, False), "belt": ("seatbeltUnlatched", True, False),
             "park brake": ("parkingBrake", True, False), "gear": ("gearShifter", GearShifter.park, GearShifter.drive)}
    for name, (field, bad, good) in cases.items():
      with self.subTest(name=name):
        self.setUp()
        self._brake_into_hold()
        self._step(pcm=7, **{field: bad})
        self.assertFalse(self.CI.CC.brake_hold_armed)
        fired = self._run(BRAKE_CLEAR_MIN_FRAMES + 50, pcm=7, **{field: good})
        self.assertTrue(any(fired), "today's cancel once disarmed")

  def test_reengaged_some_other_way_disarms(self):
    self._brake_into_hold()
    self._run(5, pcm=7, enabled=True)  # SET with the brake: openpilot back on without the hand-back
    self.assertFalse(self.CI.CC.brake_hold_armed)

  def test_no_hold_entry_disarms(self):
    self._run(5)
    self._step(brake=True)
    self._step(enabled=False)
    self._run(150, brake=False, pcm=8)  # the PCM never entered 7
    self.assertFalse(self.CI.CC.brake_hold_armed)

  def test_cruise_off_disarms(self):
    self._brake_into_hold()
    self._step(pcm=0, cruiseState=structs.CarState.CruiseState(enabled=False))
    self.assertFalse(self.CI.CC.brake_hold_armed)


class TestBrakeHoldFlagOffIdentical(unittest.TestCase):
  """With the flag off, and with it on but never armed, the bytes on the wire are those of today's car controller."""

  def _trace(self, flags_sp, arm: bool):
    t = TestBrakeHoldCancel()
    t.CI = build_interface(flags_sp=flags_sp)
    t.CC_SP = structs.CarControlSP()
    t.now = 0
    t.CI.update([])
    t.CI.CS.out.gearShifter = GearShifter.drive
    t.CI.CS.out.standstill = True
    t.CI.CS.out.cruiseState.enabled = True
    t.CI.CS.pcm_acc_status = 8
    t.enabled = True
    msgs = []
    orig_apply = t.CI.apply

    def apply(CC, CC_SP, now):
      out = orig_apply(CC, CC_SP, now)
      msgs.append(sorted((a, bytes(d), b) for a, d, b in out[1]))
      return out
    t.CI.apply = apply
    if arm:
      t._brake_into_hold()
    else:
      t._run(5)
      t._step(enabled=False, pcm=7)
      t._run(60, pcm=7, brake=True)
      t._run(10, pcm=7, brake=False)
    t._run(400, pcm=7)
    t._run(200, pcm=8, gasPressed=True)
    return msgs

  def test_flag_off_matches_unarmed(self):
    self.assertEqual(self._trace(0, arm=False), self._trace(HOLD_FLAGS, arm=False))

  def test_flag_off_brake_into_hold_cancels_as_today(self):
    # same driver actions as the armed case: with the flag off the cancel and beeps go out ~1.7 s after the release
    trace = self._trace(0, arm=True)
    cancel_frames = [i for i, m in enumerate(trace) if any(a == ACC_CONTROL_ADDR and d[3] & 1 for a, d, _ in m)]
    self.assertTrue(cancel_frames)


if __name__ == "__main__":
  unittest.main()
