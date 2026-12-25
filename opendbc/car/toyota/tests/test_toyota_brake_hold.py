"""HL-FEAT(brake-hold): car-start gating, the flag bits, and the car controller's cancel suppression.

The car controller keeps back the CANCEL_REQ (and so TWO_BEEPS) only while armed, i.e. after the driver's own brake press
ended openpilot at a standstill with PCM cruise on, and only while the PCM holds in state 7, plus BRAKE_HOLD_GRACE_FRAMES
after an exit that met the hand-back rule (its grant up to BRAKE_HOLD_GRANT_WAIT_FRAMES late), and in every case only
while selfdrived's CarControlSP.brakeHoldReady is set. Everything else keeps today's cancel.
"""
import math
import unittest
from typing import NamedTuple

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import BRAKE_CLEAR_MIN_FRAMES, BRAKE_HOLD_GRACE_FRAMES, CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_brake_hold, setup_interfaces
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES, RES_PCM_FRAMES, plain_torque_rx_set, res_hand_back_supported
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

  def test_grant_wait_covers_the_pending_window(self):
    # the panda's latest RES grant: RES_PCM_FRAMES PCM_CRUISE frames (<= 33 ms each) after the exit, in 10 ms updates
    self.assertGreaterEqual(BRAKE_HOLD_GRANT_WAIT_FRAMES, math.ceil(RES_PCM_FRAMES * 33 / 10) + 1)
    # and the wait never delays today's cancel, which counts from the exit
    self.assertLessEqual(BRAKE_HOLD_GRANT_WAIT_FRAMES, CRUISE_CANCEL_DELAY_FRAMES)

  def test_flags_sp_bits(self):
    self.assertEqual(2 ** 20, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD.value)
    self.assertEqual(2 ** 21, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value)
    self.assertLess(ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value, 2 ** 32)  # CarParamsSP.flags is UInt32
    self.assertNotIn(2 ** 22, [m.value for m in ToyotaFlagsSP])  # retired in r83, never reuse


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
    self.assertFalse(res_hand_back_supported(CI.CP))

  def test_res_hand_back_supported(self):
    # the helper openpilot's hold cue reads (on the capnp CarParams there) says what the car start decided
    CI = build_interface(params=self.ON)
    self.assertTrue(res_hand_back_supported(CI.CP))
    self.assertTrue(plain_torque_rx_set(CI.CP))
    # HL-FEAT(angle-steer): on the Highlander the LTA bit only ever comes from the ToyotaAngleSteering switch, and that
    # mode's RX set carries the 0x361 check too (every other LTA car: test_res_path_needs_the_plain_rx_set)
    CI.CP.safetyConfigs[0].safetyParam = 73 | ToyotaSafetyFlags.LTA.value
    self.assertTrue(res_hand_back_supported(CI.CP))
    self.assertFalse(plain_torque_rx_set(CI.CP))
    for flags in (ToyotaSafetyFlags.ALT_BRAKE.value, ToyotaSafetyFlags.LTA.value | ToyotaSafetyFlags.ALT_BRAKE.value):
      CI.CP.safetyConfigs[0].safetyParam = 73 | flags
      self.assertFalse(res_hand_back_supported(CI.CP))
      self.assertFalse(plain_torque_rx_set(CI.CP))
    CI.CP.safetyConfigs[0].safetyParam = 73
    CI.CP.flags |= ToyotaFlags.UNSUPPORTED_DSU.value
    self.assertFalse(res_hand_back_supported(CI.CP))
    self.assertFalse(plain_torque_rx_set(CI.CP))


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
    self.ready = True  # selfdrived's hand-back agrees unless a test says otherwise

  def _step(self, pcm=None, brake=None, grant=False, enabled=None, ready=None, **out):
    if pcm is not None:
      self.CI.CS.pcm_acc_status = pcm
    if brake is not None:
      self.CI.CS.out.brakePressed = brake
    if enabled is not None:
      self.enabled = enabled
    if ready is not None:
      self.ready = ready
    self.CC_SP.brakeHoldReady = self.ready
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
    # the first CANCEL_REQ on the same frame as today's: the debounce counts from the exit (r73: from the cancel request)
    self.assertEqual(CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))
    self.assertFalse(self.CI.CC.brake_hold_armed)

  # *** REVIEW FIXES item 1: the late grant (RES pending path) ***

  def _sit_in_hold(self):
    self._brake_into_hold()
    self._run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7)  # the driver sits in the hold, foot off the brake for > 1.5 s

  def test_late_grant_no_cancel_before_openpilot_is_back(self):
    # the grant lands on a 0x361 sample after the exit frame (3 of 4 logged RES exits: 1-2 updates late), at most
    # BRAKE_HOLD_GRANT_WAIT_FRAMES late; openpilot is back ~0.4 s after it (fresh pandaStates, selfdrived, controlsd)
    for lag in (0, 1, 2, 13, BRAKE_HOLD_GRANT_WAIT_FRAMES):
      with self.subTest(lag=lag):
        self.setUp()
        self._sit_in_hold()
        fired = self._run(lag, pcm=11)
        fired += self._run(1, pcm=11 if lag < 2 else 8, grant=True)
        fired += self._run(40, pcm=8)
        fired += self._run(300, pcm=8, enabled=True)
        self.assertFalse(any(fired), f"CANCEL_REQ or beeps with the grant {lag} updates late")

  def test_grant_after_the_wait_is_ignored(self):
    self._sit_in_hold()
    fired = self._run(BRAKE_HOLD_GRANT_WAIT_FRAMES + 1, pcm=8)
    self.assertFalse(self.CI.CC.brake_hold_armed)
    fired += self._run(1, pcm=8, grant=True) + self._run(50, pcm=8)
    self.assertEqual(CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))

  def test_exit_and_return_to_hold_without_grant(self):
    # 7 -> 11 -> 7 (0 of 25 logged holds): the exit stands, today's cancel counts from it
    self._sit_in_hold()
    fired = self._run(2, pcm=11) + self._run(100, pcm=7)
    self.assertEqual(CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))
    self.assertFalse(self.CI.CC.brake_hold_armed)

  # *** REVIEW FIXES item 2: selfdrived's CarControlSP.brakeHoldReady ***

  def test_ready_drop_mid_hold_cancels_as_today(self):
    # selfdrived stood down during the hold (a one-frame commIssue, DisengageOnAccelerator switched on, ...)
    self._sit_in_hold()
    self.assertFalse(any(self._run(500, pcm=7)))
    fired = self._run(100, pcm=7, ready=False)
    self.assertEqual(CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))

  def test_no_entry_at_the_grant_has_no_grace(self):
    # selfdrived drops ready on seeing the grant with a NO_ENTRY present; the car controller sees that ~3 frames late
    self._sit_in_hold()
    fired = self._run(1, pcm=11, grant=True) + self._run(3, pcm=8) + self._run(100, pcm=8, ready=False)
    self.assertEqual(1 + 3 + CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))

  def test_ready_drop_ends_the_grace(self):
    self._sit_in_hold()
    fired = self._run(1, pcm=11, grant=True) + self._run(30, pcm=8) + self._run(1, pcm=8, ready=False)
    fired += self._run(100, pcm=8, ready=True)  # a ready coming back later does not revive the grace
    self.assertEqual(1 + 30 + CRUISE_CANCEL_DELAY_FRAMES, fired.index(True))

  # *** REVIEW FIXES item 3: a brake re-press during the hold ***

  def test_brake_repress_mid_hold_then_hand_back(self):
    # what the Press Brake prompt asks for; CRUISE_STATE stayed 7 through all 3 logged re-presses
    for path in ("accelerator", "res"):
      with self.subTest(path=path):
        self.setUp()
        self._sit_in_hold()
        fired = self._run(100, pcm=7, brake=True) + self._run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False)
        self.assertTrue(self.CI.CC.brake_hold_armed)
        if path == "accelerator":
          fired += self._run(1, pcm=11, gasPressed=True, grant=True)
        else:
          fired += self._run(2, pcm=11) + self._run(1, pcm=8, grant=True)
        fired += self._run(40, pcm=8) + self._run(300, pcm=8, enabled=True, gasPressed=False)
        self.assertFalse(any(fired))

  def test_not_armed_without_a_brake_disengagement(self):
    # openpilot ended some other way during a hold (fault, door): today's cancel, no suppression
    self._run(5)
    self._step(enabled=False, pcm=7)
    fired = self._run(BRAKE_CLEAR_MIN_FRAMES + 50, pcm=7)
    self.assertTrue(any(fired))

  def test_brake_press_while_already_off_does_not_arm(self):
    # openpilot ended some other way, then the driver brakes in the hold: not the driver's own disengagement, even with a
    # (hypothetically stale) ready from selfdrived
    self._run(5)
    self._step(enabled=False, pcm=7)
    self._run(20, pcm=7)
    self._step(brake=True)
    self.assertFalse(self.CI.CC.brake_hold_armed)
    self.assertTrue(any(self._run(BRAKE_CLEAR_MIN_FRAMES + 50, pcm=7, brake=False)))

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
    t.ready = False  # as no carControlSP at all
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

  def test_armed_but_never_ready_matches_flag_off(self):
    # no carControlSP, or selfdrived never armed: the car controller's own arming alone changes nothing on the wire
    self.assertEqual(self._trace(0, arm=True), self._trace(HOLD_FLAGS, arm=True))

  def test_flag_off_brake_into_hold_cancels_as_today(self):
    # same driver actions as the armed case: with the flag off the cancel and beeps go out ~1.7 s after the release
    trace = self._trace(0, arm=True)
    cancel_frames = [i for i, m in enumerate(trace) if any(a == ACC_CONTROL_ADDR and d[3] & 1 for a, d, _ in m)]
    self.assertTrue(cancel_frames)


# *** HL-FEAT(brake-hold): ACC_CONTROL fields in the armed, ready hold ***

ACC_FIELDS = ("RELEASE_STANDSTILL", "ALLOW_LONG_PRESS", "ACCEL_CMD", "CANCEL_REQ")
R76_FIELDS = (1, 1, 0, 0)  # ACC_FIELDS as the car controller sends them in the hold since r76


class _Frame(NamedTuple):
  n: int             # the car controller's frame counter on this update: ACC_CONTROL goes out when n % 3 == 0
  pcm: int           # PCM_CRUISE.CRUISE_STATE fed to this update
  brake: bool        # brakePressed fed to this update
  acc: bytes | None  # its ACC_CONTROL payload (None on the two updates in three without one)
  state: tuple       # the car controller's (armed, grace frames, exit frames) after the update


class _HoldRig:
  """One car controller driven through the TestBrakeHoldCancel harness by composition (its _step does every update),
  recording each update's ACC_CONTROL. No test_ methods on purpose: the on-device gate walks class hierarchies, so
  subclassing TestBrakeHoldCancel would re-run its 18 tests."""

  def __init__(self, flags_sp, ready=True):
    t = TestBrakeHoldCancel()
    t.CI = build_interface(flags_sp=flags_sp)
    t.CC_SP = structs.CarControlSP()
    t.now = 0
    t.CI.update([])
    CS = t.CI.CS
    CS.out.gearShifter = GearShifter.drive
    CS.out.standstill = True
    CS.out.cruiseState.enabled = True
    CS.pcm_acc_status = 8
    CS.acc_type = 1             # the camera's ACC_TYPE on the car (no bus-2 ACC_CONTROL is fed here)
    CS.pcm_follow_distance = 4  # = 4 - leadDistanceBars (0 here), or the distance button toggles DISTANCE while PCM cruise is on
    t.enabled = True
    t.ready = ready
    self.t, self.CI, self.frames = t, t.CI, []
    self.acc_msg = t.CI.CC.packer.dbc.name_to_msg["ACC_CONTROL"]  # decoded through the car controller's own DBC
    assert self.acc_msg.address == ACC_CONTROL_ADDR
    apply = t.CI.apply

    def recording_apply(CC, CC_SP, now):
      n, cc = self.CI.CC.frame, self.CI.CC
      ret = apply(CC, CC_SP, now)
      acc = [bytes(d) for a, d, _ in ret[1] if a == ACC_CONTROL_ADDR]
      assert len(acc) <= 1
      self.frames.append(_Frame(n, self.CI.CS.pcm_acc_status, self.CI.CS.out.brakePressed, acc[0] if acc else None,
                                (cc.brake_hold_armed, cc.brake_hold_grace_frames, cc.brake_hold_exit_frames)))
      return ret
    t.CI.apply = recording_apply

  def step(self, **kw) -> _Frame:
    """One 10 ms update with the harness's _step keywords. The car controller never reads 0x361: a RES hand-back is
    represented only by the scripted grant (CS.brake_hold_grant)."""
    self.t._step(**kw)
    return self.frames[-1]

  def run(self, n, **kw) -> list[_Frame]:
    return [self.step(**kw) for _ in range(n)]

  def align(self, **kw) -> list[_Frame]:
    """Updates until the next one sends ACC_CONTROL (frame counter 0 mod 3)."""
    frames = []
    while self.CI.CC.frame % 3 != 0:
      frames.append(self.step(**kw))
    return frames

  def enter_hold(self) -> list[_Frame]:
    """As _brake_into_hold: openpilot holds the stop (PCM 8), the driver brakes, openpilot is off one update later, PCM 8 ->
    11 -> 7. Aligned so the first PCM-7 update, the last one returned, sends ACC_CONTROL. The foot stays down."""
    frames = self.run(5) + [self.step(brake=True), self.step(enabled=False)] + self.run(3, pcm=11) + self.align(pcm=11)
    return frames + [self.step(pcm=7)]

  def signal(self, dat, name):
    sig = self.acc_msg.sigs[name]
    raw = sig.get_raw_value(dat)
    if sig.is_signed and raw >> (sig.size - 1):
      raw -= 1 << sig.size
    return raw * sig.factor + sig.offset

  def fields(self, frame) -> tuple:
    return tuple(self.signal(frame.acc, name) for name in ACC_FIELDS)


class TestBrakeHoldWireFields(unittest.TestCase):
  """HL-FEAT(brake-hold): the car's own setup (HOLD_FLAGS, selfdrived ready, the car controller armed) puts the r76
  ACC_CONTROL fields on the wire on every hold update, foot on or off the brake, and through both hand-backs: RELEASE_STANDSTILL 1,
  ALLOW_LONG_PRESS 1, ACCEL_CMD 0 and no CANCEL_REQ."""

  def _assert_fields(self, rig, frames, what):
    acc = [f for f in frames if f.acc is not None]
    self.assertTrue(acc, f"{what}: no ACC_CONTROL update")
    for f in acc:
      self.assertEqual(R76_FIELDS, rig.fields(f), f"{what}: update {f.n} (PCM {f.pcm}, brake {f.brake})")

  def _assert_armed_ready_hold(self, rig, frames):
    hold = [f for f in frames if f.pcm == 7]
    self.assertTrue(hold)
    self.assertTrue(rig.t.ready)
    self.assertTrue(all(f.state[0] for f in hold), "armed on every hold update")
    self.assertTrue(all(f.state[2] < 0 for f in hold), "no exit inside the hold")
    self._assert_fields(rig, hold, "hold")

  def _hand_back_head(self, rig):
    """The armed hold, foot down then up long enough for the hand-back rule, aligned so the exit update sends ACC_CONTROL."""
    return (rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7) + rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False)
            + rig.align(pcm=7))

  def test_armed_ready_hold_foot_on_off_on_is_r76(self):
    rig = _HoldRig(HOLD_FLAGS)
    frames = rig.enter_hold() + rig.run(150, pcm=7)
    frames += rig.run(BRAKE_CLEAR_MIN_FRAMES + 100, pcm=7, brake=False)
    frames += rig.run(100, pcm=7, brake=True) + rig.run(BRAKE_CLEAR_MIN_FRAMES + 100, pcm=7, brake=False)
    self.assertTrue(rig.CI.CC.brake_hold_armed)
    hold = [f for f in frames if f.pcm == 7 and f.acc is not None]
    self.assertEqual({True, False}, {f.brake for f in hold})  # ACC_CONTROL updates with the foot on and off
    self._assert_armed_ready_hold(rig, frames)
    self._assert_fields(rig, frames, "the whole trace")

  def test_res_exit_is_r76(self):
    # the RES exit as the car controller sees it: PCM 7 -> 11 -> 8 with the grant 2 updates late (RES itself is the grant)
    rig = _HoldRig(HOLD_FLAGS)
    head = self._hand_back_head(rig)
    tail = rig.run(1, pcm=7) + rig.run(2, pcm=11) + rig.run(1, pcm=8, grant=True)
    tail += rig.run(40, pcm=8) + rig.run(300, pcm=8, enabled=True)
    self._assert_armed_ready_hold(rig, head)
    self.assertTrue(any(f.state[1] > 0 for f in tail))  # the grant opened the grace
    self._assert_fields(rig, head + tail, "RES hand-back")

  def test_gas_exit_is_r76(self):
    rig = _HoldRig(HOLD_FLAGS)
    head = self._hand_back_head(rig)
    tail = rig.run(1, pcm=11, gasPressed=True, grant=True) + rig.run(40, pcm=8)
    tail += rig.run(300, pcm=8, enabled=True, gasPressed=False)
    self._assert_armed_ready_hold(rig, head)
    self.assertTrue(any(f.state[1] > 0 for f in tail))  # the grant opened the grace
    self._assert_fields(rig, head + tail, "accelerator hand-back")


if __name__ == "__main__":
  unittest.main()
