"""HL-FEAT(brake-hold): car-start gating, the flag bits, and the car controller's cancel suppression.

The car controller keeps back the CANCEL_REQ (and so TWO_BEEPS) only while armed, i.e. after the driver's own brake press
ended openpilot at a standstill with PCM cruise on, and only while the PCM holds in state 7, plus BRAKE_HOLD_GRACE_FRAMES
after an exit that met the hand-back rule (its grant up to BRAKE_HOLD_GRANT_WAIT_FRAMES late), and in every case only
while selfdrived's CarControlSP.brakeHoldReady is set. Everything else keeps today's cancel.
"""
import math
import unittest
from typing import NamedTuple

from opendbc.can.packer import set_value
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota import toyotacan
from opendbc.car.toyota.carcontroller import BRAKE_CLEAR_MIN_FRAMES, BRAKE_HOLD_GRACE_FRAMES, CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_brake_hold, setup_interfaces
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES, RES_PCM_FRAMES, res_hand_back_supported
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
    for flag in (ToyotaSafetyFlags.LTA, ToyotaSafetyFlags.ALT_BRAKE):
      CI.CP.safetyConfigs[0].safetyParam = 73 | flag.value
      self.assertFalse(res_hand_back_supported(CI.CP))
    CI.CP.safetyConfigs[0].safetyParam = 73
    CI.CP.flags |= ToyotaFlags.UNSUPPORTED_DSU.value
    self.assertFalse(res_hand_back_supported(CI.CP))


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


# *** HL-FEAT(brake-hold-dash) ***

DASH_FLAG = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_DASH
DASH_FLAGS = HOLD_FLAGS | DASH_FLAG
ACC_FIELDS = ("RELEASE_STANDSTILL", "ALLOW_LONG_PRESS", "ACCEL_CMD", "CANCEL_REQ")
R76_FIELDS = (1, 1, 0, 0)   # ACC_FIELDS as today's car controller sends them in the hold
DASH_FIELDS = (0, 3, 0, 0)  # the factory camera's at-a-stop RELEASE_STANDSTILL / ALLOW_LONG_PRESS, accel and cancel untouched


class _Frame(NamedTuple):
  n: int             # the car controller's frame counter on this update: ACC_CONTROL goes out when n % 3 == 0
  pcm: int           # PCM_CRUISE.CRUISE_STATE fed to this update
  brake: bool        # brakePressed fed to this update
  msgs: tuple        # every (address, data, bus) the update sent, sorted
  acc: bytes | None  # its ACC_CONTROL payload (None on the two updates in three without one)
  state: tuple       # the car controller's (armed, grace frames, exit frames) after the update


class _DashRig:
  """One car controller driven through the TestBrakeHoldCancel harness by composition (its _step does every update),
  recording what each update puts on the wire. No test_ methods on purpose: the on-device gate walks class hierarchies,
  so subclassing TestBrakeHoldCancel would re-run its 18 tests."""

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
    CS.brake_hold_rule.res_prev = False  # a 0x361 sample with RES low: the rule starts True until its first sample
    t.enabled = True
    t.ready = ready
    self.t, self.CI, self.frames = t, t.CI, []
    self.acc_msg = t.CI.CC.packer.dbc.name_to_msg["ACC_CONTROL"]  # decoded through the car controller's own DBC
    assert self.acc_msg.address == ACC_CONTROL_ADDR
    apply = t.CI.apply

    def recording_apply(CC, CC_SP, now):
      n, cc = self.CI.CC.frame, self.CI.CC
      ret = apply(CC, CC_SP, now)
      msgs = tuple(sorted((a, bytes(d), b) for a, d, b in ret[1]))
      acc = [d for a, d, _ in msgs if a == ACC_CONTROL_ADDR]
      assert len(acc) <= 1
      self.frames.append(_Frame(n, self.CI.CS.pcm_acc_status, self.CI.CS.out.brakePressed, msgs, acc[0] if acc else None,
                                (cc.brake_hold_armed, cc.brake_hold_grace_frames, cc.brake_hold_exit_frames)))
      return ret
    t.CI.apply = recording_apply

  def step(self, res=None, cruise=None, **kw) -> _Frame:
    """One 10 ms update with the harness's _step keywords; res is the latest 0x361 RES sample, cruise PCM CRUISE_ACTIVE."""
    if res is not None:
      self.CI.CS.brake_hold_rule.res_prev = res
    if cruise is not None:
      self.CI.CS.out.cruiseState.enabled = cruise
    self.t._step(**kw)
    return self.frames[-1]

  def run(self, n, **kw) -> list[_Frame]:
    return [self.step(**kw) for _ in range(n)]

  def align(self, phase=0, **kw) -> list[_Frame]:
    """Updates until the next one has frame counter = phase (mod 3). Phase 0: the next update sends ACC_CONTROL."""
    frames = []
    while self.CI.CC.frame % 3 != phase:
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

  def dash_mask(self) -> bytes:
    """The only ACC_CONTROL bits the dash may change, from the DBC: RELEASE_STANDSTILL 1 -> 0, ALLOW_LONG_PRESS 1 -> 3 and
    the CHECKSUM the packer recomputes (here byte 3 bit 7, byte 2 bit 1 and all of byte 7)."""
    size = self.acc_msg.size
    mask = bytearray(size)
    checksum = self.acc_msg.sigs["CHECKSUM"]
    for name, old, new in (("RELEASE_STANDSTILL", 1, 0), ("ALLOW_LONG_PRESS", 1, 3), ("CHECKSUM", 0, (1 << checksum.size) - 1)):
      a, b = bytearray(size), bytearray(size)
      set_value(a, self.acc_msg.sigs[name], old)
      set_value(b, self.acc_msg.sigs[name], new)
      mask = bytearray(m | (x ^ y) for m, x, y in zip(mask, a, b, strict=True))
    return bytes(mask)


class TestBrakeHoldDash(unittest.TestCase):
  """HL-FEAT(brake-hold-dash): with ToyotaBrakeHoldDashPrompt latched at car start, ACC_CONTROL carries the factory
  camera's at-a-stop bits (RELEASE_STANDSTILL 0, ALLOW_LONG_PRESS 3) only while the driver's foot holds the brake inside
  the armed hold (PCM 7, no exit yet, openpilot off, selfdrived ready, no cancel frame, no RES yet in this hold). Every
  other update keeps today's bytes, byte for byte: the switch-off car controller runs the same driver actions beside it."""
  ON = TestBrakeHoldCarStart.ON
  DASH_ON = {**ON, "ToyotaBrakeHoldDashPrompt": True}

  @staticmethod
  def _pair(ready=True, extra=0):
    """The switch on and the switch off, otherwise the same car."""
    return _DashRig(DASH_FLAGS | extra, ready), _DashRig(HOLD_FLAGS | extra, ready)

  def _assert_fields(self, rig, frames, expected, what):
    acc = [f for f in frames if f.acc is not None]
    self.assertTrue(acc, f"{what}: no ACC_CONTROL update")
    for f in acc:
      self.assertEqual(expected, rig.fields(f), f"{what}: update {f.n} (PCM {f.pcm}, brake {f.brake})")

  @staticmethod
  def _dash_updates(rig, frames):
    """The updates whose ACC_CONTROL carries either dash bit."""
    return [f.n for f in frames if f.acc is not None and
            (rig.signal(f.acc, "RELEASE_STANDSTILL") != 1 or rig.signal(f.acc, "ALLOW_LONG_PRESS") != 1)]

  def _assert_same(self, frames, frames_ref, what):
    """Update by update, every message identical (ACC_CONTROL included), and the updates without ACC_CONTROL too."""
    self.assertEqual(len(frames_ref), len(frames), what)
    for f, ref in zip(frames, frames_ref, strict=True):
      if (f.n, f.msgs) != (ref.n, ref.msgs):
        acc, acc_ref = (x.acc.hex() if x.acc else None for x in (f, ref))
        self.fail(f"{what}: update {f.n} (PCM {f.pcm}, brake {f.brake}) differs from update {ref.n}: ACC_CONTROL {acc} vs {acc_ref}")

  @staticmethod
  def _cancels(rig, frames):
    return [f for f in frames if f.acc is not None and rig.signal(f.acc, "CANCEL_REQ")]

  def _assert_masked_diff(self, f, ref, mask, what):
    """The two ACC_CONTROL payloads differ, and only inside the dash mask."""
    xor = bytes(x ^ y for x, y in zip(f.acc, ref.acc, strict=True))
    self.assertTrue(any(xor), what)
    self.assertEqual(bytes(len(xor)), bytes(x & ~m & 0xFF for x, m in zip(xor, mask, strict=True)), what)

  # *** car start (plan 1-4) ***

  def test_dash_flag_bit(self):
    # plan 1: CarParamsSP.flags is UInt32 and the hold already owns 2**20 and 2**21: the dash is one more bit of its own
    dash = DASH_FLAG.value
    self.assertEqual(2 ** 22, dash)
    self.assertLess(dash, 2 ** 32)
    for name, member in ToyotaFlagsSP.__members__.items():
      if member is not DASH_FLAG:
        self.assertEqual(0, member.value & dash, name)

  def test_car_start_switch_on(self):
    # plan 2: the switch on latches the dash bit beside the hold and RES bits, and nothing else: safetyParam is unchanged
    # (no panda bit, the panda checks only ACCEL_CMD on 0x343)
    off = build_interface(params=self.ON).CP_SP
    for value in (True, 1, "1"):
      with self.subTest(value=value):
        on = build_interface(params={**self.ON, "ToyotaBrakeHoldDashPrompt": value}).CP_SP
        self.assertEqual(DASH_FLAGS, on.flags & DASH_FLAGS)
        self.assertEqual(DASH_FLAG, on.flags ^ off.flags)
        self.assertEqual(off.safetyParam, on.safetyParam)

  def test_car_start_default_off(self):
    # plan 3: no key (opendbc's own callers; openpilot's default comes from params_keys.h) or the switch off leaves the bit
    # clear while the hold and RES bits are set, so it is the switch alone that keeps the dash off
    for extra in ({}, {"ToyotaBrakeHoldDashPrompt": False}, {"ToyotaBrakeHoldDashPrompt": 0}, {"ToyotaBrakeHoldDashPrompt": "0"}):
      with self.subTest(extra=extra):
        self.assertEqual(HOLD_FLAGS, build_interface(params={**self.ON, **extra}).CP_SP.flags & DASH_FLAGS)

  def test_car_start_never_without_hold_and_res(self):
    # plan 4: the window is the armed hold, and the Resume guard reads the 0x361 samples that only update with the RES path:
    # the switch on sets nothing with the hold param 0, DisengageOnAccelerator 1 or a non-hybrid, and only the hold bit on a
    # car without the RES path
    cases = {"hold param 0": dict(params={**self.DASH_ON, "ToyotaStandstillBrakeHold": 0}),
             "DisengageOnAccelerator 1": dict(params={**self.DASH_ON, "DisengageOnAccelerator": True}),
             "non-hybrid": dict(params=self.DASH_ON, hybrid=False)}
    for name, kw in cases.items():
      with self.subTest(name):
        self.assertEqual(0, build_interface(**kw).CP_SP.flags & DASH_FLAGS)
    with self.subTest("RES unsupported: LTA"):
      CI = build_interface("TOYOTA_RAV4_TSS2_2023", params=self.DASH_ON)
      self.assertFalse(res_hand_back_supported(CI.CP))
      self.assertEqual(ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD, CI.CP_SP.flags & DASH_FLAGS)
    with self.subTest("RES unsupported: DSU-less"):
      CI = build_interface()
      CI.CP.flags |= ToyotaFlags.UNSUPPORTED_DSU.value
      self.assertFalse(res_hand_back_supported(CI.CP))
      CP_SP = structs.CarParamsSP()
      _initialize_toyota_brake_hold(CI.CP, CP_SP, self.DASH_ON)
      self.assertEqual(ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD, CP_SP.flags & DASH_FLAGS)
    # and the car controller's own guard: a dash bit without both of the others never reaches the wire, foot down in the hold
    for flags in (DASH_FLAG, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | DASH_FLAG, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES | DASH_FLAG):
      with self.subTest(flags=int(flags)):
        rig = _DashRig(flags)
        self.assertEqual([], self._dash_updates(rig, rig.enter_hold() + rig.run(200, pcm=7)))

  # *** the window on the wire (plan 5-18) ***

  def test_switch_off_hold_matches_flag_off(self):
    # plan 5: switch off, the armed hold sends what the car controller without the hold feature sends (the flag-off trace of
    # TestBrakeHoldFlagOffIdentical), foot on, off, on again and off. Each foot-off stretch stays short of the flag-off car's
    # own cancel (BRAKE_CLEAR_MIN_FRAMES brake-free first), the one thing the hold is meant to change
    off, flag_off = _DashRig(HOLD_FLAGS), _DashRig(0)
    for rig in (off, flag_off):
      rig.enter_hold()
      rig.run(150, pcm=7)
      rig.run(BRAKE_CLEAR_MIN_FRAMES, pcm=7, brake=False)
      rig.run(100, pcm=7, brake=True)
      rig.run(BRAKE_CLEAR_MIN_FRAMES, pcm=7, brake=False)
    self.assertTrue(off.CI.CC.brake_hold_armed)  # armed and ready all along: only the switch keeps the bits off
    self._assert_same(off.frames, flag_off.frames, "switch off vs flag off")
    hold = [f for f in off.frames if f.pcm == 7]
    self.assertEqual({True, False}, {f.brake for f in hold})
    self._assert_fields(off, hold, R76_FIELDS, "switch off, hold")

  def test_switch_on_foot_on_brake(self):
    # plan 6: the bits from the very update the PCM reports its hold (7) with the foot down, for as long as it stays down
    # (3 s here); ACCEL_CMD stays 0, CANCEL_REQ 0, and the packer's checksum covers the new bits
    rig = _DashRig(DASH_FLAGS)
    first = rig.enter_hold()[-1]
    self.assertEqual((7, True), (first.pcm, first.brake))
    self.assertIsNotNone(first.acc)
    held = [first] + rig.run(300, pcm=7)
    self._assert_fields(rig, held, DASH_FIELDS, "foot on the brake")
    checksum = rig.acc_msg.sigs["CHECKSUM"]
    for f in held:
      if f.acc is not None:
        self.assertEqual(checksum.calc_checksum(ACC_CONTROL_ADDR, checksum, bytearray(f.acc)), checksum.get_raw_value(f.acc))

  def test_switch_on_foot_off(self):
    # plan 7: lifting the foot gives today's bytes from the release update on (an ACC_CONTROL update here) for the whole
    # foot-off hold, identical to the switch off
    on, off = self._pair()
    heads, tails = [], []
    for rig in (on, off):
      heads.append(rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7))
      tails.append(rig.run(600, pcm=7, brake=False))
    self.assertTrue(self._dash_updates(on, heads[0]))  # the window was open up to the release
    self.assertIsNotNone(tails[0][0].acc)
    self._assert_fields(on, tails[0], R76_FIELDS, "foot off")
    self._assert_same(*tails, "foot off")

  def test_pcm_11_entry_is_r76(self):
    # plan 8: from the brake press through the PCM's 8 -> 11 entry (30-60 ms logged; 70 ms here, two ACC_CONTROL updates in
    # 11) the hold has not begun: today's bytes, identical to the switch off. The bits start with PCM 7
    on, off = self._pair()
    entries = []
    for rig in (on, off):
      rig.run(5)
      rig.align()
      entry = [rig.step(brake=True), rig.step(enabled=False)] + rig.run(6, pcm=11) + rig.align(pcm=11)
      entries.append((entry, rig.step(pcm=7)))
    (entry, first_hold), (entry_off, _) = entries
    self.assertGreaterEqual(len([f for f in entry if f.pcm == 11 and f.acc is not None]), 2)
    self._assert_fields(on, entry, R76_FIELDS, "entry")
    self._assert_same(entry, entry_off, "entry")
    self.assertEqual(DASH_FIELDS, on.fields(first_hold))

  def test_brake_repress_brings_the_bits_back(self):
    # plan 9: what the Press Brake prompt asks for; the PCM stays in 7 (3 of 3 logged re-presses). The bits come back from
    # the first update of the re-press and go with the release update; the hold stays armed
    on, off = self._pair()
    parts = []
    for rig in (on, off):
      rig.enter_hold()
      rig.run(60, pcm=7)
      rig.align(pcm=7)
      lifted = rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False) + rig.align(pcm=7)
      repress = rig.run(100, pcm=7, brake=True) + rig.align(pcm=7)
      released = rig.run(200, pcm=7, brake=False)
      parts.append((lifted, repress, released))
    (lifted, repress, released), (lifted_off, _, released_off) = parts
    self._assert_fields(on, lifted, R76_FIELDS, "foot off")
    self.assertIsNotNone(repress[0].acc)
    self._assert_fields(on, repress, DASH_FIELDS, "re-press")
    self.assertIsNotNone(released[0].acc)
    self._assert_fields(on, released, R76_FIELDS, "release")
    self._assert_same(lifted + released, lifted_off + released_off, "foot off")
    self.assertTrue(on.CI.CC.brake_hold_armed)

  def test_gas_and_res_exits_are_r76(self):
    # plan 10: both hand-backs leave the hold with the foot up, so the exit, the grace and openpilot's return carry today's
    # bytes, identical to the switch off, and no cancel
    for path in ("gas", "res"):
      with self.subTest(path=path):
        on, off = self._pair()
        heads, tails = [], []
        for rig in (on, off):
          heads.append(rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7))
          tail = rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False) + rig.align(pcm=7)
          if path == "gas":
            tail += rig.run(1, pcm=11, gasPressed=True, grant=True)
          else:  # RES high from the update before the exit (the 0x361 sample lands 0-20 ms around it), the grant 2 updates late
            tail += rig.run(1, pcm=7, res=True) + rig.run(2, pcm=11) + rig.run(1, pcm=8, grant=True)
          tails.append(tail + rig.run(40, pcm=8) + rig.run(300, pcm=8, enabled=True, gasPressed=False, res=False))
        self.assertTrue(self._dash_updates(on, heads[0]))
        self._assert_fields(on, tails[0], R76_FIELDS, path)
        self._assert_same(*tails, path)
    # the foot back on the brake inside the post-grant grace, while selfdrived's ready drop has not reached the car controller
    # yet (1-3 updates): the PCM has left 7, so today's bytes, as with the switch off. The gas path matters most (after a RES
    # hand-back the Resume guard has already spent the window); 3 braked updates so one of them sends ACC_CONTROL
    for path in ("gas", "res"):
      with self.subTest(path=path, brake="inside the grace"):
        on, off = self._pair()
        heads, tails = [], []
        for rig in (on, off):
          heads.append(rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7))
          tail = rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False) + rig.align(pcm=7)
          if path == "gas":
            tail += rig.run(1, pcm=11, gasPressed=True, grant=True)
          else:
            tail += rig.run(1, pcm=7, res=True) + rig.run(2, pcm=11) + rig.run(1, pcm=8, grant=True)
          tail += rig.run(3, pcm=8, gasPressed=False, brake=True) + rig.run(3, pcm=8, ready=False)
          tails.append(tail + rig.run(40, pcm=8, brake=False) + rig.run(300, pcm=8, enabled=True, ready=True, res=False))
        self.assertTrue(self._dash_updates(on, heads[0]))
        braked_in_grace = [f for f in tails[0] if f.acc is not None and f.brake and f.state[1] > 0]
        self.assertTrue(braked_in_grace, f"{path}: no ACC_CONTROL update with the brake down inside the grace")
        self._assert_fields(on, tails[0], R76_FIELDS, f"{path}, brake inside the grace")
        self._assert_same(*tails, f"{path}, brake inside the grace")

  def test_exit_without_grant_cancels_as_switch_off(self):
    # plan 11: an exit the rule does not grant ends the hold the r76 way: CANCEL_REQ, with today's other fields, on the same
    # updates as with the switch off, after a long sit (counted from the exit) and after a short one (from the release)
    for sit in (BRAKE_CLEAR_MIN_FRAMES + 10, 30):
      with self.subTest(sit=sit):
        on, off = self._pair()
        tails = []
        for rig in (on, off):
          rig.enter_hold()
          rig.run(100, pcm=7)
          tails.append(rig.run(sit, pcm=7, brake=False) + rig.run(300, pcm=8))
        cancels = self._cancels(on, tails[0])
        self.assertTrue(cancels)
        self._assert_fields(on, cancels, (1, 1, 0, 1), "cancel")
        self._assert_same(*tails, f"sit {sit}")
        self.assertFalse(on.CI.CC.brake_hold_armed)
    # and the builder itself never puts the bits on a cancel frame (unreachable above: the armed hold keeps the cancel back)
    args = (_DashRig(DASH_FLAGS).CI.CC.packer, 0., True, True, False, True, 1, False, 0)
    self.assertEqual(toyotacan.create_accel_command(*args), toyotacan.create_accel_command(*args, hold_stopped=True))

  def test_brake_hold_ready_false_is_r76(self):
    # plan 12: selfdrived's brakeHoldReady is the second layer. Never set (no carControlSP): no bits and the switch-off trace,
    # today's cancel included. Dropped mid-hold with the foot down: today's bytes from the update that sees the drop
    with self.subTest("never ready"):
      on, off = self._pair(ready=False)
      for rig in (on, off):
        rig.enter_hold()
        rig.run(200, pcm=7)
        rig.run(400, pcm=7, brake=False)
      self.assertEqual([], self._dash_updates(on, on.frames))
      self.assertTrue(self._cancels(on, on.frames))
      self._assert_same(on.frames, off.frames, "never ready")
    with self.subTest("ready drops"):
      on, off = self._pair()
      heads, tails = [], []
      for rig in (on, off):
        heads.append(rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7))
        tails.append(rig.run(100, pcm=7, ready=False) + rig.run(400, pcm=7, brake=False))
      self.assertTrue(self._dash_updates(on, heads[0]))
      self.assertIsNotNone(tails[0][0].acc)
      self.assertEqual([], self._dash_updates(on, tails[0]))
      self._assert_same(*tails, "ready drop")

  def test_unarmed_or_engaged_never(self):
    # plan 13: the window is only the hold the driver's own brake press started, with openpilot off. Never in a hold
    # openpilot left some other way, after a brake press while still rolling, with openpilot still engaged with the foot
    # down in PCM 7 (armed and holding: only the enabled term keeps it out), and from the update that disarms the hold (door
    # open) or brings openpilot back by SET, both with the foot down
    def other_disengagement(rig):
      rig.run(5)
      rig.step(enabled=False, pcm=7)
      rig.run(20, pcm=7)
      return rig.run(200, pcm=7, brake=True) + rig.run(100, pcm=7, brake=False)

    def braked_while_rolling(rig):
      rig.run(5, standstill=False)
      frames = [rig.step(brake=True), rig.step(enabled=False)] + rig.run(5, pcm=8)
      return frames + rig.run(3, pcm=11, standstill=True) + rig.run(200, pcm=7)

    def engaged_foot_down(rig):
      rig.run(5)
      return rig.run(200, pcm=7, brake=True)

    def door_opened_foot_down(rig):
      rig.enter_hold()
      rig.run(30, pcm=7)
      rig.align(pcm=7)
      return rig.run(200, pcm=7, doorOpen=True)

    def set_with_foot_down(rig):
      rig.enter_hold()
      rig.run(30, pcm=7)
      rig.align(pcm=7)
      return rig.run(200, pcm=7, enabled=True)

    cases = ((other_disengagement, False), (braked_while_rolling, False), (engaged_foot_down, True), (door_opened_foot_down, False),
             (set_with_foot_down, False))
    for case, armed in cases:
      with self.subTest(case.__name__):
        on, off = self._pair()
        frames, frames_off = case(on), case(off)
        self.assertEqual(armed, on.CI.CC.brake_hold_armed)
        self.assertEqual([], self._dash_updates(on, frames))
        self._assert_same(frames, frames_off, case.__name__)

  def test_full_trace_differs_only_in_the_window(self):
    # plan 14: four holds with every kind of end, dash on vs off, update by update. ACC_CONTROL differs exactly on the
    # updates inside the window (armed hold, PCM 7 before any exit, foot down, openpilot off, selfdrived ready, no RES yet in
    # this hold), on every one of those, and only within the DBC mask of RELEASE_STANDSTILL, ALLOW_LONG_PRESS and the
    # checksum. Every other message, and every update without ACC_CONTROL, is identical
    W = True
    enter = [(1, dict(brake=True), False), (1, dict(enabled=False), False), (3, dict(pcm=11), False)]
    script = [
      (30, {}, False), *enter, (120, dict(pcm=7), W),                       # hold 1
      (200, dict(brake=False), False), (60, dict(brake=True), W),           # foot off, re-press
      (BRAKE_CLEAR_MIN_FRAMES + 10, dict(brake=False), False),
      (1, dict(res=True), False), (2, dict(pcm=11), False), (1, dict(pcm=8, grant=True), False),
      (40, {}, False), (200, dict(enabled=True, res=False), False),        # RES hand-back, grace, openpilot back
      *enter, (90, dict(pcm=7), W),                                         # hold 2
      (30, dict(res=True), False), (50, dict(res=False), False),           # braked RES, PCM stays in 7: spent for this hold
      (BRAKE_CLEAR_MIN_FRAMES + 10, dict(brake=False), False), (40, dict(brake=True), False),
      (BRAKE_CLEAR_MIN_FRAMES + 10, dict(brake=False), False),
      (1, dict(pcm=11, gasPressed=True, grant=True), False), (40, dict(pcm=8), False),
      (200, dict(enabled=True, gasPressed=False), False),                  # accelerator hand-back
      *enter, (60, dict(pcm=7), W),                                         # hold 3
      (2, dict(pcm=11), False), (60, dict(pcm=8), False), (300, dict(brake=False), False),  # braked exit, no grant: cancel
      (100, dict(enabled=True), False),
      *enter, (50, dict(pcm=7), W),                                         # hold 4
      (50, dict(ready=False), False), (300, dict(brake=False), False),     # selfdrived stood down: today's cancel
      (60, dict(pcm=0, cruise=False, ready=True), False),                  # cruise off
    ]
    on, off = self._pair()
    window = []
    for n, kw, w in script:
      for rig in (on, off):
        rig.run(n, **kw)
      window += [w] * n
    mask = on.dash_mask()
    in_window = 0
    for f, ref, w in zip(on.frames, off.frames, window, strict=True):
      what = f"update {f.n} (PCM {f.pcm}, brake {f.brake}, window {w})"
      self.assertEqual(ref.n, f.n)
      self.assertEqual([m for m in ref.msgs if m[0] != ACC_CONTROL_ADDR], [m for m in f.msgs if m[0] != ACC_CONTROL_ADDR], what)
      self.assertEqual(ref.acc is None, f.acc is None, what)
      if f.acc is None:
        continue
      if w:
        in_window += 1
        self._assert_masked_diff(f, ref, mask, what)
        self.assertEqual((DASH_FIELDS, R76_FIELDS), (on.fields(f), off.fields(ref)), what)
      else:
        self.assertEqual(ref.acc, f.acc, what)
    self.assertGreater(in_window, 100)
    self.assertTrue(self._cancels(on, on.frames))

  def test_real_flag_set_stock_idle_and_hold(self):
    # plan 15, the design's vacuous test rebuilt with the car's own flag set (STOCK_HUD_LAT_OFF | HOLD | RES | DASH): every
    # cruise-off update keeps the stock-idle bytes (which carry RS 0 / ALP 3 already, with PERMIT_BRAKING 0 and the rest),
    # identical to the switch off; the armed hold, PCM cruise on and so never stock idle, still gets the dash bits with the
    # foot down, and only those
    on, off = self._pair(extra=ToyotaFlagsSP.STOCK_HUD_LAT_OFF)
    parts = []
    for rig in (on, off):
      idle = rig.run(60, cruise=False, pcm=0, enabled=False, brake=True) + rig.run(60, brake=False)
      rig.run(30, cruise=True, pcm=8, enabled=True)  # SET: openpilot and the PCM engaged, stopped
      hold = rig.enter_hold()[-1:] + rig.run(100, pcm=7)
      idle += rig.run(60, cruise=False, pcm=0)       # cruise off, the foot still down
      parts.append((idle, hold))
    (idle, hold), (idle_off, hold_off) = parts
    stock_idle = toyotacan.create_accel_command(on.CI.CC.packer, 0., False, True, False, True, 1, False, 0, stock_idle=True)[1]
    self.assertEqual((0, 3, 0), tuple(on.signal(stock_idle, n) for n in ("RELEASE_STANDSTILL", "ALLOW_LONG_PRESS", "PERMIT_BRAKING")))
    for f in idle:
      if f.acc is not None:
        self.assertEqual(stock_idle, f.acc, f"cruise off: update {f.n}")
    self._assert_same(idle, idle_off, "cruise off")
    mask = on.dash_mask()
    self._assert_fields(on, hold, DASH_FIELDS, "hold")
    self._assert_fields(off, hold_off, R76_FIELDS, "hold, switch off")
    for f, ref in zip(hold, hold_off, strict=True):
      if f.acc is not None:
        self.assertEqual(1, on.signal(f.acc, "PERMIT_BRAKING"), f"hold: update {f.n}")  # not the stock-idle frame
        self._assert_masked_diff(f, ref, mask, f"hold: update {f.n}")

  def test_res_latch(self):
    # plan 16: this PCM ignores a braked RES under RS 1 (it stayed in 7 in s09 H00 and ~10 more holds) but might start under
    # RS 0. The first 0x361 sample with RES high ends the bits for the rest of that hold, so the release brings no RS 0 -> 1
    # edge; a later brake-up RES still hands back, and the next hold opens the window again
    on, off = self._pair()
    parts = []
    for rig in (on, off):
      head = rig.enter_hold() + rig.run(100, pcm=7) + rig.align(pcm=7)
      braked_res = rig.run(40, pcm=7, res=True) + rig.run(100, pcm=7, res=False)  # the foot stays down, the PCM in 7
      rest = rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False) + rig.run(50, pcm=7, brake=True)
      rest += rig.run(BRAKE_CLEAR_MIN_FRAMES + 10, pcm=7, brake=False)
      rest += rig.run(1, pcm=7, res=True) + rig.run(2, pcm=11) + rig.run(1, pcm=8, grant=True) + rig.run(40, pcm=8)
      rest += rig.run(300, pcm=8, enabled=True, res=False)
      next_hold = rig.enter_hold()[-1:] + rig.run(100, pcm=7)
      parts.append((head, braked_res, rest, next_hold))
    (head, braked_res, rest, next_hold), (_, braked_res_off, rest_off, _) = parts
    self.assertTrue(self._dash_updates(on, head))
    self.assertIsNotNone(braked_res[0].acc)  # the first RES-high update sends ACC_CONTROL, already with today's bytes
    self._assert_fields(on, braked_res + rest, R76_FIELDS, "after a braked RES")
    self._assert_same(braked_res + rest, braked_res_off + rest_off, "after a braked RES")
    self.assertTrue(any(f.state[1] > 0 for f in rest))  # the later RES grant opened the grace
    self.assertIsNotNone(next_hold[0].acc)
    self._assert_fields(on, next_hold, DASH_FIELDS, "next hold")

  def test_brake_down_exit_is_r76_and_cancels_as_switch_off(self):
    # plan 17 and the hard invariant: once the PCM leaves 7 the window is over for this hold, whatever the foot does (RS 0
    # kept or sent again after an exit would hand the PCM a 0 -> 1 "go" edge at the release with no grant behind it). With
    # the brake down the rule never grants, so today's cancel follows the release, on the same update as with the switch off
    # Every ACC_CONTROL phase of the exit: at phase 0 the exit update itself sends ACC_CONTROL; at phases 1 and 2 the first
    # PCM-7 update after 7 -> 11 -> 7 lands on an ACC_CONTROL frame, so bits kept a few updates past an exit show up
    for phase in (0, 1, 2):
      for name, pcm_after in (("7 -> 11 -> 8", 8), ("7 -> 11 -> 7", 7)):
        with self.subTest(name, phase=phase):
          on, off = self._pair()
          tails = []
          for rig in (on, off):
            rig.enter_hold()
            rig.run(100, pcm=7)
            rig.align(phase, pcm=7)
            tails.append(rig.run(2, pcm=11) + rig.run(60, pcm=pcm_after) + rig.run(400, brake=False))
          first_exit = tails[0][0]
          self.assertEqual((11, True), (first_exit.pcm, first_exit.brake))
          if phase == 0:
            self.assertIsNotNone(first_exit.acc)
          self.assertEqual(R76_FIELDS, on.fields(next(f for f in tails[0] if f.acc is not None)))
          self.assertEqual([], self._dash_updates(on, tails[0]))
          self.assertFalse(any(f.state[1] for f in tails[0]))  # no grant: the grace never opens
          self.assertTrue(self._cancels(on, tails[0]))
          self._assert_same(*tails, f"{name}, phase {phase}")
          self.assertFalse(on.CI.CC.brake_hold_armed)

  def test_res_right_after_the_release(self):
    # plan 18, the release tail: RES, the PCM's exit (11) and its grant on the update right after the release (and, worse
    # still, on the release update itself). The first non-7 update carries today's bytes, and the car controller's arm /
    # grace / exit sequence is the switch-off one, update by update
    for name, phase in (("next update", 2), ("same update", 0)):
      with self.subTest(name):
        on, off = self._pair()
        tails = []
        for rig in (on, off):
          rig.enter_hold()
          rig.run(100, pcm=7)
          rig.align(phase, pcm=7)
          tail = [rig.step(pcm=7, brake=False)] if phase else []
          tail += [rig.step(pcm=11, brake=False, res=True, grant=True)] + rig.run(2, pcm=11)
          tails.append(tail + rig.run(40, pcm=8) + rig.run(300, pcm=8, enabled=True, res=False))
        last_braked = [f for f in on.frames if f.brake and f.acc is not None][-1]
        self.assertEqual(DASH_FIELDS, on.fields(last_braked))  # the window was open up to the release
        first_exit = next(f for f in tails[0] if f.pcm != 7)
        self.assertIsNotNone(first_exit.acc)
        self.assertEqual(R76_FIELDS, on.fields(first_exit))
        self.assertEqual([f.state for f in off.frames], [f.state for f in on.frames])
        self.assertTrue(any(f.state[1] > 0 for f in tails[0]))  # the grant opened the grace
        self._assert_fields(on, tails[0], R76_FIELDS, name)
        self._assert_same(*tails, name)


if __name__ == "__main__":
  unittest.main()
