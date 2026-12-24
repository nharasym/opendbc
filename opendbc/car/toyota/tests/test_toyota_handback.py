"""HL-FIX(handback-permit): the flag, its car-start gating, the rule, and what the real car controller sends.

With the flag off the car controller sends exactly what it sent before the rule existed: GOLDEN below was recorded from the
parent of the change. With the flag on only PERMIT_BRAKING (and the checksum over it) ever differs, never the command.
The rule is in opendbc/sunnypilot/car/toyota/handback.py.
"""
import math
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import BRAKE_HOLD_GRACE_FRAMES, CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_handback, setup_interfaces
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES
from opendbc.sunnypilot.car.toyota.handback import BRAKE_REQ, GRACE_FRAMES, MAX_V, MIN_PITCH_ACCEL, PCM_ACTIVE, PCM_ACTIVE_FRAMES, HandbackPermit
from opendbc.sunnypilot.car.toyota.low_set_speed import FLOOR_FLAGS_MASK
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

ACC_CONTROL_ADDR = 0x343
PERMIT = 0x40  # data[3]: PERMIT_BRAKING
CANCEL = 0x01  # data[3]: CANCEL_REQ
GearShifter = structs.CarState.GearShifter
LongCtrlState = structs.CarControl.Actuators.LongControlState
FINGERPRINT = {i: {} for i in range(7)}
PARAM = "ToyotaGasReleaseNoBrake"
ACC_EVERY = 3                # the car controller sends ACC_CONTROL every third 10 ms frame
ARM = PCM_ACTIVE_FRAMES * ACC_EVERY
STOP = dict(accel=-2.0, state=LongCtrlState.stopping)
FOOT = dict(gas=True, long_active=False, accel=0.0, state=LongCtrlState.off)
GO = dict(accel=0.6, state=LongCtrlState.pid)
DEG = math.pi / 180


def build_interface(car="TOYOTA_HIGHLANDER_TSS2", flags_sp=0, hybrid=True, params=None, alpha_long=True):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=alpha_long, is_release=False, docs=False)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=alpha_long, is_release_sp=False, docs=False)
  if params is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  CP_SP.flags |= int(flags_sp)
  return CarInterface(CP, CP_SP)


class Car:
  """The real Toyota car controller, stepped one 10 ms frame at a time. sent = every ACC_CONTROL payload, in order."""

  def __init__(self, on, flags_sp=0):
    self.CI = build_interface(flags_sp=int(flags_sp) | (ToyotaFlagsSP.HANDBACK_PERMIT if on else 0))
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.CI.update([])
    out = self.CI.CS.out
    out.gearShifter = GearShifter.drive
    out.cruiseState.available = True
    self.sent = []

  def step(self, gas=False, enabled=True, long_active=None, accel=0.0, state=LongCtrlState.pid, v=0.0, pitch=0.0, pcm=PCM_ACTIVE,
           v_raw=None, pcm_cruise=None, cancel=False):
    """long_active None = what controlsd sends: speed control on while engaged and the foot is off the accelerator.
    pcm_cruise None = the PCM's cruise is on exactly while openpilot is engaged."""
    CS = self.CI.CS
    CS.pcm_acc_status = pcm
    CS.out.gasPressed = gas
    CS.out.vEgo = v
    CS.out.vEgoRaw = v if v_raw is None else v_raw
    CS.out.standstill = v < 0.01
    CS.out.cruiseState.enabled = enabled if pcm_cruise is None else pcm_cruise
    CC = structs.CarControl()
    CC.enabled = enabled
    CC.longActive = (enabled and not gas) if long_active is None else long_active
    CC.actuators.accel = accel
    CC.actuators.longControlState = state
    CC.cruiseControl.cancel = cancel
    CC.orientationNED = [0.0, pitch, 0.0]
    CS.pcm_follow_distance = 2
    CC.hudControl.leadDistanceBars = 2  # the distance the car already shows: no distance-button press in the message
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += 10_000_000
    for addr, dat, _ in msgs:
      if addr == ACC_CONTROL_ADDR:
        self.sent.append(bytes(dat))

  def run(self, n, **kw):
    for _ in range(n):
      self.step(**kw)

  def permits(self, start=0):
    return [bool(d[3] & PERMIT) for d in self.sent[start:]]


def tap_at_a_sign(car, press=28, pitch=0.0, after=None, after_frames=60):
  """Held at the stop for 2.5 s, the accelerator for `press` frames, one frame of lag, then the hand-back (GO unless
  `after` says otherwise). Returns the index in car.sent of the first ACC_CONTROL frame with the foot down and of the first
  one after the lift."""
  car.run(ARM + 52, pitch=pitch, **STOP)
  foot = len(car.sent)
  for i in range(press):
    car.step(v=0.04 * i, pitch=pitch, **FOOT)
  lift = len(car.sent)
  v = 0.04 * press
  car.step(v=v, pitch=pitch, long_active=False, accel=0.0, state=LongCtrlState.off)  # carControl is one frame behind carState
  car.run(after_frames, v=v, pitch=pitch, **(GO if after is None else after))
  return foot, lift


def rolling_lift(car, pitch=-1.5 * DEG):
  """Rolling at 9 mph on a slight downgrade, a second on the accelerator, then openpilot asks to slow at -0.5 m/s^2."""
  car.run(ARM + 30, v=4.0, pitch=pitch, accel=0.0)
  foot = len(car.sent)
  car.run(100, v=4.2, pitch=pitch, **FOOT)
  lift = len(car.sent)
  car.step(v=4.2, pitch=pitch, long_active=False, accel=0.0, state=LongCtrlState.off)
  car.run(60, v=4.2, pitch=pitch, accel=-0.5)
  return foot, lift


def runs(sent):
  """[(payload hex, how many times in a row)]"""
  out = []
  for d in sent:
    if out and out[-1][0] == d.hex():
      out[-1][1] += 1
    else:
      out.append([d.hex(), 1])
  return [tuple(r) for r in out]


# recorded from the car controller at the parent of this change (opendbc 6d72e51b80), the same two drives
GOLDEN = {
  "tap_at_a_sign": [
    ("ff8821c0000000b6", 1), ("ff1021c00000003e", 1), ("fe9821c0000000c5", 1), ("fe2021c00000004d", 1), ("fda821c0000000d4", 1),
    ("fd3021c00000005c", 1), ("fcb821c0000000e3", 1), ("fc4021c00000006b", 1), ("fbc821c0000000f2", 1), ("fb5021c00000007a", 1),
    ("fad821c000000001", 1), ("fa6021c000000089", 1), ("f9e821c000000010", 1), ("f97021c000000098", 1), ("f8f821c00000001f", 1),
    ("f88021c0000000a7", 1), ("f83021c000000057", 68), ("000021c00000002f", 9), ("007a21c0000000a9", 1), ("00f521c000000024", 1),
    ("0171218000000061", 1), ("01ef2180000000df", 1), ("026f218000000060", 1), ("0278218000000069", 1), ("0280218000000071", 1),
    ("0288218000000079", 1), ("0290218000000081", 1), ("0298218000000089", 1), ("02a0218000000091", 1), ("02a8218000000099", 1),
    ("02b02180000000a1", 1), ("02b82180000000a9", 1), ("02c02180000000b1", 1), ("02c92180000000ba", 1), ("02d12180000000c2", 1),
    ("02d92180000000ca", 1), ("02e12180000000d2", 1), ("02e92180000000da", 1),
  ],
  "rolling_lift": [
    ("fff821c000000026", 1), ("ffe121c00000000f", 1), ("ffce21c0000000fc", 1), ("ffbd21c0000000eb", 1), ("ffaf21c0000000dd", 1),
    ("ffa221c0000000d0", 1), ("ff9821c0000000c6", 1), ("ff8e21c0000000bc", 1), ("ff8721c0000000b5", 1), ("ff8021c0000000ae", 1),
    ("ff7b21c0000000a9", 1), ("ff7721c0000000a5", 1), ("ff7321c0000000a1", 1), ("ff7121c00000009f", 1), ("ff6f21c00000009d", 1),
    ("ff6d21c00000009b", 1), ("ff6c21c00000009a", 5), ("ff6d21c00000009b", 1), ("ff6e21c00000009c", 1), ("ff6f21c00000009d", 1),
    ("ff7121c00000009f", 1), ("ff7221c0000000a0", 1), ("ff7421c0000000a2", 1), ("ff7521c0000000a3", 1), ("ff7721c0000000a5", 1),
    ("ff7921c0000000a7", 1), ("ff7b21c0000000a9", 1), ("ff7d21c0000000ab", 1), ("ff7f21c0000000ad", 1), ("ff8121c0000000af", 1),
    ("ff8321c0000000b1", 1), ("ff8521c0000000b3", 1), ("ff8721c0000000b5", 1), ("ff8921c0000000b7", 1), ("ff8b21c0000000b9", 1),
    ("ff8d21c0000000bb", 1), ("ff8f21c0000000bd", 1), ("ff9121c0000000bf", 1), ("ff9321c0000000c1", 1), ("ff9521c0000000c3", 1),
    ("ff9721c0000000c5", 1), ("ff9921c0000000c7", 1), ("ff9b21c0000000c9", 1), ("ff9d21c0000000cb", 1), ("ff9f21c0000000cd", 1),
    ("ffa121c0000000cf", 1), ("ffa321c0000000d1", 1), ("ffa421c0000000d2", 1), ("ffa621c0000000d4", 1), ("ffa821c0000000d6", 1),
    ("ffa921c0000000d7", 1), ("ffab21c0000000d9", 1), ("ffad21c0000000db", 1), ("ffae21c0000000dc", 1), ("ffb021c0000000de", 1),
    ("ffb221c0000000e0", 1), ("ffb321c0000000e1", 1), ("ffb521c0000000e3", 1), ("ffb621c0000000e4", 1), ("ffb721c0000000e5", 1),
    ("ffb921c0000000e7", 1), ("ffba21c0000000e8", 1), ("ffbc21c0000000ea", 1), ("ffbd21c0000000eb", 1), ("ffbe21c0000000ec", 1),
    ("ffc021c0000000ee", 1), ("ffc121c0000000ef", 1), ("ffc221c0000000f0", 1), ("ffc321c0000000f1", 1), ("ffc521c0000000f3", 1),
    ("ffc621c0000000f4", 1), ("ffc721c0000000f5", 1), ("000021c00000002f", 34), ("ff6a21c000000098", 1), ("fef221c00000001f", 1),
    ("fe7821c0000000a5", 1), ("fdfc21c000000028", 1), ("fde521c000000011", 1), ("fde221c00000000e", 1), ("fdde21c00000000a", 1),
    ("fddb21c000000007", 1), ("fdd821c000000004", 1), ("fdd421c000000000", 1), ("fdd121c0000000fd", 1), ("fdce21c0000000fa", 1),
    ("fdca21c0000000f6", 1), ("fdc721c0000000f3", 1), ("fdc321c0000000ef", 1), ("fdc021c0000000ec", 1), ("fdbd21c0000000e9", 1),
    ("fdb921c0000000e5", 1), ("fdb621c0000000e2", 1), ("fdb221c0000000de", 1),
  ],
}


class TestHandbackFlag(unittest.TestCase):
  def test_the_bit(self):
    bit = ToyotaFlagsSP.HANDBACK_PERMIT.value
    self.assertEqual(2 ** 17, bit)
    self.assertLess(bit, 2 ** 32)  # CarParamsSP.flags is UInt32
    self.assertEqual(1, [m.value for m in ToyotaFlagsSP].count(bit))
    for m in ToyotaFlagsSP:
      if m is not ToyotaFlagsSP.HANDBACK_PERMIT:
        self.assertEqual(0, m.value & bit, m.name)
    self.assertEqual(0, FLOOR_FLAGS_MASK & bit)  # the low-set-speed floor code sits in bits 24-27
    self.assertNotEqual(2 ** 22, bit)            # retired in r83, never reuse

  def test_no_flag_no_rule(self):
    self.assertIsNone(build_interface().CC.handback)
    self.assertIsInstance(build_interface(flags_sp=ToyotaFlagsSP.HANDBACK_PERMIT).CC.handback, HandbackPermit)

  def test_constants(self):
    self.assertEqual(8, GRACE_FRAMES)
    self.assertEqual(-0.3, BRAKE_REQ)
    self.assertEqual(6.7, MAX_V)
    self.assertEqual(-0.4, MIN_PITCH_ACCEL)
    self.assertEqual(8, PCM_ACTIVE)
    self.assertEqual(66, PCM_ACTIVE_FRAMES)

  def test_the_arming_wait_outlasts_the_brake_hold_hand_back(self):
    # an exit from the standstill hold: the grant may come BRAKE_HOLD_GRANT_WAIT_FRAMES late and its grace then runs
    # BRAKE_HOLD_GRACE_FRAMES; the rule must stay out for all of it (it counts from PCM state 8 with openpilot engaged)
    self.assertGreater(ARM, BRAKE_HOLD_GRANT_WAIT_FRAMES + BRAKE_HOLD_GRACE_FRAMES)


class TestHandbackCarStart(unittest.TestCase):
  def _on(self, car="TOYOTA_HIGHLANDER_TSS2", hybrid=True, alpha_long=True, **params):
    CI = build_interface(car, hybrid=hybrid, alpha_long=alpha_long, params={PARAM: True, **params})
    return bool(CI.CP_SP.flags & ToyotaFlagsSP.HANDBACK_PERMIT)

  def test_highlander_hybrid(self):
    self.assertTrue(self._on())

  def test_setting_off(self):
    self.assertFalse(self._on(**{PARAM: False}))

  def test_setting_missing(self):
    CI = build_interface(params={"DisengageOnAccelerator": False})
    self.assertFalse(CI.CP_SP.flags & ToyotaFlagsSP.HANDBACK_PERMIT)
    self.assertIsNone(CI.CC.handback)

  def test_setting_unreadable_is_off(self):
    for bad in (None, "junk", "", "2", 2, float("nan"), float("inf")):
      self.assertFalse(self._on(**{PARAM: bad}), repr(bad))

  def test_only_the_setting_sets_it(self):
    # every other switch of the fork on, this one off
    self.assertFalse(self._on(**{PARAM: False, "ToyotaStandstillBrakeHold": True, "DisengageOnAccelerator": False,
                                 "ToyotaStopAndGoHack": True}))

  def test_not_hybrid(self):
    self.assertFalse(self._on(hybrid=False))

  def test_not_tss2(self):
    self.assertFalse(self._on(car="TOYOTA_COROLLA"))

  def test_stock_longitudinal(self):
    self.assertFalse(self._on(alpha_long=True, ToyotaEnforceStockLongitudinal=True))

  def test_secoc_never(self):
    self.assertFalse(self._on(car="TOYOTA_RAV4_PRIME"))

  def test_the_gate_itself(self):
    # the three refusals one by one, on params the function is handed directly
    CI = build_interface()
    CP, CP_SP = CI.CP, CI.CP_SP
    self.assertTrue(CP.openpilotLongitudinalControl)

    def latch(**change):
      CP_SP.flags &= ~ToyotaFlagsSP.HANDBACK_PERMIT.value
      saved = (CP.flags, CP.openpilotLongitudinalControl, CP_SP.enableGasInterceptor)
      for k, v in change.items():
        setattr(CP_SP if k == "enableGasInterceptor" else CP, k, v)
      try:
        _initialize_toyota_handback(CP, CP_SP, {PARAM: "1"})
        return bool(CP_SP.flags & ToyotaFlagsSP.HANDBACK_PERMIT)
      finally:
        CP.flags, CP.openpilotLongitudinalControl, CP_SP.enableGasInterceptor = saved

    self.assertTrue(latch())
    self.assertFalse(latch(openpilotLongitudinalControl=False))
    self.assertFalse(latch(flags=CP.flags & ~ToyotaFlags.TSS2.value))
    self.assertFalse(latch(flags=CP.flags & ~ToyotaFlags.HYBRID.value))
    self.assertFalse(latch(flags=CP.flags | ToyotaFlags.SECOC.value))
    self.assertFalse(latch(enableGasInterceptor=True))
    self.assertTrue(latch())

  def test_nothing_for_the_panda(self):
    off = build_interface(params={PARAM: False})
    on = build_interface(params={PARAM: True})
    self.assertEqual(off.CP_SP.safetyParam, on.CP_SP.safetyParam)
    self.assertEqual(off.CP.safetyConfigs[-1].safetyParam, on.CP.safetyConfigs[-1].safetyParam)
    self.assertEqual(ToyotaFlagsSP.HANDBACK_PERMIT.value, on.CP_SP.flags ^ off.CP_SP.flags)


class TestHandbackRule(unittest.TestCase):
  """The rule alone, one call per ACC_CONTROL frame. `permit` is the car controller's own bit: True here, so that every
  False below is the rule's doing, unless a test says otherwise."""

  def setUp(self):
    self.rule = HandbackPermit()

  def _f(self, permit=True, enabled=True, gas=False, long_active=None, stopping=False, accel=0.0, v=0.0, pitch_accel=0.0, pcm=PCM_ACTIVE):
    long_active = (enabled and not gas) if long_active is None else long_active
    return self.rule.update(permit, enabled, gas, long_active, stopping, accel, v, pitch_accel, pcm)

  def _arm(self):
    for _ in range(PCM_ACTIVE_FRAMES):
      self._f()

  def _foot(self, n=5):
    return [self._f(gas=True) for _ in range(n)]

  def test_arms_after_the_wait_and_not_before(self):
    got = [self._f(gas=True) for _ in range(PCM_ACTIVE_FRAMES + 3)]
    self.assertEqual([True] * (PCM_ACTIVE_FRAMES - 1) + [False] * 4, got)

  def test_foot_down_is_clear(self):
    self._arm()
    self.assertEqual([False] * 5, self._foot())

  def test_foot_down_with_speed_control_still_on_is_the_car_controllers_bit(self):
    # the one frame of lag at the press: nothing starts
    self._arm()
    self.assertTrue(self._f(gas=True, long_active=True))
    self.assertFalse(self._f(permit=False, gas=True, long_active=True))
    self.assertEqual(0, self.rule.grace)

  def test_the_grace_is_exactly_grace_frames(self):
    self._arm()
    self._foot()
    self.assertEqual([False] * GRACE_FRAMES + [True] * 3, [self._f(accel=0.0) for _ in range(GRACE_FRAMES + 3)])

  def test_the_grace_counts_from_the_last_foot_frame(self):
    self._arm()
    self._foot()
    for _ in range(GRACE_FRAMES - 1):
      self._f()
    self._foot(1)  # down again inside the grace
    self.assertEqual([False] * GRACE_FRAMES + [True], [self._f() for _ in range(GRACE_FRAMES + 1)])

  def test_lag_frames_after_the_lift_are_clear(self):
    # foot up, long control not back yet
    self._arm()
    self._foot()
    self.assertEqual([False] * 3, [self._f(long_active=False) for _ in range(3)])

  def test_stopping_permits_at_once(self):
    self._arm()
    self._foot()
    self.assertTrue(self._f(stopping=True, accel=-2.0))

  def test_stopping_permits_even_before_long_control_is_back(self):
    self._arm()
    self._foot()
    self.assertTrue(self._f(stopping=True, long_active=False))

  def test_a_slow_request_permits_at_once(self):
    self._arm()
    self._foot()
    self.assertTrue(self._f(accel=BRAKE_REQ - 0.01))

  def test_the_threshold_itself_and_above_stay_clear(self):
    for accel in (BRAKE_REQ, -0.11, 0.0, 0.19, 0.6, 2.0):
      self.rule = HandbackPermit()
      self._arm()
      self._foot()
      self.assertFalse(self._f(accel=accel), accel)

  def test_a_slow_request_without_speed_control_does_not_permit(self):
    # actuators.accel is not openpilot's request while it is not controlling the speed
    self._arm()
    self._foot()
    self.assertFalse(self._f(accel=-1.0, long_active=False))

  def test_the_bit_follows_the_request_frame_by_frame_in_the_grace(self):
    self._arm()
    self._foot()
    got = [self._f(accel=a) for a in (0.0, -0.5, -0.5, 0.0, -0.31, -0.3)]
    self.assertEqual([False, True, True, False, True, False], got)

  def test_after_the_grace_the_car_controllers_bit_passes(self):
    self._arm()
    self._foot()
    for _ in range(GRACE_FRAMES):
      self._f()
    self.assertEqual([True, False, True], [self._f(permit=p) for p in (True, False, True)])

  def test_never_touched_without_a_press(self):
    self._arm()
    for permit in (True, False, True, True, False):
      self.assertEqual(permit, self._f(permit=permit, accel=1.0))

  def test_not_engaged_is_the_car_controllers_bit(self):
    self._arm()
    self.assertEqual([True] * 4, [self._f(enabled=False, gas=True) for _ in range(4)])

  def test_disengaging_in_the_grace_ends_it(self):
    self._arm()
    self._foot()
    self._f()
    self.assertTrue(self._f(enabled=False))
    self.assertEqual(0, self.rule.grace)
    # and engaged again the wait starts over
    self.assertEqual([True] * (PCM_ACTIVE_FRAMES - 1) + [False], [self._f(gas=True) for _ in range(PCM_ACTIVE_FRAMES)])

  def test_too_fast_stands_down(self):
    self._arm()
    self.assertTrue(self._f(gas=True, v=MAX_V))
    self.assertFalse(self._f(gas=True, v=MAX_V - 0.01))

  def test_passing_the_speed_in_the_grace_ends_it(self):
    self._arm()
    self._foot()
    self.assertFalse(self._f(v=MAX_V - 0.01))
    self.assertTrue(self._f(v=MAX_V))
    self.assertTrue(self._f(v=MAX_V - 0.01))  # no grace left to come back to

  def test_a_steep_downgrade_stands_down(self):
    self._arm()
    self.assertTrue(self._f(gas=True, pitch_accel=MIN_PITCH_ACCEL - 0.01))
    self.assertFalse(self._f(gas=True, pitch_accel=MIN_PITCH_ACCEL))

  def test_the_standstill_hold_and_its_exit_stand_down(self):
    self._arm()
    for pcm in (7, 11, 9, 10, 0, 1):
      self.assertTrue(self._f(gas=True, pcm=pcm), pcm)
      self.assertEqual(0, self.rule.pcm_active_frames)

  def test_one_frame_out_of_the_active_state_restarts_the_wait(self):
    self._arm()
    self._f(pcm=11)
    got = [self._f(gas=True) for _ in range(PCM_ACTIVE_FRAMES)]
    self.assertEqual([True] * (PCM_ACTIVE_FRAMES - 1) + [False], got)

  def test_not_a_number_never_clears(self):
    nan = float("nan")
    self._arm()
    self.assertTrue(self._f(gas=True, v=nan))
    self.assertTrue(self._f(gas=True, pitch_accel=nan))
    self.assertTrue(self._f(gas=True, pcm=nan))
    self.rule = HandbackPermit()
    self._arm()
    self._foot()
    self.assertTrue(self._f(accel=nan))   # in the grace an unreadable request permits

  def test_returns_plain_bools(self):
    self._arm()
    for got in (self._f(permit=1), self._f(gas=True), self._f(accel=-1.0), self._f(stopping=1)):
      self.assertIs(type(got), bool)
    for permit in (1, 0):  # and on the way straight through: not armed, not engaged
      self.assertIs(HandbackPermit().update(permit, True, False, True, False, 0.0, 0.0, 0.0, PCM_ACTIVE), bool(permit))
      self.assertIs(self._f(permit=permit, enabled=0), bool(permit))


class TestHandbackOnTheWire(unittest.TestCase):
  """The real car controller, a car with the flag and one without it fed the same frames."""

  def setUp(self):
    self.off = Car(False)
    self.on = Car(True)

  def _same(self, a, b):
    self.assertEqual(len(a), len(b))
    for i, (x, y) in enumerate(zip(a, b, strict=True)):
      self.assertEqual(x.hex(), y.hex(), i)

  def _only_the_bit_differs(self):
    self.assertEqual(len(self.off.sent), len(self.on.sent))
    for i, (x, y) in enumerate(zip(self.off.sent, self.on.sent, strict=True)):
      diff = bytes(p ^ q for p, q in zip(x, y, strict=True))
      self.assertEqual(8, len(diff))
      self.assertEqual(bytes(3), diff[0:3], i)        # ACCEL_CMD and the byte after it
      self.assertIn(diff[3], (0, PERMIT), i)
      self.assertEqual(bytes(3), diff[4:7], i)
      self.assertEqual(diff[3] != 0, diff[7] != 0, i)  # the checksum moves with the bit and only with it

  def test_flag_off_is_the_parent_tap(self):
    tap_at_a_sign(self.off)
    self.assertEqual(GOLDEN["tap_at_a_sign"], runs(self.off.sent))

  def test_flag_off_is_the_parent_rolling_lift(self):
    rolling_lift(self.off)
    self.assertEqual(GOLDEN["rolling_lift"], runs(self.off.sent))

  def test_tap_at_a_sign(self):
    foot, lift = tap_at_a_sign(self.on)
    tap_at_a_sign(self.off)
    self._only_the_bit_differs()
    self.assertEqual(self.off.sent[:foot], self.on.sent[:foot])
    self.assertTrue(all(self.on.permits()[:foot]))        # holding the stop: brakes permitted
    self.assertFalse(any(self.on.permits(foot)))          # from the first frame with the foot down: never again
    before = self.off.permits(lift)
    self.assertTrue(all(self.off.permits()[foot:lift]) and before[0] and not before[-1])  # what the flag is for
    self.assertGreaterEqual(before.count(True), 2)                # two or three frames, by the phase of the lift

  def test_the_lift_on_each_frame_phase(self):
    for press in (27, 28, 29):
      on = Car(True)
      foot, lift = tap_at_a_sign(on, press=press)
      self.assertGreater(lift, foot)
      self.assertFalse(any(on.permits(foot)), press)

  def test_a_one_frame_tap(self):
    # the shortest press the car controller can see or miss, on each phase: never a permit after a seen press
    for lead in (0, 1, 2):
      on, off = Car(True), Car(False)
      for car in (on, off):
        car.run(ARM + 51 + lead, **STOP)
        car.step(**FOOT)
        car.step(long_active=False, accel=0.0, state=LongCtrlState.off)
        car.run(60, **GO)
      n = (ARM + 51 + lead + 2) // ACC_EVERY + 1
      seen = (ARM + 51 + lead) % ACC_EVERY == 0
      if seen:
        self.assertFalse(any(on.permits(n - 1)), lead)
      else:
        self.assertEqual(off.permits(), on.permits(), lead)

  def test_the_hand_back_into_a_stop(self):
    # openpilot wants to stay stopped: the bit is back in the first frame that says so, as without the flag
    stop = dict(accel=-2.0, state=LongCtrlState.stopping)
    foot, lift = tap_at_a_sign(self.on, after=stop)
    tap_at_a_sign(self.off, after=stop)
    self._only_the_bit_differs()
    self.assertFalse(any(self.on.permits()[foot:lift]))
    after = self.on.permits(lift)
    self.assertLessEqual(after.index(True), 1)   # at most the one lag frame, which carries no request yet
    self.assertTrue(all(after[after.index(True):]))
    self.assertTrue(all(self.off.permits(lift)))

  def test_the_hand_back_into_a_slow_request(self):
    foot, lift = rolling_lift(self.on)
    rolling_lift(self.off)
    self._only_the_bit_differs()
    self.assertFalse(any(self.on.permits()[foot:lift]))
    after = self.on.permits(lift)
    self.assertLessEqual(after.index(True), 1)
    self.assertTrue(all(after[after.index(True):]))

  def test_a_mild_request_waits_for_the_grace(self):
    # asking for -0.2: not "slow" for the rule, so the brakes are permitted when the grace is over and not before
    mild = dict(accel=-0.2)
    foot, lift = tap_at_a_sign(self.on, after=mild)
    after = self.on.permits(lift)
    first = after.index(True)
    self.assertTrue(GRACE_FRAMES <= first <= GRACE_FRAMES + 1, first)
    self.assertTrue(all(after[first:]))

  def test_a_request_inside_the_band_stays_clear(self):
    # 0.25 sits in the car controller's own 0.2 to 0.3 band, which keeps the bit as it was: set without the flag, clear
    # with it (the documented difference)
    band = dict(accel=0.25)
    foot, lift = tap_at_a_sign(self.on, after=band, after_frames=150)
    tap_at_a_sign(self.off, after=band, after_frames=150)
    self._only_the_bit_differs()
    self.assertFalse(any(self.on.permits(foot)))
    self.assertTrue(all(self.off.permits(lift)))

  def test_a_second_press_inside_the_grace(self):
    for car in (self.on, self.off):
      car.run(ARM + 52, **STOP)
    foot = len(self.on.sent)
    for car in (self.on, self.off):
      car.run(20, **FOOT)
      car.run(9, long_active=True, accel=0.1)   # three ACC frames into the grace
      car.run(20, **FOOT)
      car.run(60, **GO)
    self._only_the_bit_differs()
    self.assertFalse(any(self.on.permits(foot)))
    self.assertTrue(any(self.off.permits(foot)))

  def test_engaging_with_the_foot_down(self):
    # SET with the accelerator pressed: today's bit for the arming wait, clear from then on
    for car in (self.on, self.off):
      car.run(60, enabled=False, v=3.0, gas=True, accel=0.0, state=LongCtrlState.off)
    start = len(self.on.sent)
    for car in (self.on, self.off):
      car.run(ARM + 30, v=3.0, **FOOT)
    self._only_the_bit_differs()
    got = self.on.permits(start)
    self.assertEqual(self.off.permits(start)[:PCM_ACTIVE_FRAMES - 1], got[:PCM_ACTIVE_FRAMES - 1])
    self.assertTrue(all(got[:PCM_ACTIVE_FRAMES - 1]))
    self.assertFalse(any(got[PCM_ACTIVE_FRAMES - 1:]))

  def test_disengaging_in_the_grace(self):
    for car in (self.on, self.off):
      car.run(ARM + 52, **STOP)
      car.run(30, **FOOT)
      car.run(4, accel=0.1)
      car.run(40, enabled=False, accel=0.0, state=LongCtrlState.off)
    self._only_the_bit_differs()
    self.assertTrue(all(self.on.permits()[-12:]))
    self._same(self.off.sent[-12:], self.on.sent[-12:])

  def test_above_the_speed_nothing_changes(self):
    for car in (self.on, self.off):
      car.run(ARM + 30, v=MAX_V, accel=0.1)
      car.run(100, v=MAX_V + 0.5, **FOOT)
      car.step(v=MAX_V + 0.5, long_active=False, accel=0.0, state=LongCtrlState.off)
      car.run(60, v=MAX_V + 0.5, accel=0.6)
    self._same(self.off.sent, self.on.sent)

  def test_on_a_steep_downgrade_nothing_changes(self):
    tap_at_a_sign(self.on, pitch=-3.0 * DEG)
    tap_at_a_sign(self.off, pitch=-3.0 * DEG)
    self._same(self.off.sent, self.on.sent)

  def test_on_a_slight_downgrade_the_rule_runs(self):
    foot, lift = tap_at_a_sign(self.on, pitch=-1.5 * DEG)
    tap_at_a_sign(self.off, pitch=-1.5 * DEG)
    self._only_the_bit_differs()
    self.assertFalse(any(self.on.permits(foot)))

  def test_out_of_the_standstill_hold_nothing_changes(self):
    # the driver's brake put the car in the PCM's own hold (7); the accelerator leaves it through 11 back to 8
    for car in (self.on, self.off):
      car.run(ARM + 30, **STOP)
      car.run(100, enabled=False, pcm=7, accel=0.0, state=LongCtrlState.off)
      car.run(3, enabled=False, pcm=11, gas=True, accel=0.0, state=LongCtrlState.off)
      car.run(40, pcm=PCM_ACTIVE, **FOOT)
      car.step(long_active=False, accel=0.0, state=LongCtrlState.off)
      car.run(ARM - 40 - 1 - 6, **GO)
    self._same(self.off.sent, self.on.sent)

  def test_the_hand_back_into_a_stop_with_a_small_request(self):
    # long control says stopping while its request is still near 0: the stopping state alone brings the bit back
    soft = dict(accel=-0.05, state=LongCtrlState.stopping)
    foot, lift = tap_at_a_sign(self.on, after=soft)
    self.assertFalse(any(self.on.permits()[foot:lift]))
    after = self.on.permits(lift)
    self.assertLessEqual(after.index(True), 1)
    self.assertTrue(all(after[after.index(True):]))

  def test_a_mild_request_on_a_slight_downgrade_waits_for_the_grace(self):
    # -0.2 on a 1.5 degree downgrade: the request plus the road reads -0.46, but the rule looks at the request alone (not
    # "slow" for it) and at the road alone (not steep for it)
    foot, lift = tap_at_a_sign(self.on, pitch=-1.5 * DEG, after=dict(accel=-0.2))
    after = self.on.permits(lift)
    self.assertFalse(any(after[:GRACE_FRAMES]))
    self.assertTrue(all(after[GRACE_FRAMES + 1:]))

  def test_the_downgrade_limit_reads_the_road_not_the_request(self):
    # steeper than the limit, with a request field that is not 0 under the foot (controlsd sends 0 there; the limit must
    # not depend on that)
    steep = -3.0 * DEG
    for car in (self.on, self.off):
      car.run(ARM + 52, pitch=steep, **STOP)
      car.run(30, pitch=steep, gas=True, long_active=False, accel=1.0, state=LongCtrlState.off)
      car.step(pitch=steep, long_active=False, accel=0.0, state=LongCtrlState.off)
      car.run(60, pitch=steep, accel=1.0)
    self._same(self.off.sent, self.on.sent)

  def test_the_speed_limit_reads_v_ego(self):
    for car in (self.on, self.off):
      car.run(ARM + 30, v=MAX_V + 0.5, v_raw=3.0, accel=0.0)
      car.run(60, v=MAX_V + 0.5, v_raw=3.0, **FOOT)
    self._same(self.off.sent, self.on.sent)
    on = Car(True)
    on.run(ARM + 30, v=3.0, v_raw=MAX_V + 0.5, accel=0.0)
    foot = len(on.sent)
    on.run(60, v=3.0, v_raw=MAX_V + 0.5, **FOOT)
    self.assertFalse(any(on.permits(foot)))

  def test_the_pcm_hold_restarts_the_wait_while_openpilot_stays_engaged(self):
    # the PCM passes through its own hold (7) and out of it (11) with openpilot engaged all along: the 2 s start over
    for car in (self.on, self.off):
      car.run(ARM + 30, **STOP)
      car.run(30, pcm=7, **STOP)
      car.run(6, pcm=11, **STOP)
      car.run(60, **STOP)                # back in the active state for 0.6 s
      car.run(30, **FOOT)                # a press inside the 2 s
      car.step(long_active=False, accel=0.0, state=LongCtrlState.off)
      car.run(30, **GO)
    self._same(self.off.sent, self.on.sent)
    for car in (self.on, self.off):
      car.run(ARM, **STOP)               # 2 s later the rule runs again
    foot = len(self.on.sent)
    for car in (self.on, self.off):
      car.run(30, **FOOT)
    self.assertFalse(any(self.on.permits(foot)))
    self.assertTrue(all(self.off.permits(foot)))

  def test_pcm_cruise_on_without_openpilot_nothing_changes(self):
    # the PCM's cruise is active (state 8) while openpilot is not engaged, as in the seconds around a Brake to Hold exit
    for car in (self.on, self.off):
      car.run(ARM + 30, **STOP)
      car.run(ARM + 60, enabled=False, pcm_cruise=True, gas=True, accel=0.0, state=LongCtrlState.off)
      car.run(30, enabled=False, pcm_cruise=True, accel=0.0, state=LongCtrlState.off)
    self._same(self.off.sent, self.on.sent)

  def test_the_rule_is_not_applied_on_a_frame_with_the_cancel_request(self):
    # a cancel that comes while openpilot is still engaged (Slip Pause's): from the first frame that carries CANCEL_REQ
    # the bit is the car controller's own again, under the foot and in the grace, and the 2 s start over
    for car in (self.on, self.off):
      car.run(ARM + 52, **STOP)
      car.run(30, **FOOT)
    foot = len(self.on.sent) - 10
    for car in (self.on, self.off):
      car.run(CRUISE_CANCEL_DELAY_FRAMES + 40, cancel=True, **FOOT)
      car.step(cancel=True, long_active=False, accel=0.0, state=LongCtrlState.off)
      car.run(30, cancel=True, accel=0.1)
    cancels = [i for i, d in enumerate(self.off.sent) if d[3] & CANCEL]
    self.assertGreater(len(cancels), 15)
    self.assertFalse(any(self.on.permits()[foot:cancels[0]]))   # the rule was running until the cancel went out
    self.assertEqual(self.off.sent[cancels[0]:], self.on.sent[cancels[0]:])
    self.assertTrue(all(d[3] & CANCEL for d in self.off.sent[cancels[0]:]))
    for car in (self.on, self.off):
      car.run(ARM - 6, **FOOT)               # the cancel request gone: still out for the 2 s
    self.assertEqual(self.off.sent[cancels[0]:], self.on.sent[cancels[0]:])

  def test_a_cancel_inside_the_band_keeps_the_bands_bit(self):
    # the limit of the rule above: a request inside the car controller's 0.2 to 0.3 band keeps the bit as it was, and it
    # was clear, so the cancel frames go out clear with the flag and set without it. Clear with the cancel request is
    # what the car controller already sends when a cancel meets a request above 0.3
    for car in (self.on, self.off):
      tap_at_a_sign(car, after=dict(accel=0.25), after_frames=30)
      car.run(CRUISE_CANCEL_DELAY_FRAMES + 30, cancel=True, accel=0.25)
    self._only_the_bit_differs()
    cancels = [i for i, d in enumerate(self.off.sent) if d[3] & CANCEL]
    self.assertGreater(len(cancels), 5)
    self.assertEqual([d[3] & CANCEL for d in self.off.sent], [d[3] & CANCEL for d in self.on.sent])
    self.assertFalse(any(self.on.permits(cancels[0])))
    self.assertTrue(all(self.off.permits(cancels[0])))
    high = Car(False)   # without the flag, a cancel on a request above the band: the same clear bit
    high.run(ARM + 52, accel=0.6)
    high.run(CRUISE_CANCEL_DELAY_FRAMES + 30, cancel=True, accel=0.6)
    sent = [d for d in high.sent if d[3] & CANCEL]
    self.assertGreater(len(sent), 5)
    self.assertFalse(any(d[3] & PERMIT for d in sent))

  def test_the_command_is_never_touched(self):
    for after in (None, dict(accel=-2.0, state=LongCtrlState.stopping), dict(accel=-0.2), dict(accel=-1.0)):
      on, off = Car(True), Car(False)
      tap_at_a_sign(on, after=after)
      tap_at_a_sign(off, after=after)
      self.assertEqual([d[0:3] + d[4:7] for d in off.sent], [d[0:3] + d[4:7] for d in on.sent])
      self.assertEqual([d[3] & ~PERMIT for d in off.sent], [d[3] & ~PERMIT for d in on.sent])


if __name__ == "__main__":
  unittest.main()
