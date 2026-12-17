"""HL-FEAT(torque-cap): cap 2, the Toyota car controller under the steering torque limit setting (carcontroller.py).

Code 0 (the setting at 1500, or anything invalid): steer_limits IS params, there is no ease, and the frames on the wire are
today's, byte for byte. Codes 12 (2100) and 46 (3800): the limiter's STEER_MAX is L while the request keeps its 1500 scale;
the shared opposing-driver ease lowers the side the driver pushes against to 1500, and the command falls to it at 25 per
frame through the limiter; the first ended limit state from controlsd lowers both sides to 1500 for the rest of the drive,
and an EPS standby trip also sends one frame with the request off at torque 0; every release still sends 0 with the request
off in the same frame. Unless a test says otherwise the motor follows the sent command, so the 350 rule never binds and only
the caps and the 15/25 rate limits shape the command.
"""
import unittest
from typing import NamedTuple

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import apply_meas_steer_torque_limits, common_fault_avoidance
from opendbc.car.toyota.carcontroller import MAX_STEER_RATE, MAX_STEER_RATE_FRAMES, MAX_USER_TORQUE
from opendbc.car.toyota.values import CarControllerParams, ToyotaFlags
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.torque_cap import EASE_OFF_FRAMES, EASE_ON_FRAMES, EASE_ON_TORQUE, TORQUE_CAP_BASE

TorqueCapState = structs.CarControlSP.TorqueCapState
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
KEY = "ToyotaSteerTorqueMax"
FINGERPRINT = {i: {} for i in range(7)}
STEERING_LKA = 0x2E4  # STEER_REQUEST = data[0] bit 0, STEER_TORQUE_CMD = data[1:3] big-endian signed
DOWN = 25  # CarControllerParams.STEER_DELTA_DOWN
UP = 15  # CarControllerParams.STEER_DELTA_UP with the torque tune
ENDED = (TorqueCapState.endedFault, TorqueCapState.endedStandby, TorqueCapState.endedCollapse)
NOT_ENDED = (TorqueCapState.inert, TorqueCapState.raised, TorqueCapState.eased, TorqueCapState.heldTune)

# A logged override onset (the controller held its request at today's right limit while the driver pushed against it, the
# EPS yielded, and the 350 rule started pulling the sent command at EPISODE_ONSET), copied as plain numbers, 100 Hz, one
# value per sent steering frame: the driver torque (carState.steeringTorque), the sent command (STEERING_LKA), the motor
# (carState.steeringTorqueEps, one decimal). The request (actuators.torque x 1500) was -1500 on every frame, and the command
# sent the frame before the window was -1500. The command is negative (right) and the driver torque positive (a push to the
# left): the push the EPS yielded to has the sign opposite to the command, which is the ease's sign convention.
EPISODE_REQUEST = -TORQUE_CAP_BASE
EPISODE_ONSET = 50
EPISODE_DRIVER = [
  76, 76, 76, 76, 94, 94, 90, 90, 91, 91, 107, 107, 112, 112, 112, 112, 119, 121, 121, 126,
  126, 135, 135, 130, 130, 126, 126, 126, 126, 127, 127, 127, 131, 140, 140, 149, 149, 149, 149, 146,
  146, 147, 147, 152, 152, 150, 150, 139, 139, 139, 150, 162, 162, 162, 179, 185, 185, 187, 187, 176,
  176, 166, 166, 164, 164, 164, 175, 176, 176, 166, 166, 159, 159, 153, 153, 144, 144, 142, 142, 153,
  153, 163, 163, 162, 162, 157, 157, 151, 151, 144, 144, 131, 131, 127, 127, 128, 128, 132, 132, 138,
  138, 143, 143, 145, 145, 142, 142, 135, 135, 132,
]
EPISODE_SENT = [
  -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500,
  -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500,
  -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500,
  -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1475, -1490, -1500, -1500, -1475, -1450,
  -1425, -1400, -1375, -1390, -1404, -1379, -1368, -1343, -1318, -1293, -1268, -1243, -1220, -1235,
  -1248, -1223, -1203, -1218, -1233, -1248, -1263, -1278, -1293, -1308, -1309, -1284, -1259, -1274,
  -1289, -1304, -1319, -1334, -1349, -1364, -1379, -1394, -1409, -1424, -1439, -1454, -1469, -1484,
  -1499, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500, -1500,
]
EPISODE_MOTOR = [
  -1676.8, -1676.8, -1652.7, -1652.7, -1548.3, -1548.3, -1644.7, -1644.7, -1502.3, -1502.3, -1472.4, -1472.4,
  -1483.4, -1483.4, -1476.8, -1476.8, -1460.0, -1473.1, -1473.1, -1408.9, -1408.9, -1343.9, -1343.9, -1462.9,
  -1462.9, -1414.0, -1414.0, -1414.0, -1428.6, -1437.4, -1437.4, -1437.4, -1381.9, -1324.9, -1324.9, -1283.3,
  -1283.3, -1283.3, -1271.7, -1283.3, -1283.3, -1292.1, -1292.1, -1241.0, -1241.0, -1300.9, -1300.9, -1308.9,
  -1308.9, -1308.9, -1115.4, -1208.2, -1208.2, -1208.2, -943.2, -989.9, -989.9, -939.5, -939.5, -1054.1,
  -1054.1, -1018.3, -1018.3, -915.4, -915.4, -915.4, -858.5, -870.2, -870.2, -897.9, -897.9, -852.6,
  -852.6, -935.1, -935.1, -995.0, -995.0, -983.3, -983.3, -959.2, -959.2, -846.8, -846.8, -941.0,
  -941.0, -979.7, -979.7, -1001.6, -1001.6, -1115.4, -1115.4, -1268.0, -1268.0, -1277.5, -1277.5, -1277.5,
  -1277.5, -1292.8, -1292.8, -1263.6, -1263.6, -1275.3, -1275.3, -1300.1, -1300.1, -1311.8, -1311.8, -1358.5,
  -1358.5, -1361.4,
]


def build_interface(params=None):
  """A real Highlander CarInterface as card builds it at car start (the brake-hold tests' pattern), hybrid like the car."""
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if params is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  return CarInterface(CP, CP_SP)


class Lka(NamedTuple):
  req: bool  # STEER_REQUEST
  torque: int  # STEER_TORQUE_CMD
  output: float  # the returned actuators.torque (carOutput): the sent torque over the 1500 scale


class _Rig:
  """One Highlander car controller, built through the car-start latch with the given setting, stepped one 10 ms frame at a
  time with a scripted request, driver torque, motor, steering rate and limit state. Each step returns its STEERING_LKA."""

  def __init__(self, setting=None):
    self.CI = build_interface(params=None if setting is None else {KEY: setting})
    self.CC = self.CI.CC
    self.CI.update([])
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.last = 0
    self.wire = []  # every frame's messages, (address, bytes, bus) sorted, for byte comparisons
    self.outputs = []  # every frame's returned (actuators.torque, torqueOutputCan)

  def step(self, torque=0.0, lat_active=True, driver=0.0, motor=None, rate=0.0, state=None, fault=False) -> Lka:
    out = self.CI.CS.out
    out.steeringTorque = float(driver)
    out.steeringTorqueEps = float(self.last if motor is None else motor)  # by default the motor follows the line
    out.steeringRateDeg = float(rate)
    out.steerFaultTemporary = fault
    if state is not None:
      self.CC_SP.torqueCap.state = state
    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = lat_active and not fault  # controlsd's rule (controlsd.py:121): a steering fault flag drops latActive
    CC.actuators.torque = float(torque)
    actuators, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += 10_000_000
    self.wire.append(sorted((a, bytes(d), b) for a, d, b in msgs))
    self.outputs.append((actuators.torque, actuators.torqueOutputCan))
    lka = [d for a, d, _ in msgs if a == STEERING_LKA]
    assert len(lka) == 1
    frame = Lka(bool(lka[0][0] & 1), int.from_bytes(lka[0][1:3], "big", signed=True), actuators.torque)
    assert frame.torque == actuators.torqueOutputCan
    self.last = frame.torque
    return frame

  def run(self, n, **kw) -> list[Lka]:
    return [self.step(**kw) for _ in range(n)]

  def settle(self, **kw) -> list[Lka]:
    """Steps until the sent command holds still for two frames (at most 600: from +3800 to -3800 takes 406)."""
    frames = [self.step(**kw)]
    while len(frames) < 600 and (len(frames) < 2 or frames[-1].torque != frames[-2].torque):
      frames.append(self.step(**kw))
    return frames


def scripted_sequence() -> list[dict]:
  """A frame script generated here (no drive data): engage, climbs past 1500 on both sides, opposing and helping pushes, a
  fast-wheel stretch, a lagging motor, every kind of release, re-engage, and every limit state on the way."""
  seq: list[dict] = []

  def add(n, **kw):
    seq.extend(dict(kw) for _ in range(n))

  add(30, torque=0.0, lat_active=False)
  add(160, torque=1.4)  # a request above today's limit (2100 on the 1500 scale)
  add(40, torque=1.4, driver=-150)  # a push against the left command
  add(120, torque=1.4)
  add(40, torque=1.4, driver=150)  # a push helping it
  add(60, torque=1.4, rate=150.0)  # fast wheel: the request cut every 18 frames
  add(1, torque=1.4, lat_active=False)  # a one-frame release
  add(280, torque=-2.6)  # to the right, above even 3800
  add(30, torque=-2.6, driver=180)  # a push against the right command
  add(1, torque=-2.6, driver=-MAX_USER_TORQUE)  # the driver at 500
  add(60, torque=-2.6, motor=-900.0)  # a motor that lags: the 350 rule binds
  add(1, torque=-2.6, fault=True)  # a fault flag
  add(120, torque=0.37, driver=40)
  add(50, torque=-1.0, rate=-120.0, driver=-60)
  add(30, torque=0.0, lat_active=False)
  states = list(TorqueCapState)
  for i, frame in enumerate(seq):
    frame["state"] = states[(i // 37) % len(states)]
  return seq


def r85_lka(seq: list[dict], CP) -> list[tuple[bool, int]]:
  """Today's (r85) steering lines of the car controller as a reference model, (request bit, torque) per frame: the request
  scaled by 1500, apply_meas_steer_torque_limits with CarControllerParams, the fast-wheel request cut, 0 when not active."""
  params = CarControllerParams(CP)
  last, counter, out = 0, 0, []
  for f in seq:
    fault = f.get("fault", False)
    lat_active = f.get("lat_active", True) and not fault and abs(f.get("driver", 0.0)) < MAX_USER_TORQUE
    motor = f.get("motor", last)
    apply = apply_meas_steer_torque_limits(int(round(f["torque"] * params.STEER_MAX)), last, motor, params)
    counter, req = common_fault_avoidance(abs(f.get("rate", 0.0)) >= MAX_STEER_RATE, lat_active, counter, MAX_STEER_RATE_FRAMES)
    if not lat_active:
      apply = 0
    last = apply
    out.append((req, apply))
  return out


class TestTorqueCapCode0(unittest.TestCase):
  """The setting at 1500 (or invalid): no new behavior and no new message, whatever controlsd's limit state says."""

  def test_steer_limits_is_params(self):
    for setting in (None, 1500, "1500", 1525, "x"):
      rig = _Rig(setting)
      self.assertEqual(TORQUE_CAP_BASE, rig.CC.torque_cap, setting)
      self.assertIs(rig.CC.params, rig.CC.steer_limits, setting)
      self.assertIsNone(rig.CC.torque_cap_ease, setting)
      self.assertEqual(TORQUE_CAP_BASE, rig.CC.params.STEER_MAX)

  def test_byte_identical_over_a_scripted_sequence(self):
    seq = scripted_sequence()
    today = _Rig()  # built without the setting, fed no limit state at all
    for f in seq:
      today.step(**{k: v for k, v in f.items() if k != "state"})
    for setting in (1500, "1500", 1525, 3850):
      rig = _Rig(setting)
      for f in seq:
        rig.step(**f)
      self.assertEqual(len(today.wire), len(rig.wire))
      for i, (a, b) in enumerate(zip(today.wire, rig.wire, strict=True)):
        self.assertEqual(a, b, f"setting {setting!r}: frame {i} differs")
      self.assertEqual(today.outputs, rig.outputs, setting)
      self.assertFalse(rig.CC.torque_cap_ended, "the limit state is never read at code 0")

  def test_matches_the_r85_steering_lines(self):
    seq = scripted_sequence()
    rig = _Rig(1500)
    got = [(f.req, f.torque) for f in (rig.step(**frame) for frame in seq)]
    self.assertEqual(r85_lka(seq, rig.CI.CP), got)
    self.assertEqual(TORQUE_CAP_BASE, max(abs(t) for _, t in got))
    self.assertLessEqual({-TORQUE_CAP_BASE, TORQUE_CAP_BASE}, {t for _, t in got})  # today's limit on both sides
    self.assertTrue(any(f[1] != 0 and not f[0] for f in got), "a fast-wheel request cut is in the sequence")


class _RaisedChecks(unittest.TestCase):
  """Checks shared by the code 12 and code 46 classes; each test there is written out and calls one of these."""

  L = TORQUE_CAP_BASE

  def rig_at(self, sign=1) -> _Rig:
    """A car controller at this class's L, already steering at sign x L."""
    rig = _Rig(self.L)
    self.assertEqual(self.L, rig.CC.torque_cap)
    frames = rig.settle(torque=sign * 3.0)
    self.assertEqual(sign * self.L, frames[-1].torque)
    return rig

  def check_limits(self):
    rig = _Rig(self.L)
    self.assertIsNot(rig.CC.params, rig.CC.steer_limits)
    self.assertEqual(self.L, rig.CC.steer_limits.STEER_MAX)
    self.assertEqual(TORQUE_CAP_BASE, rig.CC.params.STEER_MAX)  # the scale
    for k in ("STEER_DELTA_UP", "STEER_DELTA_DOWN", "STEER_ERROR_MAX", "STEER_STEP", "ACCEL_MAX", "ACCEL_MIN"):
      self.assertEqual(getattr(rig.CC.params, k), getattr(rig.CC.steer_limits, k), k)
    self.assertEqual((UP, DOWN), (rig.CC.params.STEER_DELTA_UP, rig.CC.params.STEER_DELTA_DOWN))

  def check_clip_at_limit(self):
    rig = _Rig(self.L)
    frames = rig.run(self.L // UP + 40, torque=3.0)  # far beyond L
    self.assertEqual([min(UP * (k + 1), self.L) for k in range(len(frames))], [f.torque for f in frames])
    self.assertTrue(all(f.req for f in frames))
    for f in frames:
      self.assertAlmostEqual(f.torque / TORQUE_CAP_BASE, f.output, places=5)  # carOutput keeps the 1500 scale
    frames = rig.run(450, torque=-3.0)  # +L to -L: L / 25 + L / 15 frames, 406 at 3800
    self.assertEqual(-self.L, min(f.torque for f in frames))
    self.assertEqual(-self.L, frames[-1].torque)

  def check_scale_1500(self):
    # the request keeps its 1500 scale: 1.2 asks for 1800 at every L, 2.0 for 3000 (clipped at L when L is lower)
    rig = _Rig(self.L)
    frames = rig.settle(torque=1.2)
    self.assertEqual(1800, frames[-1].torque)
    frames = rig.settle(torque=2.0)
    self.assertEqual(min(3000, self.L), frames[-1].torque)
    self.assertAlmostEqual(min(3000, self.L) / TORQUE_CAP_BASE, frames[-1].output, places=5)

  def check_opposing_ease(self, sign):
    rig = self.rig_at(sign)
    request, push = sign * 3.0, -sign * 150  # a push against the command
    frames = rig.run(EASE_ON_FRAMES - 1, torque=request, driver=push)
    self.assertEqual([sign * self.L] * (EASE_ON_FRAMES - 1), [f.torque for f in frames])
    n = (self.L - TORQUE_CAP_BASE) // DOWN
    frames = rig.run(n + 50, torque=request, driver=push)  # from the 3rd frame: 25 per frame down to 1500, then held
    self.assertEqual([sign * max(self.L - DOWN * (k + 1), TORQUE_CAP_BASE) for k in range(n + 50)], [f.torque for f in frames])
    self.assertTrue(all(f.req for f in frames))
    self.assertEqual((True, False) if sign > 0 else (False, True), (rig.CC.torque_cap_ease.left_eased, rig.CC.torque_cap_ease.right_eased))
    # let go: 1 s at 1500, then the side comes back and the command climbs again at 15 per frame
    frames = rig.run(EASE_OFF_FRAMES + 20, torque=request)
    self.assertEqual([sign * TORQUE_CAP_BASE] * (EASE_OFF_FRAMES - 1), [f.torque for f in frames[:EASE_OFF_FRAMES - 1]])
    self.assertEqual([sign * (TORQUE_CAP_BASE + UP * (k + 1)) for k in range(21)], [f.torque for f in frames[EASE_OFF_FRAMES - 1:]])
    # the other side is not lowered: the same push helps a command to the other side, which reaches L and never passes it
    frames = rig.run(500, torque=-request, driver=push)
    self.assertEqual(-sign * self.L, frames[-1].torque)
    self.assertEqual(self.L, max(-sign * f.torque for f in frames))

  def check_helping_push(self, sign):
    rig = self.rig_at(sign)
    frames = rig.run(300, torque=sign * 3.0, driver=sign * 250)  # the driver pushes the command's way
    self.assertEqual([sign * self.L] * 300, [f.torque for f in frames])
    eased = (rig.CC.torque_cap_ease.left_eased, rig.CC.torque_cap_ease.right_eased)
    self.assertEqual((False, True) if sign > 0 else (True, False), eased)  # only the side the command is not using

  def check_ended(self, state, sign):
    rig = self.rig_at(sign)
    first = rig.step(torque=sign * 3.0, state=state)
    if state == TorqueCapState.endedStandby:
      self.assertEqual((False, 0), (first.req, first.torque))  # the standby frame: request off, torque 0
      frames = rig.run(150, torque=sign * 3.0)  # then a restart from 0, under 1500
      self.assertEqual([sign * min(UP * (k + 1), TORQUE_CAP_BASE) for k in range(150)], [f.torque for f in frames])
    else:
      self.assertEqual((True, sign * (self.L - DOWN)), (first.req, first.torque))  # no request-off frame; the ramp starts
      n = (self.L - TORQUE_CAP_BASE) // DOWN
      frames = rig.run(n + 20, torque=sign * 3.0)
      self.assertEqual([sign * max(self.L - DOWN * (k + 2), TORQUE_CAP_BASE) for k in range(n + 20)], [f.torque for f in frames])
    self.assertTrue(all(f.req for f in frames), "one request-off frame at most, and only on the standby trip")
    self.assertTrue(rig.CC.torque_cap_ended)
    # latched for the rest of the drive: the ended state staying on, a later inert or raised state, both sides
    frames = rig.run(200, torque=sign * 3.0)
    frames += rig.run(200, torque=sign * 3.0, state=TorqueCapState.raised)
    frames += rig.run(400, torque=-sign * 3.0, state=TorqueCapState.inert)
    frames += rig.run(200, torque=-sign * 3.0, state=TorqueCapState.endedStandby)
    self.assertEqual(TORQUE_CAP_BASE, max(abs(f.torque) for f in frames))
    self.assertEqual(-sign * TORQUE_CAP_BASE, frames[-1].torque)
    self.assertTrue(all(f.req for f in frames), "no second standby frame")

  def check_state_never_raises_or_cuts(self):
    # a missing (never published) state, and every state that is not ended, leave both ceilings at L
    rig = _Rig(self.L)
    frames = rig.settle(torque=3.0)
    self.assertEqual(self.L, frames[-1].torque)
    for state in NOT_ENDED:
      frames = rig.run(50, torque=3.0, state=state)
      self.assertEqual([self.L] * 50, [f.torque for f in frames], state)
      self.assertTrue(all(f.req for f in frames), state)
    frames = rig.settle(torque=-3.0)
    self.assertEqual(-self.L, frames[-1].torque)
    self.assertFalse(rig.CC.torque_cap_ended)

  def check_release(self, sign, cause):
    rig = self.rig_at(sign)
    kw = {"latActive": {"lat_active": False}, "driver against": {"driver": -sign * MAX_USER_TORQUE},
          "driver helping": {"driver": sign * MAX_USER_TORQUE}, "fault": {"fault": True}}[cause]
    released = rig.step(torque=sign * 3.0, **kw)
    self.assertEqual((False, 0), (released.req, released.torque), cause)  # 0 with the request off, in the same frame
    self.assertEqual(0.0, released.output)
    frames = rig.run(20, torque=sign * 3.0)  # re-engage: the command restarts from 0
    self.assertEqual([sign * UP * (k + 1) for k in range(20)], [f.torque for f in frames])

  def check_fast_wheel_cut_unchanged(self):
    # at L the fast-wheel request cut comes on the same frames as at 1500, and the torque is held on the cut frame
    cuts = {}
    for setting in (None, self.L):
      rig = _Rig(setting)
      rig.settle(torque=3.0)
      frames = rig.run(100, torque=3.0, rate=MAX_STEER_RATE + 50)
      cuts[setting] = [k for k, f in enumerate(frames) if not f.req]
      self.assertTrue(all(f.torque == rig.CC.steer_limits.STEER_MAX for f in frames))
    self.assertEqual(cuts[None], cuts[self.L])
    self.assertEqual(MAX_STEER_RATE_FRAMES, cuts[None][0])

  def check_recorded_episode(self):
    # 1. The logged frames as logged (request -1500, the logged motor): the command on the wire is the logged one, the
    #    same as at code 0, because cap 2 never raises a request at 1500; the ease marks only the opposed (right) side.
    sent = {}
    for setting in (None, self.L):
      rig = _Rig(setting)
      rig.settle(torque=EPISODE_REQUEST / TORQUE_CAP_BASE)
      frames = [rig.step(torque=EPISODE_REQUEST / TORQUE_CAP_BASE, driver=d, motor=m) for d, m in zip(EPISODE_DRIVER, EPISODE_MOTOR, strict=True)]
      sent[setting] = [f.torque for f in frames]
    self.assertEqual(EPISODE_SENT, sent[None])
    self.assertEqual(EPISODE_SENT, sent[self.L])
    self.assertEqual((False, True), (rig.CC.torque_cap_ease.left_eased, rig.CC.torque_cap_ease.right_eased))
    # 2. The request at the raised limit in the logged direction, the motor following the line: the same logged push
    #    lowers the side the command is on (right) from its 3rd frame above 100, and the command falls at 25 per frame to
    #    1500; the other (left) side is never lowered.
    on = next(i for i in range(EASE_ON_FRAMES - 1, len(EPISODE_DRIVER))
              if all(EPISODE_DRIVER[j] > EASE_ON_TORQUE for j in range(i - EASE_ON_FRAMES + 1, i + 1)))
    self.assertEqual(12, on)
    rig = self.rig_at(-1)
    frames, eased = [], []
    for d in EPISODE_DRIVER:
      frames.append(rig.step(torque=-self.L / TORQUE_CAP_BASE, driver=d))
      eased.append((rig.CC.torque_cap_ease.left_eased, rig.CC.torque_cap_ease.right_eased))
    self.assertEqual([(False, False)] * on + [(False, True)] * (len(frames) - on), eased)
    expected = [-self.L] * on + [-max(self.L - DOWN * (k + 1), TORQUE_CAP_BASE) for k in range(len(frames) - on)]
    self.assertEqual(expected, [f.torque for f in frames])
    self.assertEqual(-TORQUE_CAP_BASE, frames[-1].torque)  # the drop completes inside the logged window, at 3800 too
    self.assertTrue(all(f.req for f in frames))
    self.assertEqual((self.L, TORQUE_CAP_BASE), rig.CC.torque_cap_ease.ceilings(self.L))


class TestTorqueCapEpisodeData(unittest.TestCase):
  def test_the_episode_is_an_override_onset(self):
    n = len(EPISODE_DRIVER)
    self.assertEqual(n, len(EPISODE_SENT))
    self.assertEqual(n, len(EPISODE_MOTOR))
    self.assertTrue(all(s < 0 for s in EPISODE_SENT), "a command to the right on every frame")
    self.assertTrue(all(d > 0 for d in EPISODE_DRIVER), "the driver pushes to the left on every frame")
    # the 350 rule starts pulling at the onset: the motor fell more than 350 short of the command the EPS was sent
    self.assertEqual([-TORQUE_CAP_BASE] * EPISODE_ONSET, EPISODE_SENT[:EPISODE_ONSET])
    self.assertGreater(EPISODE_SENT[EPISODE_ONSET], -TORQUE_CAP_BASE)
    self.assertLess(EPISODE_SENT[EPISODE_ONSET - 1], EPISODE_MOTOR[EPISODE_ONSET] - 350)
    # and today's car controller rebuilds the logged command from the logged request and motor on every frame
    rig = _Rig()
    rig.settle(torque=EPISODE_REQUEST / TORQUE_CAP_BASE)
    self.assertEqual(EPISODE_REQUEST, rig.last)
    got = [rig.step(torque=EPISODE_REQUEST / TORQUE_CAP_BASE, driver=d, motor=m).torque for d, m in zip(EPISODE_DRIVER, EPISODE_MOTOR, strict=True)]
    self.assertEqual(EPISODE_SENT, got)


class TestTorqueCap2100(_RaisedChecks):
  L = 2100  # code 12

  def test_limits(self):
    self.check_limits()

  def test_clip_at_limit(self):
    self.check_clip_at_limit()

  def test_scale_1500(self):
    self.check_scale_1500()

  def test_opposing_ease_left(self):
    self.check_opposing_ease(1)

  def test_opposing_ease_right(self):
    self.check_opposing_ease(-1)

  def test_helping_push_left(self):
    self.check_helping_push(1)

  def test_helping_push_right(self):
    self.check_helping_push(-1)

  def test_ended_fault(self):
    self.check_ended(TorqueCapState.endedFault, 1)

  def test_ended_standby(self):
    self.check_ended(TorqueCapState.endedStandby, 1)

  def test_ended_standby_right(self):
    self.check_ended(TorqueCapState.endedStandby, -1)

  def test_ended_collapse(self):
    self.check_ended(TorqueCapState.endedCollapse, -1)

  def test_state_never_raises_or_cuts(self):
    self.check_state_never_raises_or_cuts()

  def test_release_lat_active_off(self):
    self.check_release(1, "latActive")
    self.check_release(-1, "latActive")

  def test_release_driver_at_500(self):
    self.check_release(1, "driver against")
    self.check_release(-1, "driver against")
    self.check_release(1, "driver helping")

  def test_release_fault_flag(self):
    self.check_release(1, "fault")
    self.check_release(-1, "fault")

  def test_fast_wheel_cut_unchanged(self):
    self.check_fast_wheel_cut_unchanged()

  def test_recorded_opposing_episode(self):
    self.check_recorded_episode()


class TestTorqueCap3800(_RaisedChecks):
  L = 3800  # code 46

  def test_limits(self):
    self.check_limits()

  def test_clip_at_limit(self):
    self.check_clip_at_limit()

  def test_scale_1500(self):
    self.check_scale_1500()

  def test_opposing_ease_left(self):
    self.check_opposing_ease(1)

  def test_opposing_ease_right(self):
    self.check_opposing_ease(-1)

  def test_helping_push_left(self):
    self.check_helping_push(1)

  def test_helping_push_right(self):
    self.check_helping_push(-1)

  def test_ended_fault(self):
    self.check_ended(TorqueCapState.endedFault, -1)

  def test_ended_standby(self):
    self.check_ended(TorqueCapState.endedStandby, 1)

  def test_ended_standby_right(self):
    self.check_ended(TorqueCapState.endedStandby, -1)

  def test_ended_collapse(self):
    self.check_ended(TorqueCapState.endedCollapse, 1)

  def test_state_never_raises_or_cuts(self):
    self.check_state_never_raises_or_cuts()

  def test_release_lat_active_off(self):
    self.check_release(1, "latActive")
    self.check_release(-1, "latActive")

  def test_release_driver_at_500(self):
    self.check_release(1, "driver against")
    self.check_release(-1, "driver against")
    self.check_release(-1, "driver helping")

  def test_release_fault_flag(self):
    self.check_release(1, "fault")
    self.check_release(-1, "fault")

  def test_fast_wheel_cut_unchanged(self):
    self.check_fast_wheel_cut_unchanged()

  def test_recorded_opposing_episode(self):
    self.check_recorded_episode()


if __name__ == "__main__":
  unittest.main()
