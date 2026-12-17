#!/usr/bin/env python3
"""HL-FEAT(torque-cap): the steering torque limit setting in lockstep. The panda (cap 3, opendbc/safety/modes/toyota.h) and the
Toyota car controller (cap 2, opendbc/car/toyota/carcontroller.py) must decode the same CarParamsSP.safetyParam into the same
limit L, and the panda must accept every frame the car controller sends with it.

1. Decode: for every code 0-63, alone and with the car's brake-hold bits, torque_cap_from_safety_param, the car controller and
   both redundant copies of the panda hold the same L; the panda accepts +-L and blocks +-(L + 1); the car controller, pegged,
   climbs through the panda to exactly L. Every stored setting, valid or not, through the car-start latch gives the same L on
   both sides.
2. Lockstep: at codes 12 (2100) and 46 (3800), drives scripted here run a real Highlander car controller (built as
   test_toyota_brake_hold_lockstep.py builds it, through the car-start latch with the car's own settings) into libsafety,
   initialized as pandad does it (CarParams.safetyConfigs, CarParamsSP.safetyParam). Every frame the car side's bytes go to both
   sides: the EPS motor and driver torque (STEER_TORQUE_SENSOR, 50 Hz) and the steering rate (STEER_ANGLE_SENSOR); every message
   the car controller then sends goes through the panda's tx hook. A drive climbs to L, holds, eases to 1500 under an opposing
   push and comes back, takes fast-wheel request cuts, one-frame releases from L (latActive off, which is also how a steering
   fault reaches the car controller, and the driver at 500) and re-engages, on both sides, then ends the way controlsd ends a
   raise (CONTRACT D.8): endedFault and endedCollapse lower both sides to 1500 for the rest of the drive, endedStandby also sends
   one request-off frame at torque 0. Each drive runs against three EPS models: the motor follows the command; it clips at
   2389 raw (what it gives for 1500); it collapses (the "ignore" reaction: nothing above 1500, so the 350 rule pulls the command
   back under 1500 and it saw-tooths about 1400-1550 every 0.16 s). 0 blocked frames in each.
3. Negative control: the car controller at L with the panda's code cleared is blocked from its first frame above 1500.

Mac only, in opendbc's safety suite: never in the device gate.
"""
import math
import random
import unittest
from collections import deque
from itertools import pairwise
from typing import NamedTuple

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarParams
from opendbc.car.toyota.carcontroller import MAX_STEER_RATE, MAX_STEER_RATE_FRAMES, MAX_USER_TORQUE
from opendbc.car.toyota.values import EPS_SCALE, ToyotaFlags
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota.torque_cap import (EASE_OFF_FRAMES, EASE_ON_TORQUE, TORQUE_CAP_BASE, TORQUE_CAP_CODE_MAX,
                                                      TORQUE_CAP_ENDED_STATES, TORQUE_CAP_MASK, TORQUE_CAP_MAX, TORQUE_CAP_SHIFT,
                                                      TORQUE_CAP_STEP, torque_cap_from_safety_param)
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
DBC = "toyota_nodsu_pt_generated"
KEY = "ToyotaSteerTorqueMax"
FINGERPRINT = {i: {} for i in range(7)}
CAR_SETTINGS = {"ToyotaStandstillBrakeHold": "1"}  # the car's own SP bits (0x6000) sit next to the code
CAR_SP = int(ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
STEERING_LKA = 0x2E4  # STEER_REQUEST = data[0] bit 0, STEER_TORQUE_CMD = data[1:3] big-endian signed
TorqueCapState = structs.CarControlSP.TorqueCapState

# The EPS motor reading, plain numbers fitted on the logs at today's limit: the scaled reading (carstate steeringTorqueEps =
# raw x EPS_SCALE / 100) follows 1.1574 x the command sent 2 frames earlier through a 30 ms first-order lag, and at a 1500
# command the raw reading sits at 2389
EPS_RAW_SCALE = EPS_SCALE[HIGHLANDER] / 100.
MOTOR_GAIN = 1.1574
MOTOR_DELAY = 2  # frames
MOTOR_LAG = 0.030  # s
MOTOR_RAW_AT_1500 = 2389
SLOW_MOTOR = (10, 0.200)  # the slowest motor of the collapse study: 100 ms delay, 200 ms lag

OPPOSING = 150  # a firm push against the command, over EASE_ON_TORQUE
FAST_WHEEL = MAX_STEER_RATE + 50  # deg/s


def build_interface(setting=None, param_sp=None):
  """A real Highlander CarInterface as test_toyota_brake_hold_lockstep.py builds it, hybrid like the car, through the car-start
  latch (setup_interfaces) with the car's own settings plus the torque limit setting. param_sp, when given, replaces the
  latched safetyParam (codes the latch never writes)."""
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  settings = dict(CAR_SETTINGS)
  if setting is not None:
    settings[KEY] = setting
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in settings.items()])
  if param_sp is not None:
    CP_SP.safetyParam = param_sp
  return CarInterface(CP, CP_SP)


def init_panda(safety, CI, param_sp=None):
  """libsafety as pandad sets the panda up for this car start: the safety model and param from CarParams.safetyConfigs, the
  SP from CarParamsSP.safetyParam (or param_sp), with controls allowed."""
  safety.init_tests()
  safety.set_current_safety_param_sp(CI.CP_SP.safetyParam if param_sp is None else param_sp)
  config = CI.CP.safetyConfigs[0]
  assert config.safetyModel == CarParams.SafetyModel.toyota
  assert safety.set_safety_hooks(CarParams.SafetyModel.toyota, config.safetyParam) == 0
  safety.set_current_safety_param_sp(0)  # the mode latched its SP at init
  safety.set_controls_allowed(True)


class Eps:
  """The motor reading the EPS reports (STEER_TORQUE_SENSOR.STEER_TORQUE_EPS, raw) for the commands the car controller sends.
  The EPS acts on a frame's torque only while its request bit is on."""
  FOLLOWS = "follows"  # accepts the command above 1500: the reading follows the line
  CLIPS = "clips"  # gives what it gives for 1500 and never more: the reading stops at MOTOR_RAW_AT_1500
  COLLAPSES = "collapses"  # ignores every frame above 1500 (gives nothing for it) and follows below

  def __init__(self, model: str, delay: int = MOTOR_DELAY, lag: float = MOTOR_LAG):
    self.model = model
    self.alpha = 1. - math.exp(-DT_CTRL / lag)
    self.sent = deque([0] * (delay + 1), maxlen=delay + 1)
    self.raw = 0.
    self.lost = False  # the motor gives nothing at all from here on, whatever the command

  def reading(self) -> int:
    return int(round(self.raw))

  def update(self, torque: int, request: bool):
    self.sent.append(torque if request else 0)
    command = self.sent[0]  # the command sent `delay` frames ago
    target = MOTOR_GAIN * command / EPS_RAW_SCALE
    if self.model == Eps.CLIPS:
      target = min(max(target, -MOTOR_RAW_AT_1500), MOTOR_RAW_AT_1500)
    elif self.model == Eps.COLLAPSES and abs(command) > TORQUE_CAP_BASE:
      target = 0.
    if self.lost:
      target = 0.
    self.raw += self.alpha * (target - self.raw)


class Lka(NamedTuple):
  req: bool  # STEER_REQUEST
  torque: int  # STEER_TORQUE_CMD


class Drive:
  """One car start: a car controller and the panda set up from the same CarParams and CarParamsSP, stepped together one 10 ms
  frame at a time. Each step feeds the car side's frames to both, then the car controller's messages to the panda's tx hook."""

  def __init__(self, safety, eps: Eps, setting=None, param_sp=None, panda_param_sp=None):
    self.safety = safety
    self.eps = eps
    self.CI = build_interface(setting, param_sp)
    self.L = self.CI.CC.torque_cap
    init_panda(safety, self.CI, panda_param_sp)
    self.packer = CANPacker(DBC)
    self.CC_SP = structs.CarControlSP()
    self.t = 1_000_000_000  # ns: the panda has been up for a while
    self.script: list[dict] = []  # every frame's inputs, in step with frames
    self.frames: list[Lka] = []
    self.blocked: list[tuple[int, int, bytes]] = []  # (frame, address, data) of every message the panda blocked

  def step(self, torque=0., lat_active=True, driver=0, rate=0., state=TorqueCapState.raised, lost=False) -> Lka:
    self.t += int(DT_CTRL * 1e9)
    self.eps.lost = self.eps.lost or lost
    car = [self.packer.make_can_msg("STEER_ANGLE_SENSOR", 0, {"STEER_RATE": rate})]
    if len(self.frames) % 2 == 0:  # STEER_TORQUE_SENSOR comes at 50 Hz
      car.append(self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"STEER_TORQUE_EPS": self.eps.reading(), "STEER_TORQUE_DRIVER": driver}))
    self.safety.set_timer(self.t // 1000)
    for addr, dat, bus in car:
      assert self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat)), hex(addr)
    self.CI.update([(self.t, car)])

    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = lat_active
    CC.actuators.torque = float(torque)
    self.CC_SP.torqueCap.state = state
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.t)
    lka = [Lka(bool(dat[0] & 1), int.from_bytes(dat[1:3], "big", signed=True)) for addr, dat, _ in msgs if addr == STEERING_LKA]
    assert len(lka) == 1
    for addr, dat, bus in msgs:
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((len(self.frames), addr, bytes(dat)))
    self.eps.update(lka[0].torque, lka[0].req)
    self.frames.append(lka[0])
    return lka[0]

  def run(self, script: list[dict]) -> list[Lka]:
    self.script += script
    return [self.step(**f) for f in script]


def frames_to(delta: int, per_frame: int) -> int:
  return -(-delta // per_frame)


def scripted_drive(L: int, up: int, down: int, end_state, end_fast: bool = False) -> list[dict]:
  """One drive at L, generated here (no drive data). The controller is pegged at L / 1500, cap 1's own final clip, except for a
  stretch far beyond it that only cap 2 clips. It ends with controlsd's ended limit state, kept for the rest of the drive."""
  seq: list[dict] = []

  def add(n, torque, lat_active=True, driver=0, rate=0., state=TorqueCapState.raised):
    seq.extend(dict(torque=torque, lat_active=lat_active, driver=driver, rate=rate, state=state) for _ in range(n))

  peg = L / TORQUE_CAP_BASE
  climb = frames_to(L, up)
  ease = frames_to(L - TORQUE_CAP_BASE, down)
  back = EASE_OFF_FRAMES + frames_to(L - TORQUE_CAP_BASE, up)
  add(20, 0., lat_active=False)  # engaged, not steering yet
  for sign in (1, -1):
    add(climb + 50 if sign > 0 else frames_to(L, down) + climb + 50, sign * peg)  # up to +L, later across to -L, and hold
    add(30, sign * 3.0)  # a request far beyond any limit: cap 2 clips it at L
    add(ease + 30, sign * peg, driver=-sign * OPPOSING, state=TorqueCapState.eased)  # the opposing ease: that side to 1500
    add(back + 30, sign * peg)  # let go: the side comes back after 1 s and the command climbs to L again
    add(90, sign * peg, rate=sign * FAST_WHEEL)  # fast wheel at L: the request is cut every 18 frames, the torque held
    add(1, sign * peg, lat_active=False)  # a one-frame release from L (a steering fault reaches the car controller so too)
    add(climb + 20, sign * peg)  # re-engage: from 0 back to L
    add(2, sign * peg, driver=-sign * MAX_USER_TORQUE)  # the driver at 500 (one motor sample): a release from L
    add(climb + 20, sign * peg)
  rate = -FAST_WHEEL if end_fast else 0.
  if end_fast:
    add(MAX_STEER_RATE_FRAMES // 2, -peg, rate=rate)  # the trip lands in the middle of a fast-wheel count
  add(ease + 30, -peg, rate=rate, state=end_state)  # the trip: both sides down to 1500 (standby: one request-off frame first)
  add(1, -peg, lat_active=False, state=end_state)  # a release after the trip
  add(frames_to(TORQUE_CAP_BASE, up) + 20, peg, state=end_state)  # re-engage on the other side: never above 1500 again
  add(20, 0., lat_active=False, state=end_state)
  return seq


def random_drive(rng: random.Random, L: int, n: int) -> list[dict]:
  """A random drive at L in stretches of 1-300 frames: the request pegged at +-L / 1500 half the time, anywhere in +-3 otherwise,
  with a little noise; the driver resting, pushing either way or at 500; the wheel slow or fast; single-frame releases, and
  whole stretches released; and from a random frame on, maybe an ended limit state."""
  seq: list[dict] = []
  end = rng.choice((None, *TORQUE_CAP_ENDED_STATES))
  end_at = rng.randrange(n) if end is not None else n
  while len(seq) < n:
    request = rng.choice((L / TORQUE_CAP_BASE, rng.uniform(0., 3.))) * rng.choice((1, -1))
    driver = rng.choice((0, 0, rng.randint(-300, 300), rng.choice((1, -1)) * rng.randint(MAX_USER_TORQUE - 20, MAX_USER_TORQUE + 100)))
    rate = rng.choice((0., rng.uniform(-2., 2.) * MAX_STEER_RATE))
    released = rng.random() < 0.1
    for _ in range(rng.randint(1, 300)):
      state = end if len(seq) >= end_at else (TorqueCapState.eased if abs(driver) > EASE_ON_TORQUE else TorqueCapState.raised)
      seq.append(dict(torque=request + rng.uniform(-0.01, 0.01), lat_active=not released and rng.random() > 0.004, driver=driver,
                      rate=rate, state=state))
  return seq[:n]


def runs_above(torques: list[int], level: int) -> list[int]:
  """Lengths of the runs of frames with |torque| above level."""
  runs, n = [], 0
  for t in torques:
    if abs(t) > level:
      n += 1
    elif n:
      runs.append(n)
      n = 0
  return runs + ([n] if n else [])


class TestToyotaTorqueCapDecode(unittest.TestCase):
  """The same L from the same safetyParam on both sides, for every code and every stored setting."""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety(DBC)

  def _accepts(self, torque: int) -> bool:
    # the last command, the real-time reference and the motor all at this torque: only the absolute limit can block it
    self.safety.set_desired_torque_last(torque)
    self.safety.set_rt_torque_last(torque)
    self.safety.set_torque_meas(torque, torque)
    return self.safety.safety_tx_hook(self.packer.make_can_msg_safety("STEERING_LKA", 0, {"STEER_TORQUE_CMD": torque, "STEER_REQUEST": 1}))

  def _assert_panda_limit(self, L: int, msg):
    self.assertEqual(L, self.safety.safety_a.setup.toyota_steer_max, msg)
    self.assertEqual(L, self.safety.safety_b.setup.toyota_steer_max, msg)
    for sign in (1, -1):
      self.assertTrue(self._accepts(sign * L), msg)
      self.assertFalse(self._accepts(sign * (L + 1)), msg)
    self.assertFalse(self.safety.safety_redundancy_fault, msg)

  def test_every_code_decodes_alike(self):
    for code in range(64):
      for other_sp in (0, CAR_SP):
        param_sp = other_sp | (code << TORQUE_CAP_SHIFT)
        L = torque_cap_from_safety_param(param_sp)
        self.assertEqual(TORQUE_CAP_BASE + TORQUE_CAP_STEP * code if 1 <= code <= TORQUE_CAP_CODE_MAX else TORQUE_CAP_BASE, L, code)
        CI = build_interface(param_sp=param_sp)
        self.assertEqual(L, CI.CC.torque_cap, code)  # cap 2
        self.assertEqual(L, CI.CC.steer_limits.STEER_MAX, code)
        self.assertEqual(TORQUE_CAP_BASE, CI.CC.params.STEER_MAX, code)  # the scale stays 1500
        init_panda(self.safety, CI)  # cap 3
        self._assert_panda_limit(L, (code, other_sp))

  def test_every_code_climbs_to_its_limit(self):
    # the car controller pegged far beyond any limit, the motor following: every frame passes and it stops at exactly L
    for code in range(64):
      param_sp = CAR_SP | (code << TORQUE_CAP_SHIFT)
      drive = Drive(self.safety, Eps(Eps.FOLLOWS), param_sp=param_sp)
      L = torque_cap_from_safety_param(param_sp)
      self.assertEqual(L, drive.L, code)
      frames = drive.run([dict(torque=3.) for _ in range(frames_to(L, drive.CI.CC.params.STEER_DELTA_UP) + 20)])
      self.assertEqual([], drive.blocked, code)
      self.assertEqual(L, max(f.torque for f in frames), code)
      self.assertEqual(Lka(True, L), frames[-1], code)
      self.assertFalse(self._accepts(L + 1), code)
      self.assertFalse(self._accepts(-(L + 1)), code)

  def test_every_setting_latches_alike(self):
    # every value on the grid gives its own L on both sides; anything else (off the grid, out of range, not a number,
    # missing) gives 1500 on both sides, with the car's own bits kept
    valid = {str(v): v for v in range(TORQUE_CAP_BASE, TORQUE_CAP_MAX + 1, TORQUE_CAP_STEP)}
    invalid = ["1525", "1499", "1450", "0", "-2100", "3850", "3801", "4000", "2100.0", "x", "", None]
    for setting in [*valid, *invalid]:
      L = valid.get(setting, TORQUE_CAP_BASE)
      CI = build_interface(setting)
      self.assertEqual(L, torque_cap_from_safety_param(CI.CP_SP.safetyParam), setting)
      self.assertEqual(CAR_SP, CI.CP_SP.safetyParam & ~TORQUE_CAP_MASK, setting)
      self.assertEqual(L, CI.CC.torque_cap, setting)
      init_panda(self.safety, CI)
      self._assert_panda_limit(L, setting)


class TestToyotaTorqueCapLockstep(unittest.TestCase):
  """Scripted and random drives from the car controller into the panda at codes 12 and 46, against each EPS model."""

  def setUp(self):
    self.safety = libsafety_py.libsafety

  def _drive(self, setting: int, eps: Eps, end_state, end_fast: bool = False) -> tuple[Drive, list[Lka], int]:
    drive = Drive(self.safety, eps, setting)
    self.assertEqual(setting, drive.L)
    params = drive.CI.CC.params
    script = scripted_drive(setting, params.STEER_DELTA_UP, params.STEER_DELTA_DOWN, end_state, end_fast)
    frames = drive.run(script)
    self.assertEqual([], drive.blocked, f"{setting} {eps.model} {end_state}: blocked frames (frame, address, data)")
    end = next(i for i, f in enumerate(script) if f["state"] == end_state)
    return drive, frames, end

  def _check_common(self, drive: Drive, frames: list[Lka], end: int, end_state):
    L = drive.L
    torques = [f.torque for f in frames]
    # fast-wheel cuts went out (the request off for one frame, the torque held) and the panda took them
    cuts = [i for i, f in enumerate(frames) if not f.req and f.torque != 0]
    self.assertGreaterEqual(len(cuts), 8)
    self.assertTrue(all(i + 1 not in cuts for i in cuts), "one frame at a time")
    # one-frame releases: 0 with the request off right after a frame at the top
    releases = [i for i in range(1, len(frames)) if frames[i] == Lka(False, 0) and abs(torques[i - 1]) >= TORQUE_CAP_BASE - 150]
    self.assertGreaterEqual(len(releases), 4)
    # the trip: the standby frame, then never above 1500 once the ramp is done
    if end_state == TorqueCapState.endedStandby:
      self.assertEqual(Lka(False, 0), frames[end])
      self.assertNotEqual(0, torques[end - 1])
      settled = end + 1
    else:
      self.assertTrue(frames[end].req)
      settled = end + frames_to(L - TORQUE_CAP_BASE, drive.CI.CC.params.STEER_DELTA_DOWN)
    self.assertLessEqual(max(abs(t) for t in torques[settled:]), TORQUE_CAP_BASE)
    self.assertTrue(drive.CI.CC.torque_cap_ended)

  def _check_follows(self, setting: int):
    for end_state, end_fast in ((TorqueCapState.endedFault, False), (TorqueCapState.endedStandby, False),
                                (TorqueCapState.endedStandby, True), (TorqueCapState.endedCollapse, False)):
      drive, frames, end = self._drive(setting, Eps(Eps.FOLLOWS), end_state, end_fast)
      torques = [f.torque for f in frames]
      self.assertEqual((setting, -setting), (max(torques), min(torques)))  # L on both sides
      self.assertEqual({setting, -setting}, {torques[i - 1] for i in range(1, end) if frames[i] == Lka(False, 0) and torques[i - 1]},
                       "every release before the trip comes from L, on both sides")
      # the opposing ease on each side: from L down to 1500, held there while the push lasts and for the 1 s after it,
      # then back up to L before the fast wheel
      eased = {i for i, f in enumerate(drive.script) if f["state"] == TorqueCapState.eased}
      starts = sorted(i for i in eased if i - 1 not in eased)
      stops = sorted(i + 1 for i in eased if i + 1 not in eased)  # the first frame after each push
      for sign, start, stop in zip((1, -1), starts, stops, strict=True):
        self.assertEqual(sign * setting, torques[start - 1])
        self.assertEqual([sign * TORQUE_CAP_BASE] * (20 + EASE_OFF_FRAMES - 2), torques[stop - 20:stop + EASE_OFF_FRAMES - 2])
        wheel = next(i for i in range(stop, end) if drive.script[i]["rate"])
        self.assertEqual(sign * setting, torques[wheel - 1])
      self.assertEqual(-setting, torques[end - 1])
      if end_state == TorqueCapState.endedStandby:
        self.assertEqual(TORQUE_CAP_BASE, max(torques[end:]))  # the climb from 0 stops at 1500
      else:
        down = drive.CI.CC.params.STEER_DELTA_DOWN
        n = frames_to(setting - TORQUE_CAP_BASE, down)
        self.assertEqual([-max(setting - down * (k + 1), TORQUE_CAP_BASE) for k in range(n)], torques[end:end + n])  # 25 per frame
      self._check_common(drive, frames, end, end_state)

  def _check_clips(self, setting: int):
    # the reading stops at 2389 raw, so the 350 rule parks the command at the motor's scaled reading + 350, the same bound on
    # both sides (2389 x 0.73 = 1743.97: the car controller rounds 2093.97 up, the panda truncates to 1743 and adds 1 + 350)
    parked = round(MOTOR_RAW_AT_1500 * EPS_RAW_SCALE + 350)
    self.assertEqual(2094, parked)
    for end_state, end_fast in ((TorqueCapState.endedFault, False), (TorqueCapState.endedStandby, True), (TorqueCapState.endedCollapse, False)):
      drive, frames, end = self._drive(setting, Eps(Eps.CLIPS), end_state, end_fast)
      torques = [f.torque for f in frames]
      self.assertEqual((min(setting, parked), -min(setting, parked)), (max(torques), min(torques)))
      self._check_common(drive, frames, end, end_state)

  def _check_collapses(self, setting: int):
    # the "ignore" saw-tooth: the command keeps coming back above 1500 for a few frames and the 350 rule keeps pulling it
    # back, never near L. With the fitted motor the runs above 1500 last 5-7 frames here (the motor is sampled at 50 Hz),
    # with the slowest motor up to 25 frames and 1725
    for (delay, lag), longest, top in (((MOTOR_DELAY, MOTOR_LAG), 7, 1575), (SLOW_MOTOR, 25, 1725)):
      for end_state, end_fast in ((TorqueCapState.endedFault, False), (TorqueCapState.endedStandby, True), (TorqueCapState.endedCollapse, False)):
        drive, frames, end = self._drive(setting, Eps(Eps.COLLAPSES, delay, lag), end_state, end_fast)
        torques = [f.torque for f in frames[:end]]
        runs = runs_above(torques, TORQUE_CAP_BASE)
        self.assertGreaterEqual(len(runs), 10, (delay, lag))
        self.assertLessEqual(max(runs), longest, (delay, lag))
        self.assertEqual(top, max(abs(t) for t in torques), (delay, lag))
        if (delay, lag) == (MOTOR_DELAY, MOTOR_LAG):
          climb = frames_to(setting, drive.CI.CC.params.STEER_DELTA_UP)
          hold = [abs(t) for t in torques[20 + climb:20 + climb + 50]]  # pegged: about 1400-1550 every 16 frames
          self.assertEqual((1400, 1550), (min(hold), max(hold)))
          crossings = [i for i in range(1, len(hold)) if hold[i] > TORQUE_CAP_BASE >= hold[i - 1]]
          self.assertLessEqual({b - a for a, b in pairwise(crossings)}, {16, 17})
        self._check_common(drive, frames, end, end_state)

  def test_2100_motor_follows(self):
    self._check_follows(2100)

  def test_2100_motor_clips(self):
    self._check_clips(2100)

  def test_2100_motor_collapses(self):
    self._check_collapses(2100)

  def test_3800_motor_follows(self):
    self._check_follows(3800)

  def test_3800_motor_clips(self):
    self._check_clips(3800)

  def test_3800_motor_collapses(self):
    self._check_collapses(3800)

  def test_motor_lost_at_the_limit(self):
    # the motor gives nothing at all from a frame at L: once the reading is low the 350 rule takes the command toward 0 at
    # exactly 25 per frame, every frame, down to 350. That is also the least the panda accepts (beyond the motor + 350 it
    # requires a step of at least max_rate_down toward 0), so the car controller sits on the panda's bound the whole way.
    # Then a release, and a re-engage that stops at 350
    for setting in (2100, 3800):
      drive = Drive(self.safety, Eps(Eps.FOLLOWS), setting)
      params = drive.CI.CC.params
      climb = frames_to(setting, params.STEER_DELTA_UP)
      fall = frames_to(setting - params.STEER_ERROR_MAX, params.STEER_DELTA_DOWN)
      script = [dict(torque=-setting / TORQUE_CAP_BASE) for _ in range(climb + 20)]
      script += [dict(torque=-setting / TORQUE_CAP_BASE, lost=True) for _ in range(fall + 30)]
      script += [dict(torque=-setting / TORQUE_CAP_BASE, lat_active=False)]
      script += [dict(torque=-setting / TORQUE_CAP_BASE) for _ in range(60)]
      torques = [f.torque for f in drive.run(script)]
      self.assertEqual([], drive.blocked, setting)
      lost = climb + 20  # the first frame without the motor
      self.assertEqual([-setting] * 20, torques[lost - 20:lost])
      fall_frames = torques[lost - 1:lost + fall + 30]
      steps = [b - a for a, b in pairwise(fall_frames)]
      # 2 frames until the reading shows the loss, then the whole fall at 25 per frame, then held at the 350 floor
      self.assertEqual([0] * 2 + [params.STEER_DELTA_DOWN] * fall + [0] * 28, steps, setting)
      self.assertEqual(-params.STEER_ERROR_MAX, fall_frames[-1])
      self.assertEqual(Lka(False, 0), drive.frames[lost + fall + 30])  # the release
      self.assertEqual(-params.STEER_ERROR_MAX, min(torques[-40:]))  # the re-engage stops at 350

  def test_random_drives_2100(self):
    self._check_random(2100, random.Random(2100))

  def test_random_drives_3800(self):
    self._check_random(3800, random.Random(3800))

  def _check_random(self, setting: int, rng: random.Random):
    above = cuts = standby = 0
    for _ in range(8):
      script = random_drive(rng, setting, 1500)
      for model in (Eps.FOLLOWS, Eps.CLIPS, Eps.COLLAPSES):
        drive = Drive(self.safety, Eps(model), setting)
        frames = drive.run(script)
        self.assertEqual([], drive.blocked, (setting, model))
        above += sum(abs(f.torque) > TORQUE_CAP_BASE for f in frames)
        cuts += sum(not f.req and f.torque != 0 for f in frames)
        standby += sum(script[i]["state"] == TorqueCapState.endedStandby and script[i - 1]["state"] != TorqueCapState.endedStandby
                       for i in range(1, len(script)))
    # the generator exercised the raise, the cuts and the trips
    self.assertGreater(above, 1000)
    self.assertGreater(cuts, 20)
    self.assertGreater(standby, 0)

  def test_code_0_drives_as_today(self):
    # the setting at 1500: the same drive never goes above 1500, the limit state is never read, and the panda takes it all
    for model in (Eps.FOLLOWS, Eps.CLIPS, Eps.COLLAPSES):
      drive = Drive(self.safety, Eps(model), 1500)
      self.assertIs(drive.CI.CC.params, drive.CI.CC.steer_limits)
      self.assertIsNone(drive.CI.CC.torque_cap_ease)
      params = drive.CI.CC.params
      frames = drive.run(scripted_drive(TORQUE_CAP_BASE, params.STEER_DELTA_UP, params.STEER_DELTA_DOWN, TorqueCapState.endedStandby))
      self.assertEqual([], drive.blocked, model)
      self.assertEqual(TORQUE_CAP_BASE, max(abs(f.torque) for f in frames), model)
      self.assertFalse(drive.CI.CC.torque_cap_ended)


class TestToyotaTorqueCapNegativeControl(unittest.TestCase):
  """The rig can see a mismatch: a panda that holds a lower limit than the car controller blocks the first frame above it."""

  def setUp(self):
    self.safety = libsafety_py.libsafety

  def _first_blocked(self, setting: int, panda_param_sp: int, panda_limit: int):
    drive = Drive(self.safety, Eps(Eps.FOLLOWS), setting, panda_param_sp=panda_param_sp)
    self.assertEqual(panda_limit, self.safety.safety_a.setup.toyota_steer_max)
    frames = drive.run([dict(torque=setting / TORQUE_CAP_BASE) for _ in range(frames_to(setting, drive.CI.CC.params.STEER_DELTA_UP) + 10)])
    first_above = next(i for i, f in enumerate(frames) if abs(f.torque) > panda_limit)
    blocked = sorted({frame for frame, addr, _ in drive.blocked if addr == STEERING_LKA})
    self.assertEqual(first_above, blocked[0], setting)  # every frame up to the panda's limit passed
    self.assertEqual(list(range(first_above, len(frames))), blocked, setting)  # and none above it
    self.assertEqual([], [b for b in drive.blocked if b[1] != STEERING_LKA])

  def test_panda_code_cleared(self):
    for setting in (2100, 3800):
      CI = build_interface(setting)
      self._first_blocked(setting, CI.CP_SP.safetyParam & ~TORQUE_CAP_MASK, TORQUE_CAP_BASE)

  def test_panda_lower_code(self):
    self._first_blocked(3800, CAR_SP | (12 << TORQUE_CAP_SHIFT), 2100)


if __name__ == "__main__":
  unittest.main()
