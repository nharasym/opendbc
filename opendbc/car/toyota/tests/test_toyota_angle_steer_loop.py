"""HL-FEAT(angle-steer): the spring in a closed loop with a hand, a wheel and an EPS position loop.

The spring (opendbc/sunnypilot/car/toyota/angle_steer.py) moves the EPS's target the way the driver pushes. The EPS moves
the wheel there, which changes what the hand pushes with: a loop through the driver's arm. Too much angle per unit of driver
torque and that loop hunts. This test runs the real AngleSteer in that loop over a grid of everything that is not known
about this car in angle mode (how stiff the EPS's position loop is, how long it takes, how stiffly the hand holds) and at
speeds from parking to the highway, and requires that a hand that pushes the wheel off openpilot's line and holds it there
comes to rest, that the wheel ends between openpilot's line and where the hand wants it, and that it goes back to
openpilot's line when the hand lets go.

Under the torque-like hand rule that holds for every case but eight, and those eight are not the spring: a stiff EPS (500
units per deg) under a stiff hand far off the line comes near the measured-torque ceiling inside the firm tracking window,
and the easing under the ceiling (HL-FEAT(angle-limit), force_lead_max) is a loop of its own through that stiffness: the
torque swings between about 1030 and 1340 and the wheel by up to 0.6 deg. The test names that case, bounds it (the request
never off, the force never wound down) and shows it is the easing's doing: with it cut out the same cases reach the ceiling.
This car's EPS is nothing like that stiff: see TestForceLimit.

Under comma's rule one kind of case cannot come to rest, and the test says so instead of hiding it: a stiff hand that
holds the wheel far off the line. There the EPS pulls until the hand is firm (150), the force is wound down, the wheel
goes to the hand, the hand goes light, 160 ms after its last firm sample the force comes back: a pull-and-fade cycle
around the firm level. It is what "the force fades at a firm push and returns as you ease" does to a hand that does not
ease, and one reason for the torque-like rule. The wheel moves 0.5 to 1.1 deg in that cycle, and the request itself
stays set throughout (it did not before the window was held narrow for as long as the hand counts as firm: see
test_commas_rule_cycle_keeps_the_request).

The review's finding 5 is a test here too: one firm nudge in a curve, then a hand that rests on the wheel. The force
comes back.

TestForceLimit is the other half (HL-FEAT(angle-limit)): the ceiling itself, in a curve that needs more force than it
allows, against an EPS built from the first angle drive (2026-12-26). That EPS builds force at a rate that depends on how
far the target is ahead, and once it is told to wind down it sheds force for half a second whatever it is told next. The
old rule, which wound down at the first sample beyond the ceiling, is in there as the negative control: it saws.

The wheel, the EPS and the hand of the spring's loop are NOT a model of this car: it was written before any drive in angle mode.
They are plain first-order pieces with wide ranges, there to catch a spring that could only work with a soft hand or a
slow EPS. The numbers that are from this car: full EPS torque (1500) holds about 2 m/s2 of lateral acceleration, and a
driver overpowers it with roughly 180 units of driver torque (so a unit of driver torque is worth about 8 of the EPS's).
"""
import itertools
import math
import random
import unittest
from collections import deque

import numpy as np

from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import ToyotaFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.toyota import angle_steer as A

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
DT = 0.002           # s, the plant's step
LTA_EVERY = int(A.DT_LTA / DT)
EPS_MAX = 2000.      # scaled units, about what an EPS in angle mode reaches
EPS_RAMP = 1200.     # units/s, the EPS's own torque rate in angle mode (comma: 1000 up, 1500 down)
DRIVER_GAIN = 8.     # EPS units of rack force per unit of driver torque (with the power assist)
FULL_LAT_ACCEL = 2.  # m/s2 held by 1500 units
REST_WHEEL = 0.3     # deg and
REST_DRIVER = 15.    # driver torque units, peak to peak over 2 s: at rest


def car_params():
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, {i: {} for i in range(7)}, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  return CP


class Loop:
  def __init__(self, CP, VM, torque_feel, v, eps_stiffness, eps_delay, hand_stiffness, wheel_tau=0.15):
    self.rule = A.AngleSteer(CP, torque_feel)
    self.v = v
    # the road's pull back to center, EPS units per deg: 1500 units hold FULL_LAT_ACCEL
    deg_per_lat_accel = math.degrees(VM.get_steer_from_curvature(1. / max(v, 1.) ** 2, max(v, 1.), 0.))
    self.road = A.LTA_MAX_MEAS_TORQUE / (FULL_LAT_ACCEL * deg_per_lat_accel)
    self.damping = max(self.road, 20.) * wheel_tau  # EPS units per deg/s
    self.eps_stiffness = eps_stiffness                # EPS units per deg of position error
    self.hand_stiffness = hand_stiffness              # driver torque units per deg
    self.commands = deque([(0., False, 0)] * (int(eps_delay / A.DT_LTA) + 1), maxlen=int(eps_delay / A.DT_LTA) + 1)
    self.wheel = 0.
    self.rate = 0.
    self.eps = 0.
    self.driver = 0.
    self.hand_at: float | None = None  # where the hand holds the wheel, None = off the wheel
    self.trace: list[tuple[float, float, float, bool]] = []
    # per STEERING_LTA frame: what the rule sent, whether the hand counted as firm, whether the EPS torque was at its ceiling
    self.frames: list[tuple[A.AngleSteerOut, bool, bool]] = []
    self.t = 0.

  def run(self, seconds, hand_at="same", desired=0.):
    if hand_at != "same":
      self.hand_at = hand_at
    for i in range(int(seconds / DT)):
      # the hand: a spring to where it wants the wheel, limited like an arm, felt by the torque sensor 20 ms later
      want = 0. if self.hand_at is None else max(-450., min(450., self.hand_stiffness * (self.hand_at - self.wheel)))
      self.driver += (want - self.driver) * DT / 0.02
      self.t += DT
      if i % LTA_EVERY == 0:
        out = self.rule.update(True, desired, self.wheel, self.rate, self.v, self.driver, self.eps, False)
        self.commands.append((out.angle, out.request, out.wind_down))
        self.frames.append((out, A.firm_hand(self.rule.driver_samples), A.eps_over(self.rule.eps_samples)))
      angle, request, wind_down = self.commands[0]
      # the EPS: torque toward the commanded angle, at its own rate; wound down or released, it lets go
      want = max(-EPS_MAX, min(EPS_MAX, self.eps_stiffness * (angle - self.wheel))) if request and wind_down else 0.
      ramp = (EPS_RAMP if request else 15000.) * DT
      self.eps += max(-ramp, min(ramp, want - self.eps))
      # the wheel: pushed by the EPS and the hand, pulled back by the road
      self.rate = (self.eps + DRIVER_GAIN * self.driver - self.road * self.wheel) / self.damping
      self.wheel += self.rate * DT
      self.trace.append((self.wheel, self.driver, self.eps, request))

  def swing(self, seconds) -> tuple[float, float]:
    """Peak to peak of the wheel angle and of the driver torque over the last `seconds`."""
    tail = self.trace[-int(seconds / DT):]
    wheel = [t[0] for t in tail]
    driver = [t[1] for t in tail]
    return max(wheel) - min(wheel), max(driver) - min(driver)

  def at_rest(self) -> bool:
    wheel_swing, driver_swing = self.swing(2.)
    return wheel_swing < REST_WHEEL and driver_swing < REST_DRIVER

  def last_frames(self, seconds) -> list[tuple[A.AngleSteerOut, bool, bool]]:
    return self.frames[-int(seconds / A.DT_LTA):]


def runs(flags: list[bool]) -> list[int]:
  """Lengths of the runs of True that begin and end inside the list."""
  out, n, inside = [], 0, False
  for a, b in zip(flags, flags[1:], strict=False):
    if not a and b:
      inside, n = True, 0
    if b and inside:
      n += 1
    if a and not b and inside:
      out.append(n)
      inside = False
  return out


class TestSpringLoop(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.CP = car_params()
    cls.VM = VehicleModel(cls.CP)

  def grid(self):
    return itertools.product((False, True), (3., 8., 15., 22., 33.), (40., 150., 500.), (0.04, 0.12), (4., 15., 60.))

  def held_push(self, torque_feel, v, eps_stiffness, eps_delay, hand_stiffness, push) -> Loop:
    loop = Loop(self.CP, self.VM, torque_feel, v, eps_stiffness, eps_delay, hand_stiffness)
    loop.run(2.)                    # openpilot holds its line, no hand
    self.assertAlmostEqual(0., loop.wheel, delta=0.05)
    loop.run(8., hand_at=push)      # the hand wants the wheel `push` deg off the line and holds
    return loop

  def assertEasingCycle(self, loop: Loop, case):
    """Not at rest under the torque-like rule: only the easing under the ceiling, through an EPS stiff enough to come near
    the ceiling inside the firm window. The request never goes off, the force is never wound down and stays between 60 % of
    the ceiling and the ceiling, and the wheel moves less than 0.7 deg."""
    _, _, eps_stiffness, _, _, _ = case
    self.assertGreaterEqual(eps_stiffness * A.TRACK_ERROR_FIRM, A.LTA_MAX_MEAS_TORQUE)
    self.assertTrue(all(out.request and out.wind_down == 100 for out, _, _ in loop.last_frames(2.)))
    eps = [abs(t[2]) for t in loop.trace[-int(2. / DT):]]
    self.assertLess(max(eps), A.LTA_MAX_MEAS_TORQUE)
    self.assertGreater(min(eps), 0.6 * A.LTA_MAX_MEAS_TORQUE)
    wheel_swing, driver_swing = loop.swing(2.)
    self.assertLess(wheel_swing, 0.7)
    self.assertLess(driver_swing, 40.)
    self.assertFalse(loop.rule.fallback)
    # and it is the easing's doing, not the spring's: without it the force of the same case goes on toward the ceiling
    force_lead_max = A.force_lead_max
    A.force_lead_max = lambda samples, ceiling: (A.TRACK_ERROR_MAX, A.TRACK_ERROR_MAX)
    try:
      without = self.held_push(*case)
      self.assertGreater(max(abs(t[2]) for t in without.trace[-int(2. / DT):]), max(max(eps), A.LTA_MAX_MEAS_TORQUE - 100.))
    finally:
      A.force_lead_max = force_lead_max

  def assertPullAndFade(self, loop: Loop, case):
    """Not at rest under comma's rule: a stiff hand far off the line, and the force cycling at the firm level. The hand
    does go firm, the force is wound down for it (never for less than the rule's own hold), and comes back in between."""
    _, _, _, _, hand_stiffness, push = case
    self.assertGreaterEqual(abs(push) * hand_stiffness, 2 * A.DRIVER_FIRM)
    tail = loop.trace[-int(4. / DT):]
    frames = loop.last_frames(4.)
    self.assertGreaterEqual(max(abs(t[1]) for t in tail), A.DRIVER_FIRM)
    self.assertLess(min(abs(t[1]) for t in tail), A.DRIVER_FIRM)
    wound_for_the_hand = [out.request and out.wind_down == 0 and firm for out, firm, _ in frames]
    full = [out.request and out.wind_down == 100 for out, _, _ in frames]
    self.assertGreater(sum(wound_for_the_hand), 0)
    self.assertGreater(sum(full), 0)
    self.assertGreaterEqual(min(runs([out.wind_down == 0 for out, _, _ in frames]), default=A.HOLD_FRAMES), A.HOLD_FRAMES)
    self.assertFalse(loop.rule.fallback)

  def test_a_held_push_comes_to_rest(self):
    rest = eased = cycles = 0
    for torque_feel, v, eps_stiffness, eps_delay, hand_stiffness in self.grid():
      for push in (2., 6., -12.):
        case = (torque_feel, v, eps_stiffness, eps_delay, hand_stiffness, push)
        with self.subTest(torque_feel=torque_feel, v=v, eps_stiffness=eps_stiffness, eps_delay=eps_delay,
                          hand_stiffness=hand_stiffness, push=push):
          loop = self.held_push(*case)
          # between openpilot's line and where the hand wants it, on the hand's side
          self.assertGreaterEqual(loop.wheel * math.copysign(1., push), -0.05)
          self.assertLessEqual(abs(loop.wheel), abs(push) + 0.05)
          if torque_feel:
            # once the hand holds the wheel there (the last 6 of its 8 s; getting there the plant's wheel can turn fast
            # enough at parking speed for the fast-wheel release), the torque-like rule never drops the request
            self.assertTrue(all(out.request for out, _, _ in loop.last_frames(6.)))
          if loop.at_rest():
            rest += 1
          elif torque_feel:
            self.assertEasingCycle(loop, case)
            eased += 1
          else:
            self.assertPullAndFade(loop, case)
            self.assertLess(loop.swing(2.)[0], 1.2)  # what the cycle costs in wheel motion: 0.5 to 1.1 deg
            cycles += 1
          loop.run(6., hand_at=None)      # the hand lets go
          wheel_swing, _ = loop.swing(2.)
          self.assertLess(wheel_swing, REST_WHEEL)
          self.assertAlmostEqual(0., loop.wheel, delta=0.3)
    # of 270 cases per rule: the torque-like rule rests in all but the eight stiff-EPS cases, comma's rule in all but 14
    self.assertEqual(540, rest + eased + cycles)
    self.assertLessEqual(eased, 8)
    self.assertLessEqual(cycles, 14)

  def test_commas_rule_cycle_keeps_the_request(self):
    # under comma's rule "the request stays, the force goes": in the pull-and-fade cycle the hand hovers around 150 (it
    # touches firm, eases to 120-140 while the force is away), and the request is never dropped, in any of the stiff-hand
    # cases. (It was, before the window was held at TRACK_ERROR_FIRM while the hand counts as firm: in 8 of the 14
    # cycling cases the request was off for a quarter to a half of the time and the wheel swung up to 3.1 deg.)
    cycling = 0
    for torque_feel, v, eps_stiffness, eps_delay, hand_stiffness in self.grid():
      if not torque_feel and hand_stiffness == 60.:
        for push in (6., -12.):
          loop = self.held_push(torque_feel, v, eps_stiffness, eps_delay, hand_stiffness, push)
          self.assertTrue(all(out.request for out, _, _ in loop.last_frames(6.)), (v, eps_stiffness, eps_delay, push))
          cycling += not loop.at_rest()
    self.assertGreater(cycling, 5)

  def nudge_in_a_curve(self, v, eps_stiffness, hand_stiffness, rest_offset=0.):
    """openpilot holds a curve (8 deg). The hand rests on the wheel where the wheel is, gives one firm 0.3 s nudge 4 deg
    further, and goes back to resting `rest_offset` deg from where the wheel was, for 10 s."""
    loop = Loop(self.CP, self.VM, False, v, eps_stiffness, 0.04, hand_stiffness)
    loop.run(4., desired=8.)                         # no hand: the EPS carries the curve
    wheel, eps = loop.wheel, loop.eps
    loop.run(1., hand_at=wheel, desired=8.)
    loop.run(0.3, hand_at=wheel + 4., desired=8.)
    peak = max(abs(t[1]) for t in loop.trace[-int(0.3 / DT):])
    loop.run(10., hand_at=wheel + rest_offset, desired=8.)
    return loop, wheel, eps, peak

  def test_a_nudge_in_a_curve_gets_the_force_back(self):
    # the review's finding 5, in its own plant: comma's rule, a 30 m/s curve, a hand resting on the wheel, one 0.3 s nudge
    # that peaks at 166, the hand back where it was. Before, the force never came back (the hand then carried the curve
    # with 90 units, which kept it over the old return level of 80): EPS torque 0, wheel at 4.6 deg instead of 6.1. Now
    # the EPS carries the curve again as before the nudge, in every case of the review's grid
    firm_nudges = 0
    for v, eps_stiffness, hand_stiffness in itertools.product((15., 22., 30.), (150., 500.), (15., 30., 60.)):
      with self.subTest(v=v, eps_stiffness=eps_stiffness, hand_stiffness=hand_stiffness):
        loop, wheel, eps, peak = self.nudge_in_a_curve(v, eps_stiffness, hand_stiffness)
        firm_nudges += peak >= A.DRIVER_FIRM
        tail = loop.trace[-int(2. / DT):]
        self.assertGreater(eps, 300.)
        self.assertAlmostEqual(eps, sum(t[2] for t in tail) / len(tail), delta=0.02 * eps)
        self.assertAlmostEqual(wheel, sum(t[0] for t in tail) / len(tail), delta=0.05)
        self.assertLess(max(abs(t[1]) for t in tail), 10.)
        self.assertTrue(all(out.request and out.wind_down == 100 for out, _, _ in loop.last_frames(8.)))
        self.assertTrue(all(out.request for out, _, _ in loop.last_frames(10.3)))
    self.assertGreaterEqual(firm_nudges, 3)
    loop, _, _, peak = self.nudge_in_a_curve(30., 500., 60.)  # the review's failing case
    self.assertAlmostEqual(166., peak, delta=2.)

  def test_a_hand_resting_at_90_after_a_nudge_has_the_force(self):
    # the same nudge, and afterwards the hand does not go back to where the wheel was: it rests against the assist with
    # about 90 units (between the old return level of 80 and firm), for good. Full force all the way from 160 ms after
    # the nudge's last firm sample, and the EPS works against that hand
    loop, wheel, eps, peak = self.nudge_in_a_curve(30., 500., 60., rest_offset=2.8)
    self.assertGreaterEqual(peak, A.DRIVER_FIRM)
    tail = loop.trace[-int(2. / DT):]
    resting = sum(t[1] for t in tail) / len(tail)
    self.assertTrue(85. < resting < 100., resting)
    self.assertTrue(all(out.request and out.wind_down == 100 for out, _, _ in loop.last_frames(9.5)))
    self.assertGreater(sum(t[2] for t in tail) / len(tail), 100.)
    self.assertTrue(loop.at_rest())

  def test_the_spring_gives(self):
    # with the spring the same held push ends further toward the hand than it would against a fixed target, as long as the
    # hand is past the deadzone: that is what the spring is for
    for v, hand_stiffness in itertools.product((8., 22., 33.), (15., 60.)):
      with self.subTest(v=v, hand_stiffness=hand_stiffness):
        soft = Loop(self.CP, self.VM, True, v, 150., 0.04, hand_stiffness)
        soft.run(1.)
        soft.run(8., hand_at=6.)
        hard = Loop(self.CP, self.VM, True, v, 150., 0.04, hand_stiffness)
        hard.rule.driver_filter.update = lambda x: None  # the same loop with the spring cut out: the filter stays at 0
        hard.run(1.)
        hard.run(8., hand_at=6.)
        if abs(soft.driver) > A.DRIVER_DEADZONE + 5:
          self.assertGreater(soft.wheel, hard.wheel)
          self.assertLess(abs(soft.driver), abs(hard.driver))


# HL-FEAT(angle-limit): the EPS of the first angle drive (2026-12-26, routes 1e8 and 1e9, 62 minutes of steering)
# units/s of force against deg of target ahead of the wheel: medians of the logged force rate, light hand, above 10 mph
RATE_LEAD = (0., 0.15, 0.45, 0.8, 1.25, 2.5, 3.5, 4.5, 6.)
RATE = (-40., 0., 200., 260., 380., 600., 750., 1000., 1250.)
RATE_DECAY = 0.2           # 1/s: the more force there is, the slower it grows
RATE_MAX = 2200.           # units/s, the most seen
WIND_DOWN_RATE = 1650.     # units/s down once wound down (1584 to 1771 in the four wind-downs)
WIND_DOWN_AFTER = 0.52     # s it goes on after full force is asked for again (0.46 to 0.58)
# what the road did to the logged force in the roughest seconds of that drive (light hand, above 29 mph): the difference to its
# own 0.2 s median, one value per 50 Hz sensor sample. Eight stretches of 1.2 s, each around a bump
ROUGH_ROAD = (
  -18, 60, 295, 0, 0, -223, 787, -333, -423, 60, -5, 79, -31, 91, -55, -79, 155, 55, -282, 0, 24, 7, -60, -364, 309, -282, 145, -569, 301, -412,
  -169, 116, 174, 28, 0, 52, -50, -22, -88, 220, -160, 427, 0, -39, -73, 557, -64, -64, 241, -8, 0, 40, 265, -60, 266, -109, 0, 357, 357, 231,
  -115, 28, -44, -49, 95, 19, 56, 56, -193, -32, 20, 32, 0, -396, -593, 836, -69, -31, 0, 162, -5, 110, 4, 34, 0, -99, -41, -125, 107, -23,
  31, 12, 69, 54, -40, 4, 0, -36, 0, -119, -45, 138, -26, -26, 34, 118, 206, 26, -174, -158, 0, 0, 107, 77, -51, -134, -93, 69, 0, -65,
  -62, 163, -18, 23, -35, -50, 0, 43, 43, 79, 55, -69, -161, -57, 0, 7, 40, 9, 68, -169, 23, -20, 50, -23, 0, -23, 18, -31, 13, 0,
  169, -12, -161, 145, -13, 130, -10, 3, -3, 49, 101, -211, -225, 388, -233, 690, 0, 120, -206, 81, 0, -72, 53, -45, 117, -1, 52, -64, 202, -75,
  59, -274, 7, -34, -98, 37, 66, -256, 0, 96, 38, -169, 81, 0, 0, 0, -85, -223, 45, -126, -18, 51, 108, 12, -124, -12, 134, -112, -142, 67,
  58, -169, -113, 280, 87, -147, 36, 1, 0, -144, 369, -36, -19, 0, 231, -27, 19, -2, 77, -80, -4, 3, -54, 642, 2, 167, -146, -17, 11, -22,
  -88, 589, 0, 156, -70, 0, -81, 55, 235, -24, 159, -42, -216, 387, 21, 149, -15, 384, -20, -19, -34, 19, -289, 81, 458, -56, -239, 63, -9, 0,
  165, 269, 0, -124, -23, -26, 5, 5, 106, -121, -5, 55, 0, 42, -238, -169, 11, 41, 41, -128, -163, 23, 115, -109, 82, -104, 23, 263, -149, -107,
  0, 208, 253, -434, -103, 183, -230, -185, 45, 223, 34, 42, -546, -6, 173, -23, 0, -1, 6, 54, -51, -111, 109, 137, -145, 208, -137, -112, 107, 215,
  174, 4, -63, -15, 0, 353, -11, 26, -245, -17, 388, -222, 0, 124, -82, -184, 35, -53, -219, 37, 0, 80, 36, -9, -75, 239, 239, -433, 0, -98,
  81, 17, 35, -49, 0, -239, 630, -353, -6, 0, 125, 6, -11, 69, -34, -8, 40, 0, -31, 8, 8, 77, -16, 0, -23, -73, -176, 45, 47, 0,
  0, 104, -20, 0, 95, -116, -39, -29, 33, 0, -329, 57, 29, -46, -36, 26, 50, -69, 46, -91, 133, -47, 72, -59, -274, 1, 0, -242, 35, 50,
  87, -248, -157, -199, 116, 153, 0, 31, -13, -47, 51, 9, -56, 0, 59, -100, -233, 1, 306, -212, 333, -316, 191, -148, 35, -9, 0, -38, 231, -140,
  199, 272, -189, -274, 0, 310, -147, 139, 169, -181, 0, 82, -115, -111, -178, 185, 45, -77, 342, 112, 125, -182, -15, -28, 92, 36, -12, 0, -257, 525,
)


class CurveLoop:
  """The rules in a curve, no hand: openpilot asks for the wheel angle at which the road pushes back with `need` units, which
  may be more than the ceiling allows."""

  def __init__(self, CP, VM, ceiling, v, strength, delay, noise, need, seed=1):
    self.rule = A.AngleSteer(CP, False, ceiling)
    self.v, self.strength, self.noise = v, strength, noise
    self.road = A.LTA_MAX_MEAS_TORQUE / (FULL_LAT_ACCEL * math.degrees(VM.get_steer_from_curvature(1. / v ** 2, v, 0.)))
    self.damping = max(self.road, 20.) * 0.15
    self.want = need / self.road
    self.commands = deque([(0., False, 0)] * (int(delay / A.DT_LTA) + 1), maxlen=int(delay / A.DT_LTA) + 1)
    self.random = random.Random(seed)
    self.eps = self.wheel = self.rate = self.falling = 0.
    self.trace: list[float] = []            # the EPS's force, every DT
    self.sent: list[A.AngleSteerOut] = []

  def run(self, seconds):
    seen = 0.
    for i in range(int(seconds / DT)):
      if i % 10 == 0:                       # a 50 Hz sensor sample and a STEERING_LTA frame
        road = self.noise[i // 10 % len(self.noise)] if isinstance(self.noise, tuple) else self.random.gauss(0., self.noise)
        seen = self.eps + road
        out = self.rule.update(True, self.want * min(i * DT / 3., 1.), round(self.wheel / 0.0573) * 0.0573, self.rate, self.v, 0., seen, False)
        self.commands.append((out.angle, out.request, out.wind_down))
        self.sent.append(out)
      elif i % 5 == 0:
        self.rule.observe(0., seen)
      angle, request, wind_down = self.commands[0]
      ahead = angle - self.wheel
      if not wind_down:
        self.falling = WIND_DOWN_AFTER
      side = math.copysign(1., self.eps)
      if not request or self.falling > 0.:
        change = -WIND_DOWN_RATE * side if abs(self.eps) > 10. else 0.
        self.falling = max(self.falling - DT, 0.)
      else:
        built = float(np.interp(abs(ahead), RATE_LEAD, RATE))
        change = self.strength * built * (math.copysign(1., ahead) if built > 0. else side) - RATE_DECAY * self.eps
      self.eps += max(-RATE_MAX, min(RATE_MAX, change)) * DT
      self.rate = (self.eps - self.road * self.wheel) / self.damping
      self.wheel += self.rate * DT
      self.trace.append(self.eps)
    return self


def first_sample_winds_down(samples, ceiling=A.LTA_MAX_MEAS_TORQUE) -> bool:
  """The ceiling rule of the first drive's build, for the negative control: every touch winds down for three frames."""
  return any(abs(x) > ceiling - 0.5 for x in list(samples)[-6:])


class TestForceLimit(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.CP = car_params()
    cls.VM = VehicleModel(cls.CP)

  def curve(self, ceiling, v, strength, delay, noise, more, seed=1, sign=1.) -> CurveLoop:
    return CurveLoop(self.CP, self.VM, ceiling, v, strength, delay, noise, sign * more * ceiling, seed).run(12.)

  def test_a_curve_that_needs_more_than_the_limit(self):
    # 27 mph to interstate speed (slower, a quarter turn of the wheel, the most this mode asks for, holds less than the higher
    # limits), an EPS from 0.6 to 1.5 times as strong as the logged one, up to 0.2 s slow, a smooth road, twice its noise, and
    # the roughest seconds of the first drive again and again, curves 15 and 60 % beyond the limit: the force comes up, stays,
    # and is never wound down
    shares = []
    for ceiling in (1500, 1750, 2250):
      for v, strength, delay, noise, more in itertools.product((12., 16., 31.), (0.6, 1., 1.5), (0.04, 0.12, 0.2), (30., 60., ROUGH_ROAD), (1.15, 1.6)):
        with self.subTest(ceiling=ceiling, v=v, strength=strength, delay=delay, noise="rough" if noise is ROUGH_ROAD else noise, more=more):
          loop = self.curve(ceiling, v, strength, delay, noise, more)
          self.assertTrue(all(out.request and out.wind_down == 100 for out in loop.sent[A.ENGAGE_IDLE_FRAMES:]))
          self.assertLess(max(loop.trace), ceiling + 20.)
          steady = loop.trace[int(8. / DT):]
          # what it has reached it keeps
          self.assertGreater(min(steady), 0.8 * max(steady))
          shares.append(sum(steady) / len(steady) / ceiling)
          if strength >= 1.:
            self.assertGreater(shares[-1], 0.78)
    self.assertGreater(sum(shares) / len(shares), 0.85)

  def test_a_bump_in_a_held_curve_costs_nothing(self):
    # the review of r114, finding 1: a rule that takes a touch for a pothole's because the force was well under the ceiling just
    # before it, or is just after, brings the half-second drop back at every bump. The negative control is that rule
    def fast_touch_winds_down(samples, ceiling=A.LTA_MAX_MEAS_TORQUE):
      samples = list(samples)
      for i in range(max(len(samples) - 16, 0), len(samples)):
        if abs(samples[i]) >= ceiling:
          side = math.copysign(1., samples[i])
          if any(x * side < ceiling - 400. for x in samples[max(i - 6, 0):i]) or any(x * side < ceiling - 500. for x in samples[i + 1:]):
            return True
      return False

    eps_over = A.eps_over
    drops = {}
    for name, rule in (("ours", eps_over), ("control", fast_touch_winds_down)):
      A.eps_over = rule
      try:
        drops[name] = 0
        for v in (12., 16., 31.):
          loop = CurveLoop(self.CP, self.VM, 1500, v, 1., 0.12, ROUGH_ROAD, 2100.).run(24.)
          drops[name] += sum(a.wind_down == 100 and b.wind_down == 0 for a, b in zip(loop.sent, loop.sent[1:], strict=False))
          if name == "ours":
            self.assertGreater(min(loop.trace[int(8. / DT):]), 1050.)
      finally:
        A.eps_over = eps_over
    self.assertEqual(0, drops["ours"])
    self.assertGreater(drops["control"], 3)

  def test_it_works_to_both_sides(self):
    left, right = (self.curve(1500, 16., 1., 0.12, 0., 1.4, sign=sign) for sign in (1., -1.))
    self.assertGreater(min(left.trace[int(8. / DT):]), 1200.)
    for a, b in zip(left.trace, right.trace, strict=True):
      self.assertAlmostEqual(a, -b, delta=1e-6)

  def test_the_first_drives_rule_saws(self):
    # the negative control, and what happened on 2026-12-26: winding down at the first sample beyond the ceiling, without
    # the easing. The force falls to under half of the limit again and again and averages well under what the easing holds
    eps_over, force_lead_max = A.eps_over, A.force_lead_max
    for v in (16., 31.):
      eased = self.curve(1500, v, 1., 0.1, 30., 1.4).trace[int(4. / DT):]
      A.eps_over = first_sample_winds_down
      A.force_lead_max = lambda samples, ceiling: (A.TRACK_ERROR_MAX, A.TRACK_ERROR_MAX)
      try:
        loop = self.curve(1500, v, 1., 0.1, 30., 1.4)
      finally:
        A.eps_over, A.force_lead_max = eps_over, force_lead_max
      sawing = loop.trace[int(4. / DT):]
      self.assertLess(min(sawing), 750.)
      self.assertGreater(min(eased), 1200.)
      self.assertGreater(sum(eased), 1.2 * sum(sawing))
      self.assertGreater(sum(a.wind_down == 100 and b.wind_down == 0 for a, b in zip(loop.sent, loop.sent[1:], strict=False)), 4)

  def test_a_curve_under_the_limit_is_steered_as_before(self):
    # two thirds of the limit: the wheel goes where it goes without the easing, all the way through the curve
    force_lead_max = A.force_lead_max
    for v, strength in itertools.product((8., 16., 31.), (0.6, 1., 1.5)):
      with self.subTest(v=v, strength=strength):
        eased = self.curve(1500, v, strength, 0.12, 0., 0.67)
        A.force_lead_max = lambda samples, ceiling: (A.TRACK_ERROR_MAX, A.TRACK_ERROR_MAX)
        try:
          before = self.curve(1500, v, strength, 0.12, 0., 0.67)
        finally:
          A.force_lead_max = force_lead_max
        self.assertGreater(before.wheel, 0.8 * before.want)
        self.assertEqual(before.sent, eased.sent)

  def test_a_higher_limit_gives_more(self):
    for v in (12., 16., 31.):
      means = []
      for ceiling in (1500, 1750, 2050):
        loop = CurveLoop(self.CP, self.VM, ceiling, v, 1., 0.12, 30., 2600.).run(12.)
        steady = loop.trace[int(8. / DT):]
        means.append(sum(steady) / len(steady))
      self.assertGreater(means[1], means[0] + 120.)
      self.assertGreater(means[2], means[1] + 120.)


if __name__ == "__main__":
  unittest.main()
