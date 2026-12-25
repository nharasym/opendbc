"""HL-FEAT(angle-steer): the spring in a closed loop with a hand, a wheel and an EPS position loop.

The spring (opendbc/sunnypilot/car/toyota/angle_steer.py) moves the EPS's target the way the driver pushes. The EPS moves
the wheel there, which changes what the hand pushes with: a loop through the driver's arm. Too much angle per unit of driver
torque and that loop hunts. This test runs the real AngleSteer in that loop over a grid of everything that is not known
about this car in angle mode (how stiff the EPS's position loop is, how long it takes, how stiffly the hand holds) and at
speeds from parking to the highway, and requires that a hand that pushes the wheel off openpilot's line and holds it there
comes to rest, that the wheel ends between openpilot's line and where the hand wants it, and that it goes back to
openpilot's line when the hand lets go.

Under the torque-like hand rule that holds for every case but two, and those two are not the spring: a stiff and slow EPS
(500 units per deg, 0.12 s) under a stiff hand far off the line reaches the measured-torque ceiling inside the firm
tracking window, and comma's wind-down at the ceiling (eps_over) makes its torque saw between about 1280 and 1500. The
test names that case, bounds it (under 0.5 deg of wheel, the request never off) and shows it is the ceiling's doing: with
the ceiling rule cut out the same two cases rest.

Under comma's rule one kind of case cannot come to rest, and the test says so instead of hiding it: a stiff hand that
holds the wheel far off the line. There the EPS pulls until the hand is firm (150), the force is wound down, the wheel
goes to the hand, the hand goes light, 160 ms after its last firm sample the force comes back: a pull-and-fade cycle
around the firm level. It is what "the force fades at a firm push and returns as you ease" does to a hand that does not
ease, and one reason for the torque-like rule. The wheel moves 0.5 to 1.1 deg in that cycle, and the request itself
stays set throughout (it did not before the window was held narrow for as long as the hand counts as firm: see
test_commas_rule_cycle_keeps_the_request).

The review's finding 5 is a test here too: one firm nudge in a curve, then a hand that rests on the wheel. The force
comes back.

The wheel, the EPS and the hand here are NOT a model of this car: nothing of the kind has been measured in angle mode.
They are plain first-order pieces with wide ranges, there to catch a spring that could only work with a soft hand or a
slow EPS. The numbers that are from this car: full EPS torque (1500) holds about 2 m/s2 of lateral acceleration, and a
driver overpowers it with roughly 180 units of driver torque (so a unit of driver torque is worth about 8 of the EPS's).
"""
import itertools
import math
import unittest
from collections import deque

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

  def assertCeilingSawtooth(self, loop: Loop, case):
    """Not at rest under the torque-like rule: only the EPS torque sawing under its ceiling. The hand is firm throughout
    (so the target sits at the firm window's edge and the spring is not moving it), the EPS is stiff enough to reach the
    ceiling inside that window, the request never goes off, every frame with the force wound down is the ceiling rule's,
    the EPS torque stays within 300 of the ceiling, and the wheel moves less than 0.5 deg."""
    _, _, eps_stiffness, _, _, _ = case
    self.assertGreaterEqual(eps_stiffness * A.TRACK_ERROR_FIRM, A.LTA_MAX_MEAS_TORQUE)
    tail = loop.trace[-int(2. / DT):]
    frames = loop.last_frames(2.)
    self.assertTrue(all(out.request for out, _, _ in frames))
    self.assertGreater(min(abs(t[1]) for t in tail), A.DRIVER_FIRM)
    wound = [ceiling for out, _, ceiling in frames if out.wind_down == 0]
    self.assertGreater(len(wound), 5)
    self.assertTrue(all(wound))
    eps = [abs(t[2]) for t in tail]
    self.assertGreaterEqual(max(eps), A.LTA_MAX_MEAS_TORQUE - 1.)
    self.assertGreater(min(eps), A.LTA_MAX_MEAS_TORQUE - 300.)
    wheel_swing, driver_swing = loop.swing(2.)
    self.assertLess(wheel_swing, 0.5)
    self.assertLess(driver_swing, 30.)
    self.assertFalse(loop.rule.fallback)
    # and it is the ceiling rule's doing, not the spring's: the same case with that rule cut out comes to rest
    eps_over = A.eps_over
    A.eps_over = lambda samples: False
    try:
      self.assertTrue(self.held_push(*case).at_rest())
    finally:
      A.eps_over = eps_over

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
    rest = sawtooth = cycles = 0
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
            self.assertCeilingSawtooth(loop, case)
            sawtooth += 1
          else:
            self.assertPullAndFade(loop, case)
            self.assertLess(loop.swing(2.)[0], 1.2)  # what the cycle costs in wheel motion: 0.5 to 1.1 deg
            cycles += 1
          loop.run(6., hand_at=None)      # the hand lets go
          wheel_swing, _ = loop.swing(2.)
          self.assertLess(wheel_swing, REST_WHEEL)
          self.assertAlmostEqual(0., loop.wheel, delta=0.3)
    # of 270 cases per rule: the torque-like rule rests in all but the two ceiling cases, comma's rule in all but 14
    self.assertEqual(540, rest + sawtooth + cycles)
    self.assertLessEqual(sawtooth, 2)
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


if __name__ == "__main__":
  unittest.main()
