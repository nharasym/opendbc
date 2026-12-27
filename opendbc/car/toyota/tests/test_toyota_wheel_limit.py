"""HL-FEAT(wheel-limit): the wheel limit of Angle Steering (ToyotaAngleSteeringWheel) on the car side: the latch and its bits, what
a running request may do beyond 95 deg and what ends that for the drive, and the frames the car controller sends. The panda's side
is in opendbc/safety/tests/test_toyota_angle_steer.py, the two together in test_toyota_angle_steer_lockstep.py."""
import unittest

from opendbc.car.toyota.carstate import PERM_STEER_FAULTS, TEMP_STEER_FAULTS
from opendbc.car.toyota.tests.test_toyota_angle_steer import ACTIVE, ANGLE_UNIT, FEEL, ON, STANDBY, Car, Rig, build
from opendbc.sunnypilot.car.toyota import angle_limit, wheel_limit
from opendbc.sunnypilot.car.toyota import angle_steer as A
from opendbc.sunnypilot.car.toyota.torque_cap import torque_cap_from_safety_param
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP

KEY = "ToyotaAngleSteeringWheel"
LIMITS = (95, 105, 115, 125, 135, 145, 155, 165)


def corner(limit=135, ask=150., measured=None, v=5., eps_state=ACTIVE) -> Rig:
  """A rig in a tight corner: the request began near straight ahead and the wheel followed it as far as it may go."""
  _, CP, _ = build()
  r = Rig(engaged=False)
  r.rule = A.AngleSteer(CP, False, 1500, limit) if limit > 95 else A.AngleSteer(CP, False)
  r.step(A.ENGAGE_IDLE_FRAMES, v=v, eps_state=eps_state)
  r.follow(400, desired=ask)
  return r


class TestLatch(unittest.TestCase):
  def test_codes(self):
    self.assertEqual(list(range(8)), [wheel_limit.wheel_limit_code(x) for x in LIMITS])
    self.assertEqual(list(range(8)), [wheel_limit.wheel_limit_code(str(x)) for x in LIMITS])
    self.assertEqual(1, wheel_limit.wheel_limit_code(b"105"))
    for value in (None, "", "off", True, False, 0, 94, 96, 100, 110, 166, 175, 1050, -105, "-105", "105.0", 105., "\u00b2", "1e2"):
      self.assertEqual(0, wheel_limit.wheel_limit_code(value), repr(value))

  def test_latched_only_with_angle_steering_and_without_the_torque_like_feel(self):
    for limit in LIMITS:
      for stored in (str(limit), limit):
        self.assertEqual(limit, wheel_limit.latched_wheel_limit(build(settings={**ON, KEY: stored})[2]))
        self.assertEqual(95, wheel_limit.latched_wheel_limit(build(settings={**FEEL, KEY: stored})[2]))
        self.assertEqual(95, wheel_limit.latched_wheel_limit(build(settings={KEY: stored})[2]))
    self.assertEqual(95, wheel_limit.latched_wheel_limit(build(settings=ON)[2]))

  def test_off_leaves_every_bit_as_it_was(self):
    for settings in ({}, ON, FEEL, {**ON, "ToyotaAngleSteeringForce": "2000"}, {"ToyotaSteerTorqueMax": "2100"}):
      plain = build(settings=settings)[2]
      for stored in ("95", "100", "", "nonsense"):
        CP_SP = build(settings={**settings, KEY: stored})[2]
        self.assertEqual((plain.flags, plain.safetyParam), (CP_SP.flags, CP_SP.safetyParam))
    # and a torque or a torque-like drive never carries it, whatever is stored
    for settings in ({}, {"ToyotaSteerTorqueMax": "3800"}, FEEL):
      self.assertEqual(build(settings=settings)[2].safetyParam, build(settings={**settings, KEY: "165"})[2].safetyParam)

  def test_shares_its_bits_with_nothing_an_angle_drive_uses(self):
    self.assertEqual(0x1840, wheel_limit.WHEEL_LIMIT_MASK)
    self.assertEqual(wheel_limit.WHEEL_LIMIT_MASK, wheel_limit.wheel_limit_param(7))
    self.assertEqual(0, wheel_limit.WHEEL_LIMIT_MASK & angle_limit.ANGLE_LIMIT_MASK)
    others = {"ToyotaStandstillBrakeHold": "1", "ToyotaLowSetSpeed": "1", "ToyotaLowSetSpeedDash": "1", "ToyotaEnhancedBsm": "1",
              "ToyotaSteerTorqueMax": "3800"}
    plain = build(settings={**ON, **others})[2].safetyParam
    self.assertEqual(0, plain & (wheel_limit.WHEEL_LIMIT_MASK | angle_limit.ANGLE_LIMIT_MASK))  # nothing else is there with the switch on
    for limit in LIMITS:
      for force in range(1500, 2251, 50):
        CarInterface, CP, CP_SP = build(settings={**ON, **others, KEY: str(limit), "ToyotaAngleSteeringForce": str(force)})
        self.assertEqual((limit, force), (wheel_limit.latched_wheel_limit(CP_SP), angle_limit.latched_angle_limit(CP_SP)))
        self.assertEqual(plain, CP_SP.safetyParam & ~(wheel_limit.WHEEL_LIMIT_MASK | angle_limit.ANGLE_LIMIT_MASK))
        self.assertLess(CP_SP.safetyParam, 2 ** 15)  # Int16
    # with Torque-Like Feel latched the bits mean nothing, even ones the latch would never have put there (the panda holds the same)
    feel = build(settings=FEEL)[2]
    feel.safetyParam |= wheel_limit.WHEEL_LIMIT_MASK
    self.assertEqual(95, wheel_limit.latched_wheel_limit(feel))
    CC = CarInterface(CP, CP_SP).CC
    self.assertEqual((165., 2250, 1500), (CC.angle_steer.target_max, CC.angle_steer.max_meas_torque, CC.torque_cap))
    # on a torque-steered drive two of the three are the torque limit's and one the dash speed's, as before
    CP_SP = build(settings={"ToyotaSteerTorqueMax": "3800", KEY: "165"})[2]
    self.assertEqual((3800, 95), (torque_cap_from_safety_param(CP_SP.safetyParam), wheel_limit.latched_wheel_limit(CP_SP)))
    self.assertEqual(0x40, ToyotaSafetyFlagsSP.DASH_SPEED)


class TestRules(unittest.TestCase):
  def test_at_95_the_numbers_are_the_modules_own(self):
    _, CP, _ = build()
    for rule in (A.AngleSteer(CP, False), A.AngleSteer(CP, False, 1500, 95)):
      self.assertEqual((93.0, 94.9461, 94.9, False), (rule.target_max, rule.angle_max, rule.window_out, rule.wheel_raised))
    r = corner(95)
    self.assertAlmostEqual(93.0, r.measured)

  def test_a_running_request_goes_to_the_limit_and_no_further(self):
    for limit in LIMITS[1:]:
      for sign in (1, -1):
        r = corner(limit, sign * 200.)
        self.assertAlmostEqual(sign * limit, r.measured)
        self.assertTrue(r.rule.request)
        # openpilot asks for less than the limit: that much
        r.follow(400, desired=sign * (limit - 7.))
        self.assertAlmostEqual(sign * (limit - 7.), r.measured)

  def test_the_wheel_may_overshoot_a_little_and_no_more(self):
    r = corner(135)
    self.assertTrue(r.step(measured=135. + A.WHEEL_OVERSHOOT).request)
    out = r.step(measured=135. + A.WHEEL_OVERSHOOT + 0.1)
    self.assertEqual((False, 0), (out.request, out.wind_down))
    self.assertAlmostEqual(A.STEER_ANGLE_MAX, out.angle)

  def test_a_request_begins_only_where_it_does_at_95(self):
    # the wheel turned by hand to anywhere past 90, then openpilot starts, or comes back after any kind of release
    for measured in (90.5, 94., 96., 120., 134.):
      for sign in (1, -1):
        _, CP, _ = build()
        r = Rig(engaged=False)
        r.rule = A.AngleSteer(CP, False, 1500, 135)
        r.step(5, v=3., lat_active=False, measured=sign * measured, desired=sign * measured)
        out = [r.step(lat_active=True) for _ in range(100)]
        self.assertEqual(measured <= A.WINDOW_OUT, any(o.request for o in out), measured)  # 90 to 94.9: as at 95
        if measured > A.WINDOW_OUT:
          self.assertFalse(any(o.request for o in out), measured)
          self.assertTrue(all(abs(o.angle) <= A.STEER_ANGLE_MAX for o in out))
          self.assertTrue(r.step(measured=sign * 89.9, desired=sign * 89.9).request)
    for name, release in (("a fast wheel", dict(rate=100.)), ("openpilot off", dict(lat_active=False)), ("the driver at 500", dict(driver=600.))):
      r = corner(135)
      self.assertTrue(r.rule.request)
      r.step(3, **release)
      self.assertFalse(r.rule.request, name)
      out = [r.step(rate=0., lat_active=True, driver=0.) for _ in range(200)]
      self.assertFalse(any(o.request for o in out), name)
      self.assertTrue(all(abs(o.angle) <= A.STEER_ANGLE_MAX for o in out), name)
      r.follow(3, measured=89., desired=89.)
      self.assertTrue(r.rule.request, name)

  def test_the_lateral_acceleration_limit_stays(self):
    # what keeps such angles to a corner's speed: 165 deg is out of reach well before 20 mph
    _, CP, _ = build()
    for mph, most in ((8, 165.), (15, 165.), (25, 95.), (45, 35.)):
      r = corner(165, 200., v=mph / 2.237)
      self.assertLessEqual(r.measured, most + 1e-6, mph)
      self.assertAlmostEqual(min(A.get_max_angle_vm(mph / 2.237, r.rule.VM, r.rule.limits), 165.), r.measured, delta=0.1)

  def test_a_fault_from_beyond_95_ends_it_for_the_drive(self):
    self.assertEqual(250, A.WHEEL_RECENT_FRAMES)  # 5 s
    for kw, why in ((dict(steer_fault=True), A.RAISE_ENDED_FAULT), (dict(permanent_fault=True), A.RAISE_ENDED_FAULT),
                    (dict(pcs_fault=True), A.RAISE_ENDED_PCS)):
      for later in (0, 1, 50, 249):
        r = corner(135)
        self.assertEqual(A.RAISE_NOT_ENDED, r.rule.wheel_raise_ended)
        r.follow(later, desired=20.)  # out of the corner again, or still in it
        args = dict(steer_fault=False, eps_state=ACTIVE)
        out = r.rule.update(True, r.desired, r.measured, 0., r.v, 0., 0., **{**args, **kw})
        self.assertEqual(why, r.rule.wheel_raise_ended, (kw, later))
        if abs(r.measured) > A.WINDOW_OUT:
          self.assertFalse(out.request)  # and the request with it
          self.assertAlmostEqual(A.STEER_ANGLE_MAX, out.angle)
        r.follow(200, measured=0., desired=0.)
        r.follow(400, desired=150.)
        self.assertAlmostEqual(A.TARGET_ANGLE_MAX, r.measured)  # today's limit from here on
        self.assertEqual(why, r.rule.wheel_raise_ended)

  def test_a_fault_with_only_the_command_or_only_the_wheel_beyond_95(self):
    # comma's own case: the EPS holds the wheel under 95 while more is asked for, and something faults. And the other way round: a
    # wheel that runs a little ahead of the command
    for wheel, ask in ((94.0, 150.), (95.4, 94.2)):
      for kw in (dict(steer_fault=True), dict(steer_fault=False, permanent_fault=True), dict(steer_fault=False, pcs_fault=True)):
        r = corner(135, 90.)
        out = r.step(20, measured=wheel, desired=ask)
        self.assertTrue(out.request)
        self.assertEqual((ask > 95., wheel > 95.), (out.angle > A.STEER_ANGLE_MAX, wheel > A.STEER_ANGLE_MAX))
        r.rule.update(True, ask, wheel, 0., r.v, 0., 0., eps_state=ACTIVE, **kw)
        self.assertFalse(r.rule.wheel_raised, (wheel, kw))

  def test_after_the_end_every_number_is_todays(self):
    r = corner(135)
    r.rule.end_wheel_raise(A.RAISE_ENDED_FAULT)
    fresh = A.AngleSteer(r.CP, False)
    for name in ("target_max", "angle_max", "window_out", "wheel_raised"):
      self.assertEqual(getattr(fresh, name), getattr(r.rule, name), name)
    # with the wheel between the two windows the request goes on, and asks for no more than at 95 from that frame on
    r = corner(135, 94.)
    self.assertTrue(r.rule.request)
    r.rule.end_wheel_raise(A.RAISE_ENDED_FAULT)
    self.assertLessEqual(max(abs(r.follow(desired=150.).angle) for _ in range(100)), A.STEER_ANGLE_MAX)

  def test_an_eps_that_quits_and_lets_the_wheel_spring_back(self):
    # review of r116, finding 1: the fast wheel ends the request before the watchdog's 200 ms are over
    for rate in (0., 60., 80., 150., 300.):
      r = corner(135)
      for _ in range(60):
        r.step(eps_state=STANDBY, rate=-rate, measured=max(r.measured - rate * A.DT_LTA, 0.))
      self.assertEqual(A.RAISE_ENDED_STANDBY, r.rule.wheel_raise_ended, rate)
    # a release with the EPS still steering is no quit: a fast wheel, the driver, openpilot off
    for kw in (dict(rate=200.), dict(driver=600.), dict(lat_active=False)):
      r = corner(135)
      r.step(2, **kw)
      r.step(60, eps_state=STANDBY)  # standby follows the release, as it does today
      self.assertEqual(A.RAISE_NOT_ENDED, r.rule.wheel_raise_ended, kw)
    # one stray standby reading at the release is not either
    r = corner(135)
    r.step(1, rate=200.)
    r.step(1, eps_state=STANDBY)
    self.assertFalse(r.rule.request)
    self.assertTrue(r.rule.wheel_raised)

  def test_what_has_nothing_to_do_with_it_does_not_end_it(self):
    faults = (dict(steer_fault=True), dict(steer_fault=False, permanent_fault=True), dict(steer_fault=False, pcs_fault=True))
    for kw in faults:
      # never beyond 95 in this drive
      r = corner(135, 80.)
      r.rule.update(True, r.desired, r.measured, 0., r.v, 0., 0., eps_state=ACTIVE, **kw)
      self.assertTrue(r.rule.wheel_raised, kw)
      # longer ago than WHEEL_RECENT_FRAMES
      r = corner(135)
      r.follow(100, desired=20.)
      r.follow(A.WHEEL_RECENT_FRAMES, desired=20.)
      r.rule.update(True, r.desired, r.measured, 0., r.v, 0., 0., eps_state=ACTIVE, **kw)
      self.assertTrue(r.rule.wheel_raised, kw)
      # a wheel past 95 in the driver's hands, with no request there
      r = corner(135, 0.)
      r.step(lat_active=False)
      r.step(20, measured=130.)
      r.rule.update(False, 0., 130., 0., r.v, 0., 0., eps_state=STANDBY, **kw)
      self.assertTrue(r.rule.wheel_raised, kw)
      # a state that was there before
      r = corner(135, 0.)
      for _ in range(400):
        out = r.rule.update(True, 150., r.measured, 0., r.v, 0., 0., eps_state=ACTIVE, **kw)
        r.measured = out.angle if out.request else r.measured
      self.assertTrue(r.rule.wheel_raised, kw)

  def test_an_eps_that_quits_to_standby_ends_it(self):
    r = corner(135)
    out = [r.step(eps_state=STANDBY) for _ in range(A.WATCHDOG_FRAMES)]
    self.assertTrue(all(o.request for o in out[:-1]))
    self.assertEqual((A.RAISE_ENDED_STANDBY, False), (r.rule.wheel_raise_ended, out[-1].request))
    # also under a firm hand, which winds the force down: the watchdog itself has no say then and the request would stay
    r = corner(135)
    out = [r.step(eps_state=STANDBY, driver=200.) for _ in range(A.WATCHDOG_FRAMES)]
    self.assertTrue(all(o.request and o.wind_down == 0 for o in out[:-1]))
    self.assertEqual((A.RAISE_ENDED_STANDBY, False), (r.rule.wheel_raise_ended, out[-1].request))
    # not inside 95
    r = corner(135, 80.)
    r.step(A.WATCHDOG_FRAMES + 5, eps_state=STANDBY)
    self.assertEqual(A.RAISE_NOT_ENDED, r.rule.wheel_raise_ended)

  def test_an_eps_that_ignores_it_is_asked_for_no_more_than_the_lead(self):
    # the other thing comma saw: the EPS holds the wheel at 95 and goes on steering. The target stays within the tracking window
    r = corner(135, 90.)
    for _ in range(300):
      out = r.step(desired=150., measured=min(max(r.measured, 0.) + 0.5, 95.))
    self.assertTrue(out.request)
    self.assertLessEqual(out.angle, 95. + A.TRACK_ERROR_MAX + 1e-6)
    self.assertTrue(r.rule.wheel_raised)

  def test_the_force_raise_and_the_wheel_raise_end_on_their_own_terms(self):
    _, CP, _ = build()
    for ask, wheel_ends in ((150., True), (60., False)):
      r = Rig(engaged=False)
      r.rule = A.AngleSteer(CP, False, 2000, 135)
      r.step(A.ENGAGE_IDLE_FRAMES, v=5., eps_state=ACTIVE)
      r.follow(400, desired=ask)
      r.step(fault=True)  # any fault while steering ends the force raise, as before
      self.assertEqual((A.RAISE_ENDED_FAULT, wheel_ends), (r.rule.raise_ended, r.rule.wheel_raise_ended == A.RAISE_ENDED_FAULT))
    r = corner(135)
    r.rule.end_raise(A.RAISE_ENDED_CONTROLSD)
    self.assertTrue(r.rule.wheel_raised)

  def test_not_a_number(self):
    for i in range(6):
      r = corner(135)
      args = [True, 150., r.measured, 0., 5., 0., 0.]
      args[i + 1] = float("nan")
      out = r.rule.update(*args, steer_fault=False, eps_state=ACTIVE)
      self.assertFalse(out.request)
      self.assertLessEqual(abs(out.angle), A.STEER_ANGLE_MAX)


class TestCarController(unittest.TestCase):
  def turn(self, car, ask, frames=700):
    """a wheel that follows what is sent"""
    sent = []
    for _ in range(frames):
      for f in car.step(desired=ask)[1]:
        sent.append(f)
        if f[0]:
          car.angle = f[2]
    return sent

  def test_on_the_wire(self):
    for stored, most in (("95", 93.), ("100", 93.), ("105", 105.), ("135", 135.), ("165", 150.)):
      car = Car({**ON, KEY: stored})
      car.v = 4.
      sent = self.turn(car, 150.)
      self.assertAlmostEqual(most, sent[-1][2], delta=2 * ANGLE_UNIT)
      self.assertEqual((True, True, 100), (sent[-1][0], sent[-1][1], sent[-1][3]))
      sent = car.lta_frames(20, lat_active=False)
      self.assertTrue(all(not f[0] and abs(f[2]) <= A.STEER_ANGLE_MAX + ANGLE_UNIT for f in sent[1:]))

  def test_the_pre_collision_systems_fault_ends_it_and_reaches_car_state(self):
    car = Car({**ON, KEY: "135"})
    car.v = 4.
    self.turn(car, 150.)
    self.assertEqual(A.RAISE_NOT_ENDED, car.CI.update([])[1].angleWheelEnded)
    for indicator, ends in ((0, False), (1, False), (2, True)):  # on, switched off by the driver, faulted
      car.CI.update([(car.t, [car.packer.make_can_msg("PCS_HUD", 2, {"PCS_INDICATOR": indicator})])])
      sent = self.turn(car, 150., 6)
      self.assertEqual(ends, not sent[-1][0], indicator)
      self.assertEqual(A.RAISE_ENDED_PCS if ends else A.RAISE_NOT_ENDED, car.CI.update([])[1].angleWheelEnded, indicator)

  def test_every_fault_state_of_the_eps_ends_it(self):
    # through real frames: LTA_STATE's temporary and permanent faults both
    for state in (*TEMP_STEER_FAULTS, *PERM_STEER_FAULTS):
      car = Car({**ON, KEY: "135"})
      car.v = 4.
      self.turn(car, 150.)
      car.lta_state = state
      car.lta_frames(3, desired=150.)
      self.assertEqual(A.RAISE_ENDED_FAULT, car.CI.update([])[1].angleWheelEnded, state)

  def test_controlsd_ends_it(self):
    car = Car({**ON, KEY: "135"})
    car.v = 4.
    self.turn(car, 60., 200)
    car.CC_SP.torqueCap.wheelEnded = True
    car.lta_frames(2, desired=60.)
    car.CC_SP.torqueCap.wheelEnded = False
    self.assertAlmostEqual(A.TARGET_ANGLE_MAX, self.turn(car, 150.)[-1][2], delta=2 * ANGLE_UNIT)
    self.assertEqual(A.RAISE_ENDED_CONTROLSD, car.CI.update([])[1].angleWheelEnded)

  def test_a_torque_drive_reads_and_sends_nothing_new(self):
    a, b = Car(), Car({KEY: "165"})
    for car in (a, b):
      car.CI.update([(car.t, [car.packer.make_can_msg("PCS_HUD", 2, {"PCS_INDICATOR": 2})])])
    for i in range(200):
      self.assertEqual(a.step(desired=20., torque=0.3)[:2], b.step(desired=20., torque=0.3)[:2], i)
    self.assertFalse(b.CI.CS.pcs_faulted)


if __name__ == "__main__":
  unittest.main()
