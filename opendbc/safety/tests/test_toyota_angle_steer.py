#!/usr/bin/env python3
"""HL-FEAT(angle-steer): the panda's rules for the Highlander steered by angle (opendbc/safety/modes/toyota.h,
toyota_sp_angle_steering and toyota_sp_angle_torque_feel).

The two test classes run the whole Toyota LTA suite (rx, tx, relay, cruise, the wind-down rules) under this mode's SP bits
and add what the mode changes:
  - the vehicle-model limits (lateral jerk and acceleration) in place of the speed table, with the Highlander's own numbers
    pinned to the car's vehicle model,
  - a set request never beyond what the EPS accepts,
  - a set request never further from the measured wheel angle than 8 deg, or 4 deg while the driver pushes beyond 150,
  - no set request at all while the driver pushes beyond 500, under either hand rule,
  - comma's "no EPS torque while the driver pushes beyond 150", kept without the torque-like bit and dropped with it.
"Pushes beyond" is the panda's window rule every time: the smallest and the largest of its last six samples both beyond
the limit, so a steady push and also one sample on each side of zero.
The brake-hold suite runs once more under the mode: the RES hand-back has its RX set here too. The config tests show where
each bit is inert: without the LTA bit, with SecOC, alt brake, a DSU-less car or the gas interceptor, and the torque-like
bit without the mode's own. HL-FEAT(angle-limit): the suite runs again at two raised EPS torque limits, and the config tests
decode every code of that limit in every steering mode.
"""
import itertools
import unittest

import numpy as np

import opendbc.safety.tests.test_toyota as toyota_tests
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.toyota import carcontroller
from opendbc.car.toyota.values import ToyotaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel, calc_slip_factor
from opendbc.safety.tests.common import CANPackerSafety, MAX_SAMPLE_VALS
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.toyota import angle_limit, angle_steer, wheel_limit
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
ANGLE = ToyotaSafetyFlagsSP.ANGLE_STEERING
FEEL = ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL
BRAKE_HOLD = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD
BRAKE_HOLD_RES = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES
LTA = int(ToyotaSafetyFlags.LTA)

# toyota.h, in CAN units of 0.0573 deg
MAX_ANGLE = 1657
TRACK = 140       # TOYOTA_SP_LTA_MAX_TRACK_ERROR, 8 deg
TRACK_FIRM = 70   # TOYOTA_SP_LTA_MAX_TRACK_ERROR_FIRM, 4 deg
MAX_USER_TORQUE = 500  # TOYOTA_SP_LTA_MAX_USER_TORQUE
# toyota.h TOYOTA_SP_ANGLE_STEERING_PARAMS
SLIP_FACTOR = -0.0007436342403362278
STEER_RATIO = 16.
WHEELBASE = 2.8194


def highlander_vm() -> VehicleModel:
  CarInterface = interfaces[HIGHLANDER]
  return VehicleModel(CarInterface.get_params(HIGHLANDER, {i: {} for i in range(7)}, [], alpha_long=True, is_release=False, docs=False))


class TestToyotaAngleSteer(toyota_tests.TestToyotaSafetyAngle):
  SAFETY_PARAM_SP = ANGLE
  TORQUE_FEEL = False
  LATERAL_FREQUENCY = 50  # Hz
  MAX_REQUEST = MAX_ANGLE  # HL-FEAT(wheel-limit): the largest angle of a set request, CAN units

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.VM = highlander_vm()
    cls.limits = angle_steer._Limits(angle_steer.ANGLE_LIMITS_VM)

  def setUp(self):
    self.lta_frame = 0
    super().setUp()

  def _lta_msg(self, req, req2, angle_cmd, torque_wind_down=100, increment_timer: bool = True):
    # the vehicle-model check counts messages per 250 ms: step the clock at the command rate like the car controller
    if increment_timer:
      self.lta_frame += 1
      self.safety.set_timer(self.lta_frame * int(1e6 / self.LATERAL_FREQUENCY))
    return super()._lta_msg(req, req2, angle_cmd, torque_wind_down)

  def _angle_cmd_msg(self, angle: float, enabled: bool, increment_timer: bool = True):
    return self._lta_msg(int(enabled), int(enabled), angle, torque_wind_down=100 if enabled else 0, increment_timer=increment_timer)

  def _lta_units(self, units: int, req: bool = True, torque_wind_down=None):
    """A STEERING_LTA frame with STEER_ANGLE_CMD given in CAN units."""
    wind_down = (100 if req else 0) if torque_wind_down is None else torque_wind_down
    return self._lta_msg(int(req), int(req), units / self.DEG_TO_CAN, wind_down)

  def _sensor(self, units: int = 0, driver: int = 0, eps: int = 0, n: int = MAX_SAMPLE_VALS):
    """STEER_TORQUE_SENSOR carries the wheel angle, the driver torque and the EPS torque together: n frames of all three
    (the base class's helpers send one of them and zero the others)."""
    values = {"STEER_ANGLE": units / self.DEG_TO_CAN, "STEER_TORQUE_DRIVER": driver, "STEER_TORQUE_EPS": (eps / self.EPS_SCALE) * 100.}
    for _ in range(n):
      self._rx(self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, values))

  def _wheel_at(self, units: int, driver: int = 0, eps: int = 0):
    """The wheel at this angle for the whole sample window, and the last angle sent there too."""
    self._sensor(units, driver, eps)
    self.safety.set_desired_angle_last(units)

  def test_setup(self):
    setup = self.safety.safety_a.setup
    self.assertTrue(setup.toyota_lta and setup.toyota_sp_angle_steering)
    self.assertEqual(self.TORQUE_FEEL, bool(setup.toyota_sp_angle_torque_feel))

  def test_vehicle_model_numbers(self):
    # the panda's constants are the car's own vehicle model, and the limits openpilot applies are the panda's
    CP = self.VM.__dict__
    self.assertAlmostEqual(SLIP_FACTOR, calc_slip_factor(self.VM), places=9)
    self.assertAlmostEqual(STEER_RATIO, CP["sR"], places=5)
    self.assertAlmostEqual(WHEELBASE, CP["l"], places=5)
    self.assertEqual(MAX_ANGLE, int(angle_steer.STEER_ANGLE_MAX * self.DEG_TO_CAN + 0.5))
    self.assertEqual(1. / self.LATERAL_FREQUENCY, angle_steer.DT_LTA)
    self.assertLess(angle_steer.TRACK_HARD_MAX * self.DEG_TO_CAN, TRACK - 1)
    self.assertLess(angle_steer.TRACK_HARD_FIRM * self.DEG_TO_CAN, TRACK_FIRM - 1)
    self.assertEqual(angle_steer.PANDA_SAMPLES, MAX_SAMPLE_VALS)
    # openpilot counts a driver sample beyond a limit from the first one and for longer than this window lasts
    self.assertGreaterEqual(angle_steer.HOLD_FRAMES, MAX_SAMPLE_VALS + 2)
    self.assertGreaterEqual(angle_steer.SWING_FRAMES, 2 * MAX_SAMPLE_VALS)
    self.assertEqual(angle_steer.DRIVER_FIRM, self.MAX_LTA_DRIVER_TORQUE)
    self.assertEqual(angle_steer.DRIVER_MAX, MAX_USER_TORQUE)
    self.assertEqual(carcontroller.MAX_USER_TORQUE, MAX_USER_TORQUE)
    self.assertEqual(angle_steer.LTA_MAX_MEAS_TORQUE, toyota_tests.TestToyotaSafetyAngle.MAX_MEAS_TORQUE)  # comma's
    # the most openpilot asks for is inside what the panda lets a request have, and its speed tolerance inside the panda's
    self.assertLess(int(angle_steer.TARGET_ANGLE_MAX * self.DEG_TO_CAN + 0.5), MAX_ANGLE)
    self.assertLess(angle_steer.SPEED_TOLERANCE, 1.)

  # the speed table is not used: the vehicle model's jerk and lateral acceleration limits are tested below
  def test_angle_cmd_when_enabled(self):
    for speed in (10., 15., 20., 30., 40.):
      delta_deg = get_max_angle_delta_vm(speed, self.VM, self.limits)
      self.assertLess(delta_deg * self.DEG_TO_CAN, TRACK / 2)  # the jerk limit, not the tracking bound, is what binds here
      delta = int(delta_deg * self.DEG_TO_CAN + 1.)  # limit_to_can with the +1 margin
      for start, sign in itertools.product((0, 100, -100), (-1, 1)):
        with self.subTest(speed=speed, start=start, sign=sign):
          self.safety.set_controls_allowed(True)
          self._reset_speed_measurement(speed + 1.)  # the safety takes 1 m/s off
          self._wheel_at(start)
          self.assertTrue(self._tx(self._lta_units(start + sign * (delta - 1))))
          self._wheel_at(start)
          self.assertTrue(self._tx(self._lta_units(start)))
          self.assertFalse(self._tx(self._lta_units(start + sign * (delta + 2))))
          # a frame refused by the vehicle-model limits resets the last angle to the wheel's: the same angle again is
          # refused again, the wheel's passes. (A frame refused only by this mode's own bounds does not reset it:
          # test_refusal_by_the_modes_bounds_keeps_the_last_angle)
          self.assertFalse(self._tx(self._lta_units(start + sign * (delta + 2))))
          self.assertTrue(self._tx(self._lta_units(start)))

    # comma's table would refuse this: 9 units (0.52 deg) in a frame at 20 m/s, where the table gives 5 at most
    self.safety.set_controls_allowed(True)
    self._reset_speed_measurement(21.)
    self._wheel_at(0)
    self.assertTrue(self._tx(self._lta_units(9)))

  def test_lateral_accel_limit(self):
    for speed in (15., 20., 30., 40.):
      top_deg = get_max_angle_vm(speed, self.VM, self.limits)
      self.assertLess(top_deg, angle_steer.STEER_ANGLE_MAX)
      top = int(top_deg * self.DEG_TO_CAN + 1.)
      for sign in (-1, 1):
        with self.subTest(speed=speed, sign=sign):
          self.safety.set_controls_allowed(True)
          self._reset_speed_measurement(speed + 1.)
          self._wheel_at(sign * (top - 1))
          self.assertTrue(self._tx(self._lta_units(sign * (top - 1))))
          self._wheel_at(sign * (top + 2))  # the wheel itself beyond the limit: a request there is still refused
          self.assertFalse(self._tx(self._lta_units(sign * (top + 2))))
          self.assertTrue(self._tx(self._lta_units(sign * (top + 2), req=False)))  # the wheel's angle with no request passes

  def test_angle_cmd_when_disabled(self):
    # without a request the angle must be the wheel's; with one, controls must be allowed and (this mode) the angle must
    # be near the wheel
    for controls_allowed in (True, False):
      for steer_control_enabled in (True, False):
        for angle_meas in range(-90, 91, 10):
          self._reset_angle_measurement(angle_meas)
          for angle_cmd in range(-90, 91, 10):
            self.safety.set_controls_allowed(controls_allowed)
            self._set_prev_desired_angle(angle_cmd)
            if steer_control_enabled:
              should_tx = controls_allowed and angle_cmd == angle_meas
            else:
              should_tx = angle_cmd == angle_meas
            self.assertEqual(should_tx, self._tx(self._angle_cmd_msg(angle_cmd, steer_control_enabled)),
                             (controls_allowed, steer_control_enabled, angle_meas, angle_cmd))

  def test_request_within_what_the_eps_accepts(self):
    self.safety.set_controls_allowed(True)
    top = self.MAX_REQUEST  # HL-FEAT(wheel-limit): MAX_ANGLE unless the drive was started with a higher wheel limit
    for sign in (-1, 1):
      for units in {MAX_ANGLE, top}:
        self._wheel_at(sign * units)
        self.safety.set_desired_angle_last(sign * units)
        self.assertTrue(self._tx(self._lta_units(sign * units)))
      # the wheel beyond it, the angle with it: no request there (comma's rules bound the angle only without a request)
      self._wheel_at(sign * (top + 20))
      self.safety.set_desired_angle_last(sign * (top + 1))
      self.assertFalse(self._tx(self._lta_units(sign * (top + 1))))
      # without a request the angle is the wheel's, clipped to what the EPS accepts
      self._wheel_at(sign * (MAX_ANGLE + 20))
      self.assertTrue(self._tx(self._lta_units(sign * MAX_ANGLE, req=False)))
      self.assertFalse(self._tx(self._lta_units(sign * (MAX_ANGLE + 20), req=False)))

  def test_tracking_bound(self):
    for firm in (False, True):
      bound = TRACK_FIRM if firm else TRACK
      for wheel, sign in itertools.product((0, 600, -900), (-1, 1)):
        with self.subTest(firm=firm, wheel=wheel, sign=sign):
          self.safety.set_controls_allowed(True)
          driver = sign * (self.MAX_LTA_DRIVER_TORQUE + 1) if firm else sign * self.MAX_LTA_DRIVER_TORQUE
          wind_down = 0 if firm else 100  # comma's rule is tested on its own: keep it out of the way here
          for offset, ok in ((bound, True), (bound + 1, False), (-bound, True), (-bound - 1, False)):
            self._wheel_at(wheel, driver)
            self.safety.set_desired_angle_last(wheel + offset)  # the rate limit is not what this is about
            self.assertEqual(ok, self._tx(self._lta_units(wheel + offset, torque_wind_down=wind_down)), offset)

  def test_tracking_bound_firm_needs_every_sample(self):
    # one driver sample back under the limit: the wide bound again (the same window rule as comma's wind-down)
    self.safety.set_controls_allowed(True)
    self._sensor(0, self.MAX_LTA_DRIVER_TORQUE + 50)
    self.safety.set_desired_angle_last(TRACK)
    self.assertFalse(self._tx(self._lta_units(TRACK, torque_wind_down=0)))
    self._sensor(0, self.MAX_LTA_DRIVER_TORQUE, n=1)
    self.safety.set_desired_angle_last(TRACK)
    self.assertTrue(self._tx(self._lta_units(TRACK, torque_wind_down=0)))

  def test_firm_is_also_a_driver_torque_that_swings(self):
    # toyota_torque_over_limit is on the smallest and the largest sample: one beyond the limit on each side is "over" with
    # four small samples in between. openpilot's panda_over mirrors exactly this (the logged drives had such swings)
    self.safety.set_controls_allowed(True)
    over = self.MAX_LTA_DRIVER_TORQUE + 10
    self._sensor(0, 0)
    self._sensor(0, over, n=1)
    self._sensor(0, -over, n=1)
    self._sensor(0, 0, n=MAX_SAMPLE_VALS - 2)
    self.safety.set_desired_angle_last(TRACK_FIRM + 1)
    self.assertFalse(self._tx(self._lta_units(TRACK_FIRM + 1, torque_wind_down=0)))
    self.safety.set_desired_angle_last(TRACK_FIRM)
    self.assertTrue(self._tx(self._lta_units(TRACK_FIRM, torque_wind_down=0)))
    self.assertEqual(self.TORQUE_FEEL, self._tx(self._lta_units(TRACK_FIRM, torque_wind_down=100)))
    self._sensor(0, 0, n=1)  # the first of the pair leaves the window
    self.safety.set_desired_angle_last(TRACK)
    self.assertTrue(self._tx(self._lta_units(TRACK, torque_wind_down=100)))

  def test_eps_torque_that_swings_forces_the_wind_down(self):
    self.safety.set_controls_allowed(True)
    self._wheel_at(0)
    self._sensor(0, 0, self.MAX_MEAS_TORQUE + 500, n=1)
    self._sensor(0, 0, -self.MAX_MEAS_TORQUE - 500, n=1)
    self._sensor(0, 0, 100, n=MAX_SAMPLE_VALS - 2)
    self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=100)))
    self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
    self._sensor(0, 0, 100, n=1)
    self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=100)))

  def test_tracking_bound_follows_the_measured_window(self):
    # the wheel moves: the bound is measured from the smallest and the largest recent sample
    self.safety.set_controls_allowed(True)
    for a in (0, 100, 200, 300, 400, 500):
      self._sensor(a, n=1)
    for cmd, ok in ((-TRACK, True), (-TRACK - 1, False), (500 + TRACK, True), (500 + TRACK + 1, False)):
      self.safety.set_desired_angle_last(cmd)
      self.assertEqual(ok, self._tx(self._lta_units(cmd)), cmd)

  def test_no_bounds_without_a_request(self):
    # the three bounds are on a set request: an idle frame is judged by comma's inactive rule alone
    self.safety.set_controls_allowed(True)
    self._wheel_at(300)
    self.assertTrue(self._tx(self._lta_units(300, req=False)))
    self.assertFalse(self._tx(self._lta_units(300 + 3, req=False)))

  def test_driver_torque_rule(self):
    self.safety.set_controls_allowed(True)
    for sign in (-1, 1):
      self._wheel_at(0, sign * self.MAX_LTA_DRIVER_TORQUE)
      self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=100)))
      firm = sign * (self.MAX_LTA_DRIVER_TORQUE + 1)
      self._wheel_at(0, firm)
      self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
      # EPS torque under a firm hand: only with the torque-like rule, and there only next to the wheel
      self.assertEqual(self.TORQUE_FEEL, self._tx(self._lta_units(0, torque_wind_down=100)))
      self._wheel_at(0, firm)
      self.safety.set_desired_angle_last(TRACK_FIRM)
      self.assertEqual(self.TORQUE_FEEL, self._tx(self._lta_units(TRACK_FIRM, torque_wind_down=100)))
      self._wheel_at(0, firm)
      self.safety.set_desired_angle_last(TRACK_FIRM + 1)
      self.assertFalse(self._tx(self._lta_units(TRACK_FIRM + 1, torque_wind_down=100)))

  def test_no_request_with_the_driver_beyond_500(self):
    # a steady push: every one of the six samples beyond 500, either way. No set request passes, with or without EPS
    # force, under either hand rule; the same frame without the request does
    self.safety.set_controls_allowed(True)
    for sign in (-1, 1):
      for wind_down in (0, 100):
        with self.subTest(sign=sign, wind_down=wind_down):
          self._wheel_at(0, sign * MAX_USER_TORQUE)  # at the limit is not beyond it
          self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
          self._wheel_at(0, sign * (MAX_USER_TORQUE + 1))
          self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=wind_down)))
          self.assertTrue(self._tx(self._lta_units(0, req=False)))
          self._wheel_at(0, sign * 3000)
          self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=wind_down)))
          self.assertTrue(self._tx(self._lta_units(0, req=False)))
          # one sample back at the limit: the request passes again (with the force wound down: the hand is still firm)
          self._sensor(0, sign * MAX_USER_TORQUE, n=1)
          self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
          self.assertEqual(self.TORQUE_FEEL, self._tx(self._lta_units(0, torque_wind_down=100)))
    # the six samples beyond 500 on both sides, three and three: beyond all the same
    self._sensor(0, 600, n=3)
    self._sensor(0, -600, n=3)
    self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=0)))

  def test_no_request_with_the_driver_swinging_beyond_500(self):
    # one sample beyond 500 on each side of zero with small ones in between: the window's smallest and largest are both
    # beyond the limit, as for comma's 150. The request is refused until the first of the pair has left the window
    self.safety.set_controls_allowed(True)
    for between in range(MAX_SAMPLE_VALS - 1):
      with self.subTest(between=between):
        self._wheel_at(0)
        self._sensor(0, MAX_USER_TORQUE + 1, n=1)
        self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))  # one sample alone is not a push
        self._sensor(0, 20, n=between)
        self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
        self._sensor(0, -(MAX_USER_TORQUE + 1), n=1)
        for _ in range(MAX_SAMPLE_VALS - 1 - between):
          self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=0)))
          self.assertFalse(self._tx(self._lta_units(0, torque_wind_down=100)))
          self.assertTrue(self._tx(self._lta_units(0, req=False)))
          self._sensor(0, 20, n=1)
        self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))
        self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=100)))
    # at the limit on one side: not a swing beyond it
    self._wheel_at(0)
    self._sensor(0, MAX_USER_TORQUE, n=1)
    self._sensor(0, -(MAX_USER_TORQUE + 1), n=1)
    self.assertTrue(self._tx(self._lta_units(0, torque_wind_down=0)))

  def test_refusal_by_the_modes_bounds_keeps_the_last_angle(self):
    # a frame the vehicle-model limits accept and only this mode's own bounds refuse (here the 500 rule and the firm
    # tracking bound) leaves the panda's last angle at the frame's angle: openpilot, which goes on from the angle it sent,
    # is still in step. The next frame one step further passes once the bound no longer applies
    for speed in (20., 30.):
      delta = int(get_max_angle_delta_vm(speed, self.VM, self.limits) * self.DEG_TO_CAN + 1.) - 1
      self.safety.set_controls_allowed(True)
      self._reset_speed_measurement(speed + 1.)
      self._wheel_at(0, MAX_USER_TORQUE + 1)
      self.assertFalse(self._tx(self._lta_units(delta, torque_wind_down=0)))
      self._sensor(0, 0)
      self.assertTrue(self._tx(self._lta_units(2 * delta, torque_wind_down=0)))  # one step from the refused frame's angle
      self._wheel_at(0, self.MAX_LTA_DRIVER_TORQUE + 1)
      self.safety.set_desired_angle_last(TRACK_FIRM + 5 - delta)
      self.assertFalse(self._tx(self._lta_units(TRACK_FIRM + 5, torque_wind_down=0)))
      self._sensor(0, 0)
      self.assertTrue(self._tx(self._lta_units(TRACK_FIRM + 5 + delta, torque_wind_down=0)))
      # after a refusal by the vehicle-model limits the same step is refused: the last angle is the wheel's again
      self._wheel_at(0)
      self.assertFalse(self._tx(self._lta_units(3 * delta)))
      self.assertFalse(self._tx(self._lta_units(4 * delta)))
      self.assertTrue(self._tx(self._lta_units(delta)))

  def test_lta_steer_cmd(self):
    # comma's test with the wheel kept where the angle is (its torque frames put the wheel back at 0, which this mode's
    # tracking bound does not accept under a set request)
    for controls_allowed in (True, False):
      for angle in np.arange(-90, 90, 1):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_angle_measurement(angle)
        self._set_prev_desired_angle(angle)

        self.assertTrue(self._tx(self._lta_msg(0, 0, angle, 0)))
        for req, req2, torque_wind_down in itertools.product([0, 1], [0, 1], [0, 50, 100]):
          if controls_allowed:
            mismatch = not (req or req2) and torque_wind_down != 0
            should_tx = req == req2 and (torque_wind_down in (0, 100)) and not mismatch
          else:
            should_tx = not (req or req2) and torque_wind_down == 0
          self.assertEqual(should_tx, self._tx(self._lta_msg(req, req2, angle, torque_wind_down)))

    # the measured EPS torque forces the wind-down under both hand rules, the driver's torque only under comma's
    for units in (-1553, 0, 1553):
      self.safety.set_controls_allowed(True)
      cases = itertools.product(
        (0, self.MAX_MEAS_TORQUE - 1, self.MAX_MEAS_TORQUE, self.MAX_MEAS_TORQUE + 1, self.MAX_MEAS_TORQUE * 2),
        (0, self.MAX_LTA_DRIVER_TORQUE - 1, self.MAX_LTA_DRIVER_TORQUE, self.MAX_LTA_DRIVER_TORQUE + 1, self.MAX_LTA_DRIVER_TORQUE * 2)
      )
      for eps_torque, driver_torque in cases:
        for sign in (-1, 1):
          self._wheel_at(units, sign * driver_torque, sign * eps_torque)
          # Toyota adds 1 to EPS torque since it is rounded after EPS factor
          should_tx = (eps_torque - 1) <= self.MAX_MEAS_TORQUE and (driver_torque <= self.MAX_LTA_DRIVER_TORQUE or self.TORQUE_FEEL)
          self.assertEqual(should_tx, self._tx(self._lta_units(units, torque_wind_down=100)), (units, eps_torque, driver_torque))
          self.assertTrue(self._tx(self._lta_units(units, torque_wind_down=0)))  # should tx if we wind down torque

      # only the smaller of |min| and |max| over the window is checked
      self._sensor(units, 0, 0, n=1)
      self.assertTrue(self._tx(self._lta_units(units, torque_wind_down=100)))


class TestToyotaAngleSteerTorqueFeel(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | FEEL
  TORQUE_FEEL = True


# HL-FEAT(angle-limit): the EPS torque limit raised by the ToyotaAngleSteeringForce setting, a code in bits 7-12. The whole
# suite again: every rule but that limit is as at 1500
class TestToyotaAngleLimit1750(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | 5 << 7
  MAX_MEAS_TORQUE = 1750


class TestToyotaAngleLimit2250(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | 15 << 7
  MAX_MEAS_TORQUE = 2250


class TestToyotaAngleLimitNotUnderTorqueFeel(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | FEEL | 15 << 7
  TORQUE_FEEL = True


# HL-FEAT(wheel-limit): the largest wheel angle of a set request raised by the ToyotaAngleSteeringWheel setting. The whole suite
# again: every rule but that one is as at 95, the idle frames among them
class TestToyotaWheelLimit105(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | wheel_limit.wheel_limit_param(1)
  MAX_REQUEST = 1832


class TestToyotaWheelLimit165WithForce(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | wheel_limit.wheel_limit_param(7) | 15 << 7
  MAX_REQUEST = 2882
  MAX_MEAS_TORQUE = 2250


class TestToyotaWheelLimitNotUnderTorqueFeel(TestToyotaAngleSteer):
  SAFETY_PARAM_SP = ANGLE | FEEL | wheel_limit.wheel_limit_param(7)
  TORQUE_FEEL = True


class TestToyotaAngleSteerBrakeHold(toyota_tests.ToyotaBrakeHoldTestBase, TestToyotaAngleSteer):
  """The RES hand-back under this mode: the whole brake-hold rule suite, with the LTA RX set that carries 0x361."""
  SAFETY_PARAM_SP = ANGLE | FEEL | BRAKE_HOLD | BRAKE_HOLD_RES
  TORQUE_FEEL = True

  def test_res_rx_check(self):
    setup = self.safety.safety_a.setup
    self.assertTrue(setup.toyota_brake_hold and setup.toyota_brake_hold_res)
    cfg = setup.current_safety_config
    addrs = [cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())]
    self.assertIn(0x361, addrs)
    # still the LTA set: the 0x260 quality flag (the angle sensor is ready) is checked
    self.assertFalse(cfg.rx_checks[addrs.index(0x260)].msg[0].ignore_quality_flag)
    # and 0x361 is exempt from liveness here as in the torque set: a missing 0x361 only costs the RES hand-back
    m = cfg.rx_checks[addrs.index(0x361)].msg[0]
    self.assertTrue(m.ignore_lag_check and m.ignore_checksum and m.ignore_counter and m.ignore_quality_flag)

  def test_lda_button_message_staleness_is_harmless(self):
    # safety_config_valid() wants every check seen once: 0x361 is liveness-exempt like 0x412, so it may then go silent
    self._rx(self._res_msg(False))
    super().test_lda_button_message_staleness_is_harmless()


class TestToyotaAngleSteerConfigs(unittest.TestCase):
  """Where the bits must be inert."""

  def _setup(self, param, param_sp):
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    setup = safety.safety_a.setup
    cfg = setup.current_safety_config
    addrs = [cfg.rx_checks[i].msg[0].addr for i in range(safety.get_rx_checks_len())]
    flags = (bool(setup.toyota_sp_angle_steering), bool(setup.toyota_sp_angle_torque_feel), bool(setup.toyota_brake_hold_res),
             0x361 in addrs)
    safety.set_current_safety_param_sp(0)
    return flags

  def test_setup_flags(self):
    hold = BRAKE_HOLD | BRAKE_HOLD_RES
    self.assertEqual((True, False, False, False), self._setup(73 | LTA, ANGLE))
    self.assertEqual((True, True, False, False), self._setup(73 | LTA, ANGLE | FEEL))
    self.assertEqual((True, True, True, True), self._setup(73 | LTA, ANGLE | FEEL | hold))
    self.assertEqual((True, False, True, True), self._setup(73 | LTA, ANGLE | hold))
    self.assertEqual((True, False, False, False), self._setup(73 | LTA, ANGLE | BRAKE_HOLD))
    # the torque-like bit alone is nothing
    self.assertEqual((False, False, False, False), self._setup(73 | LTA, FEEL))
    self.assertEqual((False, False, False, False), self._setup(73 | LTA, FEEL | hold))
    # comma's LTA cars: no mode, and the RES path stays off as before
    self.assertEqual((False, False, False, False), self._setup(73 | LTA, hold))
    # without the LTA bit the car steers by torque: no mode; the RES path is the torque car's
    self.assertEqual((False, False, False, False), self._setup(73, ANGLE | FEEL))
    self.assertEqual((False, False, True, True), self._setup(73, ANGLE | FEEL | hold))
    # not with SecOC, alt brake, a DSU-less car or the gas interceptor
    self.assertEqual((False, False, False, False), self._setup(73 | LTA | ToyotaSafetyFlags.SECOC, ANGLE | FEEL | hold))
    self.assertEqual((False, False, False, False), self._setup(73 | LTA | ToyotaSafetyFlags.ALT_BRAKE, ANGLE | FEEL | hold))
    self.assertEqual((False, False, False, False), self._setup(73 | LTA, ANGLE | FEEL | hold | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU))
    self.assertEqual((False, False, False, False), self._setup(73 | LTA, ANGLE | FEEL | hold | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR))
    # stock longitudinal: the mode is about steering and stays; the brake hold needs openpilot longitudinal
    self.assertEqual((True, True, False, False), self._setup(73 | LTA | ToyotaSafetyFlags.STOCK_LONGITUDINAL, ANGLE | FEEL | hold))

  def test_eps_torque_limit_of_every_code(self):
    # HL-FEAT(angle-limit): all 64 codes in every steering mode: raised for codes 1-15 in this mode under comma's hand rule,
    # comma's 1500 everywhere else, the same in both redundant copies and as openpilot decodes it. And in no angle mode do
    # these bits raise the LKA torque limit they stand for on a torque-steered car
    safety = libsafety_py.libsafety
    packer = CANPackerSafety("toyota_nodsu_pt_generated")
    hold = BRAKE_HOLD | BRAKE_HOLD_RES
    modes = ((73 | LTA, ANGLE, True), (73 | LTA, ANGLE | hold, True), (73 | LTA, ANGLE | FEEL, False), (73 | LTA, FEEL, False), (73 | LTA, 0, False),
             (73 | LTA | ToyotaSafetyFlags.SECOC, ANGLE, False), (73 | LTA | ToyotaSafetyFlags.ALT_BRAKE, ANGLE, False),
             (73 | LTA, ANGLE | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU, False), (73 | LTA, ANGLE | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR, False),
             (73, ANGLE, False), (73, 0, False))
    for param, param_sp, raises in modes:
      for code in range(64):
        # HL-FEAT(wheel-limit), changed on purpose: the upper two of the six bits are the wheel limit's in this mode
        limit = 1500 + 50 * (code & 15) if raises else 1500
        safety.init_tests()
        safety.set_current_safety_param_sp(param_sp | code << 7)
        safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
        safety.set_current_safety_param_sp(0)
        for copy in (safety.safety_a.setup, safety.safety_b.setup):
          self.assertEqual(limit, copy.toyota_lta_max_meas_torque, (param, param_sp, code))
          self.assertEqual(1500 + 50 * code if not param & LTA and code <= 46 else 1500, copy.toyota_steer_max, (param, param_sp, code))
        if raises:
          flags = ToyotaFlagsSP.ANGLE_STEERING
          self.assertEqual(limit, angle_limit.latched_angle_limit(structs.CarParamsSP(flags=int(flags), safetyParam=param_sp | code << 7)))
          for torque, ok in ((limit, True), (limit + 1, True), (limit + 2, False), (-limit - 2, False)):  # the panda pads the scaled torque by 1
            safety.set_controls_allowed(True)
            safety.set_torque_meas(torque - 1 if torque > 0 else torque + 1, torque - 1 if torque > 0 else torque + 1)
            values = {"STEER_REQUEST": 1, "STEER_REQUEST_2": 1, "STEER_ANGLE_CMD": 0., "TORQUE_WIND_DOWN": 100}
            self.assertEqual(ok, bool(safety.safety_tx_hook(packer.make_can_msg_safety("STEERING_LTA", 0, values))), (code, torque))
    # a re-init never keeps the last drive's
    for code, limit in ((15, 2250), (0, 1500), (5, 1750), (16, 1500), (31, 2250), (1, 1550)):
      safety.set_current_safety_param_sp(ANGLE | code << 7)
      safety.set_safety_hooks(CarParams.SafetyModel.toyota, 73 | LTA)
      self.assertEqual(limit, safety.safety_a.setup.toyota_lta_max_meas_torque)
    safety.init_tests()

  def test_wheel_limit_of_every_code(self):
    # HL-FEAT(wheel-limit): all 8 codes in every steering mode: raised in this mode under comma's hand rule, 1657 (94.9461 deg)
    # everywhere else, the same in both redundant copies, as openpilot decodes it and never under what openpilot may send; the
    # force limit next to it keeps its own value, and the three bits are no dash speed and no torque limit here
    safety = libsafety_py.libsafety
    hold = BRAKE_HOLD | BRAKE_HOLD_RES
    modes = ((73 | LTA, ANGLE, True), (73 | LTA, ANGLE | hold, True), (73 | LTA, ANGLE | FEEL, False), (73 | LTA, 0, False), (73 | LTA, FEEL, False),
             (73 | LTA | ToyotaSafetyFlags.SECOC, ANGLE, False), (73 | LTA | ToyotaSafetyFlags.ALT_BRAKE, ANGLE, False),
             (73 | LTA, ANGLE | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU, False), (73 | LTA, ANGLE | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR, False),
             (73, ANGLE, False), (73, 0, False))
    for param, param_sp, raises in modes:
      for code in range(8):
        for force in (0, 6, 15):
          sp = param_sp | wheel_limit.wheel_limit_param(code) | force << 7
          safety.init_tests()
          safety.set_current_safety_param_sp(sp)
          safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
          safety.set_current_safety_param_sp(0)
          for copy in (safety.safety_a.setup, safety.safety_b.setup):
            self.assertEqual(1657 + 175 * code if raises else 1657, copy.toyota_sp_angle_max, (param, param_sp, code))
            self.assertEqual(1500 + 50 * force if raises else 1500, copy.toyota_lta_max_meas_torque, (param, param_sp, code))
            if param & LTA:
              self.assertEqual((False, 1500), (bool(copy.toyota_dash_speed), copy.toyota_steer_max))
          if raises:
            limit = wheel_limit.latched_wheel_limit(structs.CarParamsSP(flags=int(ToyotaFlagsSP.ANGLE_STEERING), safetyParam=sp))
            self.assertEqual(95 + 10 * code, limit)
            sent = round((limit if code else angle_steer.STEER_ANGLE_MAX) / 0.0573)
            self.assertTrue(0 <= safety.safety_a.setup.toyota_sp_angle_max - sent <= 3, (code, sent))
    # a re-init never keeps the last drive's
    for code in (7, 0, 3, 0):
      safety.set_current_safety_param_sp(ANGLE | wheel_limit.wheel_limit_param(code))
      safety.set_safety_hooks(CarParams.SafetyModel.toyota, 73 | LTA)
      self.assertEqual(1657 + 175 * code, safety.safety_a.setup.toyota_sp_angle_max)
    safety.init_tests()

  def test_inert_bits_keep_commas_rules(self):
    # an angle step the vehicle model allows and comma's table does not (9 units, 0.52 deg, in a frame at 20 m/s: the
    # table gives 5 at most there, the model 11), and a set request 20 deg from the wheel, which only this mode refuses
    safety = libsafety_py.libsafety
    packer = CANPackerSafety("toyota_nodsu_pt_generated")

    def tx(units, t, wind_down=100):
      safety.set_timer(t)
      values = {"STEER_REQUEST": 1, "STEER_REQUEST_2": 1, "STEER_ANGLE_CMD": units * 0.0573, "TORQUE_WIND_DOWN": wind_down}
      return bool(safety.safety_tx_hook(packer.make_can_msg_safety("STEERING_LTA", 0, values)))

    for param, param_sp, mode in ((73 | LTA, ANGLE, True), (73 | LTA, ANGLE | FEEL, True), (73 | LTA, 0, False), (73 | LTA, FEEL, False),
                                  (73 | LTA | ToyotaSafetyFlags.ALT_BRAKE, ANGLE | FEEL, False),
                                  (73 | LTA, ANGLE | FEEL | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU, False)):
      with self.subTest(param=param, param_sp=param_sp):
        safety.init_tests()
        safety.set_current_safety_param_sp(param_sp)
        safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
        safety.set_current_safety_param_sp(0)
        for _ in range(MAX_SAMPLE_VALS):
          safety.safety_rx_hook(packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": 21. * 3.6 for w in ("FR", "FL", "RR", "RL")}))
          safety.safety_rx_hook(packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": 0.}))
        safety.set_controls_allowed(True)
        safety.set_desired_angle_last(0)
        self.assertEqual(mode, tx(9, 20000))
        safety.set_controls_allowed(True)
        safety.set_desired_angle_last(349)
        self.assertEqual(not mode, tx(349, 40000))  # 20 deg off the wheel: comma's rules have no such bound
        # a set request with the force wound down while the driver pushes beyond 500: only this mode refuses it
        for _ in range(MAX_SAMPLE_VALS):
          safety.safety_rx_hook(packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": 0., "STEER_TORQUE_DRIVER": 501}))
        safety.set_controls_allowed(True)
        safety.set_desired_angle_last(0)
        self.assertEqual(not mode, tx(0, 60000, wind_down=0))
        self.assertFalse(tx(0, 80000, wind_down=100))  # with the force: comma's 150 rule, or this mode's 500 under the torque-like one


if __name__ == "__main__":
  unittest.main()
