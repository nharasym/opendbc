"""HL-FEAT(slip-pause): "Slip Pause". The rule (opendbc/sunnypilot/car/toyota/slip_pause.py) on its truth tables, the real
carstate from frames to CarStateSP, and the car controller's cancel.

The rule tests drive it the way the car port does: one carstate update every 10 ms, then the car controller's update with
what openpilot asks for. The slip indicator message is given on every update where a test is about an exact time, and
every 30th update (the car's 3.3 Hz) where it is about the held value.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.carcontroller import BRAKE_CLEAR_MIN_FRAMES, CRUISE_CANCEL_DELAY_FRAMES
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.sunnypilot.car.toyota import slip_pause as sp
from opendbc.sunnypilot.car.toyota.slip_pause import SlipPause

CAR = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
ACC_CONTROL_ADDR = 0x343  # CANCEL_REQ = data[3] & 0x01, checksum = data[7]
LAMP_EVERY = 30  # updates between two 0x3B7 frames at the car's rate


def frames(seconds: float) -> int:
  return int(round(seconds * 100))


class Rig:
  """One SlipPause and the car around it. Not a test case: the tests hold one each."""

  def __init__(self, enabled=True, lamp_every=1, mph=50.):
    self.rule = SlipPause()
    self.rule.enabled = enabled
    self.lamp_every = lamp_every
    self.lamp_alive = True  # the car is sending 0x3B7
    self.lamp = 0
    self.vsc = False
    self.abs = False
    self.mph = mph
    self.gas = False
    self.long_active = False  # CarControl.longActive
    self.accel = 0.           # openpilot's acceleration request
    self.controller = True    # the car controller runs
    self.n = 0

  def step(self, n=1):
    for _ in range(n):
      samples = [self.lamp] if self.lamp_alive and self.n % self.lamp_every == 0 else []
      self.rule.update(samples, self.vsc, self.abs, self.mph * CV.MPH_TO_MS, self.gas)
      if self.controller:
        self.rule.control(self.long_active, self.accel)
      self.n += 1
    return self.rule

  def run(self, seconds: float):
    return self.step(frames(seconds))

  def stop_then(self, mph: float, after: float = 0.):
    """The car was at a stop `after` seconds before now, and is at mph now."""
    self.mph = 0.
    self.step()
    self.mph = mph
    if after:
      self.step(frames(after))

  def openpilot_drives(self, accel: float):
    self.long_active, self.accel = True, accel
    self.step()  # the request reaches the rule one update late


class TestSlipPauseNumbers(unittest.TestCase):
  def test_the_plan_numbers(self):
    self.assertEqual((2.0, 10.0, 10.0, 35.0, 1.0, 2.0, 10.0), (sp.GAS_GRACE_S, sp.SLOW_MPH, sp.SLOW_WINDOW_S, sp.CEILING_MPH,
                                                               sp.HOLD_S, sp.SUSTAIN_S, sp.REPEAT_S))
    self.assertEqual((200, 1000, 100, 200, 1000), (sp.GAS_GRACE_FRAMES, sp.SLOW_WINDOW_FRAMES, sp.HOLD_FRAMES, sp.SUSTAIN_FRAMES,
                                                   sp.REPEAT_FRAMES))

  def test_starts_with_nothing(self):
    rule = SlipPause()
    self.assertFalse(rule.enabled)
    self.assertEqual((0, False, False, False, False), (rule.lamp_raw, rule.vsc_bit, rule.abs_bit, rule.pause, rule.cancel))

  def test_only_the_measured_car(self):
    CP = structs.CarParams()
    CP.carFingerprint = CAR
    self.assertTrue(sp.slip_pause_supported(CP))
    for other in ("TOYOTA_RAV4_TSS2", "TOYOTA_HIGHLANDER", "TOYOTA_PRIUS"):
      CP.carFingerprint = other
      self.assertFalse(sp.slip_pause_supported(CP), other)


class TestSlipPauseLaunch(unittest.TestCase):
  """What counts as a launch: with the light on, a launch does not pause steering and anything else does."""

  def setUp(self):
    self.rig = Rig()

  def _light(self):
    self.rig.lamp = 4
    return self.rig.step().pause

  def test_gas_down_after_a_stop_is_a_launch(self):
    self.rig.gas = True
    self.rig.stop_then(15., after=3.)
    self.assertFalse(self._light())
    self.assertTrue(self.rig.rule.launch)
    self.assertFalse(self.rig.run(1.2).pause)  # for the whole light
    self.rig.lamp = 0
    self.assertFalse(self.rig.run(3.).pause)

  def test_foot_off_after_a_stop_is_not(self):
    self.rig.stop_then(15., after=3.)
    self.assertTrue(self._light())

  def test_gas_lifted_1_9_s_ago_is_a_launch(self):
    self.rig.gas = True
    self.rig.stop_then(15.)
    self.rig.gas = False
    self.rig.run(1.9)
    self.assertFalse(self._light())

  def test_gas_lifted_2_1_s_ago_is_not(self):
    self.rig.gas = True
    self.rig.stop_then(15.)
    self.rig.gas = False
    self.rig.run(2.1)
    self.assertTrue(self._light())

  def test_slow_point_9_9_s_ago_is_a_launch(self):
    self.rig.gas = True
    self.rig.stop_then(30., after=9.9)
    self.assertFalse(self._light())

  def test_slow_point_10_1_s_ago_is_not(self):
    self.rig.gas = True
    self.rig.stop_then(30., after=10.1)
    self.assertTrue(self._light())

  def test_the_slow_point_is_10_mph_or_less(self):
    for mph, launch in ((9.9, True), (10.0, True), (10.1, False), (21., False)):
      rig = Rig()
      rig.gas = True
      rig.mph = mph
      rig.step()
      rig.mph = 20.
      rig.lamp = 4
      self.assertEqual(not launch, rig.step().pause, mph)

  def test_34_mph_is_a_launch(self):
    self.rig.gas = True
    self.rig.stop_then(34., after=5.)
    self.assertFalse(self._light())

  def test_36_mph_is_not(self):
    self.rig.gas = True
    self.rig.stop_then(36., after=5.)
    self.assertTrue(self._light())

  def test_exactly_35_mph_is_not(self):
    self.rig.gas = True
    self.rig.stop_then(35., after=5.)
    self.assertTrue(self._light())

  def test_never_slow_is_not_a_launch(self):
    self.rig.gas = True
    self.rig.mph = 29.
    self.rig.run(12.)
    self.assertTrue(self._light())

  def test_openpilot_accelerating_is_a_launch(self):
    self.rig.stop_then(12., after=2.)
    self.rig.openpilot_drives(1.2)
    self.assertFalse(self._light())
    self.assertFalse(self.rig.run(1.2).pause)

  def test_openpilot_braking_is_not_a_launch(self):
    for accel in (0., -0.5, -3.):
      rig = Rig()
      rig.stop_then(8., after=1.)
      rig.openpilot_drives(accel)
      rig.lamp = 4
      self.assertTrue(rig.step().pause, accel)

  def test_a_request_without_openpilot_in_control_is_not_a_launch(self):
    self.rig.stop_then(12., after=2.)
    self.rig.long_active, self.rig.accel = False, 1.5
    self.rig.step()
    self.assertTrue(self._light())

  def test_openpilot_stopped_accelerating_1_9_s_ago_is_a_launch(self):
    self.rig.stop_then(12.)
    self.rig.openpilot_drives(1.0)
    self.rig.accel = -0.2
    self.rig.step()  # the first update that sees the new request
    self.rig.run(1.9)
    self.assertFalse(self._light())

  def test_openpilot_stopped_accelerating_2_1_s_ago_is_not(self):
    self.rig.stop_then(12.)
    self.rig.openpilot_drives(1.0)
    self.rig.accel = -0.2
    self.rig.step()
    self.rig.run(2.1)
    self.assertTrue(self._light())

  def test_a_car_controller_that_stopped_running_is_not_openpilot_accelerating(self):
    self.rig.stop_then(12.)
    self.rig.openpilot_drives(1.0)
    self.rig.controller = False
    self.rig.run(sp.CONTROL_STALE_S + sp.GAS_GRACE_S + 0.1)
    self.rig.mph = 5.
    self.rig.step()
    self.rig.mph = 12.
    self.assertTrue(self._light())


class TestSlipPauseSteering(unittest.TestCase):
  """The steering pause: when it starts, how long it is held."""

  def setUp(self):
    self.rig = Rig()

  def test_dry_road_nothing(self):
    for mph in (0., 8., 30., 70.):
      self.rig.mph = mph
      for gas in (False, True):
        self.rig.gas = gas
        rule = self.rig.run(3.)
        self.assertEqual((False, False), (rule.pause, rule.cancel), (mph, gas))

  def test_light_with_the_foot_off_pauses_on_that_update(self):
    self.rig.run(1.)
    self.rig.lamp = 4
    self.assertTrue(self.rig.step().pause)

  def test_any_value_but_0_is_the_light(self):
    for value in range(1, 8):
      rig = Rig()
      rig.lamp = value
      rule = rig.step()
      self.assertEqual((value, True), (rule.lamp_raw, rule.pause), value)

  def test_held_until_the_light_has_been_off_1_s(self):
    self.rig.lamp = 4
    self.rig.run(1.)
    self.rig.lamp = 0
    self.assertTrue(self.rig.step(sp.HOLD_FRAMES - 1).pause)  # off for 0.99 s
    self.assertFalse(self.rig.step().pause)                   # off for 1.00 s
    self.assertFalse(self.rig.run(5.).pause)

  def test_flicker_keeps_the_pause_and_restarts_the_hold(self):
    self.rig.lamp = 4
    self.rig.run(0.6)
    for _ in range(3):
      self.rig.lamp = 0
      self.assertTrue(self.rig.run(0.5).pause)
      self.rig.lamp = 4
      self.assertTrue(self.rig.run(0.3).pause)
    self.rig.lamp = 0
    self.assertTrue(self.rig.step(sp.HOLD_FRAMES - 1).pause)
    self.assertFalse(self.rig.step().pause)

  def test_a_pause_is_not_ended_by_a_launch_turning_true(self):
    self.rig.stop_then(15., after=1.)
    self.rig.lamp = 4
    self.assertTrue(self.rig.step().pause)  # foot off: not a launch
    self.rig.gas = True
    rule = self.rig.run(1.)
    self.assertTrue(rule.launch)
    self.assertTrue(rule.pause)
    self.rig.lamp = 0
    self.assertTrue(self.rig.step(sp.HOLD_FRAMES - 1).pause)
    self.assertFalse(self.rig.step().pause)

  def test_a_light_that_outlasts_the_ceiling_pauses_then(self):
    self.rig.gas = True
    self.rig.stop_then(30., after=4.)
    self.rig.lamp = 4
    self.assertFalse(self.rig.run(0.5).pause)
    self.rig.mph = 36.
    self.assertTrue(self.rig.step().pause)

  def test_a_light_that_outlasts_the_window_pauses_then(self):
    self.rig.gas = True
    self.rig.stop_then(20., after=9.5)
    self.rig.lamp = 4
    self.assertFalse(self.rig.run(0.5).pause)   # the stop was 10.0 s ago on the last of these
    self.assertTrue(self.rig.step().pause)

  def test_a_light_that_outlasts_the_gas_grace_pauses_then(self):
    self.rig.gas = True
    self.rig.stop_then(20., after=1.)
    self.rig.lamp = 4
    self.rig.step()
    self.rig.gas = False
    self.assertFalse(self.rig.step(sp.GAS_GRACE_FRAMES).pause)
    self.assertTrue(self.rig.step().pause)

  def test_the_value_is_held_between_the_cars_samples(self):
    rig = Rig(lamp_every=LAMP_EVERY)
    rig.lamp = 4
    rig.step()       # the sample
    rig.lamp = 0     # the light goes out right after it
    rule = rig.step(LAMP_EVERY - 1)
    self.assertEqual((4, True), (rule.lamp_raw, rule.pause))  # still the held value
    rule = rig.step()  # the next sample: the first update with the light off
    self.assertEqual((0, True), (rule.lamp_raw, rule.pause))
    self.assertTrue(rig.step(sp.HOLD_FRAMES - 2).pause)
    self.assertFalse(rig.step().pause)

  def test_one_light_of_the_cars_length_is_a_pause_of_about_2_s(self):
    rig = Rig(lamp_every=LAMP_EVERY)
    rig.run(1.)
    rig.lamp = 4
    paused = 0
    for n in range(frames(5.)):
      if n == frames(1.05):
        rig.lamp = 0
      paused += rig.step().pause
    # the light's own length to within one 0.3 s sample either way, plus the 1 s hold
    self.assertGreaterEqual(paused, frames(1.05 - 0.3 + 1.0) - 1)
    self.assertLessEqual(paused, frames(1.05 + 0.3 + 1.0))

  def test_the_abs_bit_does_nothing(self):
    self.rig.abs = True
    self.rig.long_active = True
    rule = self.rig.run(5.)
    self.assertEqual((True, False, False), (rule.abs_bit, rule.pause, rule.cancel))

  def test_the_stability_bit_alone_does_not_pause(self):
    self.rig.vsc = True
    rule = self.rig.run(1.)
    self.assertEqual((True, False), (rule.vsc_bit, rule.pause))


class TestSlipPauseCancel(unittest.TestCase):
  """Speed control only ever cancels: after more than 2 s of light, on a second light within 10 s, on the stability bit."""

  def setUp(self):
    self.rig = Rig()
    self.rig.long_active = True
    self.rig.accel = -0.1
    self.rig.run(1.)

  def _one_light(self, seconds=1.0):
    self.rig.lamp = 4
    self.rig.run(seconds)
    self.rig.lamp = 0

  def test_a_short_light_does_not_cancel(self):
    self.rig.lamp = 4
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(1.25))))
    self.rig.lamp = 0
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(12.))))

  def test_light_on_for_2_s_does_not_cancel_and_longer_does(self):
    self.rig.lamp = 4
    self.rig.step()  # the light is on from this update
    self.assertFalse(any(self.rig.step().cancel for _ in range(sp.SUSTAIN_FRAMES)))  # up to 2.00 s on
    self.assertTrue(self.rig.step().cancel)                                          # 2.01 s on
    self.assertTrue(self.rig.rule.pause)

  def test_a_break_restarts_the_2_s(self):
    self._one_light(1.9)
    rig2 = Rig()
    rig2.long_active = True
    rig2.lamp = 4
    rig2.run(1.9)
    rig2.lamp = 0
    rig2.run(10.5)  # far enough apart not to be a second light
    rig2.lamp = 4
    self.assertFalse(any(rig2.step().cancel for _ in range(frames(1.9))))

  def test_second_light_9_9_s_after_the_first_went_out_cancels(self):
    self._one_light()
    self.rig.run(9.9)  # the last of these is the 990th update with the light off
    self.rig.lamp = 4
    self.assertTrue(self.rig.step().cancel)

  def test_second_light_10_1_s_after_the_first_went_out_does_not(self):
    self._one_light()
    self.rig.run(10.1)
    self.rig.lamp = 4
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(1.25))))

  def test_the_second_light_cancels_at_any_speed(self):
    for mph in (3., 20., 45., 75.):
      rig = Rig(mph=mph)
      rig.long_active = True
      rig.lamp = 4
      rig.run(1.)
      rig.lamp = 0
      rig.run(4.)
      rig.lamp = 4
      self.assertTrue(rig.step().cancel, mph)

  def test_not_with_the_accelerator_down(self):
    self.rig.gas = True
    self.rig.lamp = 4
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(4.))))
    self._one_light(0.5)
    self.rig.run(1.)
    self.rig.lamp = 4
    self.rig.vsc = True
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(4.))))

  def test_not_when_openpilot_does_not_control_speed(self):
    self.rig.long_active = False
    self.rig.step()
    self.rig.lamp = 4
    self.rig.vsc = True
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(4.))))
    self.assertTrue(self.rig.rule.pause)  # steering is still paused

  def test_the_stability_bit_cancels_at_once(self):
    self.rig.vsc = True
    self.assertTrue(self.rig.step().cancel)
    self.assertFalse(self.rig.rule.pause)  # no light: steering is not paused by the bit

  def test_a_one_update_stability_bit_is_kept_until_openpilot_is_off(self):
    self.rig.vsc = True
    self.rig.step()
    self.rig.vsc = False
    self.assertTrue(all(self.rig.step().cancel for _ in range(3 * CRUISE_CANCEL_DELAY_FRAMES)))
    self.rig.long_active = False  # the cruise went off
    self.rig.step()
    self.assertFalse(self.rig.step().cancel)
    self.rig.long_active = True   # set again: no cancel left over
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(3.))))

  def test_a_cancel_is_kept_after_the_light_goes_out(self):
    self._one_light()
    self.rig.run(2.)
    self.rig.lamp = 4
    self.rig.step(3)
    self.rig.lamp = 0
    self.assertTrue(all(self.rig.step().cancel for _ in range(frames(3.))))

  def test_the_accelerator_ends_a_kept_cancel(self):
    self.rig.vsc = True
    self.rig.step()
    self.rig.vsc = False
    self.rig.gas = True
    self.assertFalse(self.rig.step().cancel)
    self.rig.gas = False
    self.assertFalse(any(self.rig.step().cancel for _ in range(frames(3.))))

  def test_a_car_controller_that_stopped_running_ends_it(self):
    self.rig.vsc = True
    self.assertTrue(self.rig.step().cancel)
    self.rig.controller = False
    self.assertTrue(self.rig.step(sp.CONTROL_STALE_FRAMES + 1).cancel)  # its last word is 0.5 s old on this update
    self.assertFalse(self.rig.step().cancel)

  def test_first_light_with_cruise_off_still_counts_for_the_second(self):
    self.rig.long_active = False
    self.rig.gas = True
    self.rig.step()
    self._one_light()
    self.rig.gas = False
    self.rig.long_active = True
    self.rig.run(5.)
    self.rig.lamp = 4
    self.assertTrue(self.rig.step().cancel)


class TestSlipPauseOpenpilotPullAway(unittest.TestCase):
  """openpilot pulling away by itself with wheel spin: steering stays, the request is left alone, a second light cancels."""

  def setUp(self):
    self.rig = Rig()
    self.rig.stop_then(4.)
    self.rig.openpilot_drives(1.5)
    self.rig.mph = 9.

  def _light(self, seconds=1.0):
    seen = []
    self.rig.lamp = 4
    for _ in range(frames(seconds)):
      rule = self.rig.step()
      seen.append((rule.pause, rule.cancel))
    self.rig.lamp = 0
    return seen

  def test_steering_stays_and_nothing_cancels_on_one_light(self):
    self.assertEqual({(False, False)}, set(self._light(1.2)))
    self.assertFalse(self.rig.run(3.).pause)

  def test_second_light_at_9_9_s_cancels_and_steering_still_stays(self):
    self._light()
    self.rig.mph = 6.  # crawling in traffic: still a launch
    self.rig.run(9.9)
    self.assertEqual({(False, True)}, set(self._light(0.5)))

  def test_second_light_at_10_1_s_does_not_cancel(self):
    self._light()
    self.rig.mph = 6.
    self.rig.run(10.1)
    self.assertEqual({(False, False)}, set(self._light(1.2)))

  def test_a_light_over_2_s_cancels(self):
    seen = self._light(2.5)
    self.assertEqual({(False, False)}, set(seen[:sp.SUSTAIN_FRAMES + 1]))
    self.assertEqual((False, True), seen[-1])

  def test_the_rule_never_holds_a_request_of_its_own(self):
    # the rule's whole output is two booleans (and the launch flag behind them): there is nothing in it to limit speed with
    self._light(2.5)
    rule = self.rig.rule
    self.assertEqual({"enabled", "lamp_raw", "vsc_bit", "abs_bit", "launch", "pause", "cancel"},
                     {name for name in vars(rule) if not name.startswith("_")})
    self.assertEqual(1.5, rule._accel)  # what it was told, unchanged


class TestSlipPauseSwitchOff(unittest.TestCase):
  def test_off_is_inert_and_still_reports_the_raw_values(self):
    rig = Rig(enabled=False)
    rig.long_active = True
    seen = set()
    for lamp, vsc, ab in ((4, False, False), (4, True, True), (0, True, False), (4, False, False), (0, False, False)):
      rig.lamp, rig.vsc, rig.abs = lamp, vsc, ab
      for _ in range(frames(2.5)):
        rule = rig.step()
        seen.add((rule.pause, rule.cancel))
      self.assertEqual((lamp, vsc, ab), (rule.lamp_raw, rule.vsc_bit, rule.abs_bit))
    self.assertEqual({(False, False)}, seen)

  def test_off_is_the_default(self):
    rule = SlipPause()
    rule.control(True, 0.)
    for _ in range(frames(3.)):
      rule.update([4], True, False, 20., False)
      rule.control(True, 0.)
    self.assertEqual((4, False, False), (rule.lamp_raw, rule.pause, rule.cancel))

  def test_switching_while_driving(self):
    rig = Rig(enabled=True)
    rig.long_active = True
    rig.lamp = 4
    rule = rig.run(2.5)
    self.assertEqual((True, True), (rule.pause, rule.cancel))
    rule.enabled = False
    rule = rig.step()
    self.assertEqual((False, False), (rule.pause, rule.cancel))
    rule.enabled = True
    rule = rig.step()
    self.assertEqual((True, True), (rule.pause, rule.cancel))


class TestSlipPauseStale(unittest.TestCase):
  """0x3B7 missing: no light, the feature is inert."""

  def test_no_message_ever_is_inert(self):
    rig = Rig()
    rig.lamp_alive = False
    rig.lamp = 4
    rig.long_active = True
    rule = rig.run(5.)
    self.assertEqual((0, False, False), (rule.lamp_raw, rule.pause, rule.cancel))

  def test_the_held_value_lasts_1_s_then_reads_as_no_light(self):
    rig = Rig()
    rig.lamp = 4
    rig.step()
    rig.lamp_alive = False
    rule = rig.step(sp.STALE_FRAMES)
    self.assertEqual((4, True), (rule.lamp_raw, rule.pause))
    rule = rig.step()
    self.assertEqual((0, False), (rule.lamp_raw, rule.pause))  # the pause ends at once: nothing is held on a dead signal
    self.assertFalse(rig.run(3.).pause)

  def test_the_cars_own_rate_is_never_stale(self):
    rig = Rig(lamp_every=LAMP_EVERY + 5)  # a slow 2.9 Hz
    rig.lamp = 4
    self.assertTrue(all(rig.step().pause for _ in range(frames(5.))))

  def test_the_light_after_a_gap_is_not_a_second_light(self):
    rig = Rig()
    rig.long_active = True
    rig.lamp = 4
    rig.run(0.5)
    rig.lamp_alive = False
    rig.run(sp.STALE_S + 0.5)
    rig.lamp_alive = True
    self.assertFalse(any(rig.step().cancel for _ in range(frames(1.0))))
    self.assertTrue(rig.rule.pause)

  def test_a_stale_stability_bit_is_whatever_the_parser_holds(self):
    # 0x226 is a message the car port already needs: the rule reads the bit as given, alive or not
    rig = Rig()
    rig.lamp_alive = False
    rig.long_active = True
    rig.step()
    rig.vsc = True
    self.assertTrue(rig.step().cancel)


def build_interface(car=CAR, switch=True):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  CI = CarInterface(CP, CP_SP)
  if switch and CI.CS.slip_pause is not None:
    CI.CS.slip_pause.enabled = True  # what card does with the SlipPause setting on
  return CI


class CarRig:
  """The real Toyota car port: the car's frames in, CarStateSP out, the car controller's frames out. Not a test case."""

  def __init__(self, car=CAR, switch=True):
    self.CI = build_interface(car, switch)
    self.bits = car == CAR  # the two 0x226 bits are in this car's DBC only
    self.packer = CANPacker(DBC[car][Bus.pt])
    self.CC_SP = structs.CarControlSP()
    self.CI.update([])
    self.nanos = 0
    self.n = 0
    self.kph = 80.
    self.lamp = 0
    self.lamp_alive = True
    self.vsc = 0
    self.abs = 0
    self.gas_released = 1
    self.cruise_active = True
    self.enabled = True
    self.long_active = True
    self.accel = 0.4
    self.cancel = False  # CarControl.cruiseControl.cancel

  def update(self):
    pack = self.packer.make_can_msg
    msgs = [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": self.cruise_active, "CRUISE_STATE": 8, "GAS_RELEASED": self.gas_released}),
            pack("PCM_CRUISE_2", 0, {"MAIN_ON": 1, "SET_SPEED": 100}),
            pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.kph for w in ("FL", "FR", "RL", "RR")})]
    if self.bits:
      msgs.append(pack("BRAKE_MODULE", 0, {"VSC_ACTIVE": self.vsc, "ABS_ACTIVE": self.abs}))
    if self.lamp_alive and self.n % LAMP_EVERY == 0:
      msgs.append(pack("ESP_CONTROL", 0, {"SLIP_LAMP": self.lamp}))
    self.n += 1
    self.nanos += 10_000_000
    return self.CI.update([(self.nanos, msgs)])

  def apply(self):
    CC = structs.CarControl()
    CC.enabled, CC.longActive = self.enabled, self.long_active
    CC.actuators.accel = self.accel
    CC.cruiseControl.cancel = self.cancel
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.nanos)
    return [bytes(dat) for addr, dat, bus in msgs if addr == ACC_CONTROL_ADDR and bus == 0]

  def step(self):
    """One 10 ms of the car port: (CarStateSP, the ACC_CONTROL frames sent)."""
    _, cs_sp = self.update()
    return cs_sp, self.apply()

  def run(self, seconds: float):
    out = None
    for _ in range(frames(seconds)):
      out = self.step()
    return out


class TestSlipPauseCarState(unittest.TestCase):
  """The real Toyota carstate: the car's frames in, CarStateSP out."""

  def setUp(self):
    self.rig = CarRig()
    self.rig.run(1.)

  def test_the_dbc_bits(self):
    pack = self.rig.packer.make_can_msg
    self.assertEqual(bytes((0, 0x04, 0, 0, 0, 0, 0, 0)), bytes(pack("ESP_CONTROL", 0, {"SLIP_LAMP": 4})[1]))
    self.assertEqual(bytes((0, 0x07, 0, 0, 0, 0, 0, 0)), bytes(pack("ESP_CONTROL", 0, {"SLIP_LAMP": 7})[1]))
    self.assertEqual(bytes((0, 0, 0, 0, 0x10, 0, 0, 0)), bytes(pack("BRAKE_MODULE", 0, {"VSC_ACTIVE": 1})[1]))
    self.assertEqual(bytes((0, 0, 0, 0, 0, 0, 0, 0x08)), bytes(pack("BRAKE_MODULE", 0, {"ABS_ACTIVE": 1})[1]))

  def test_idle(self):
    cs_sp, _ = self.rig.run(1.)
    self.assertEqual((0, False, False, False, False), (cs_sp.slipLamp, cs_sp.slipVscBit, cs_sp.slipAbsBit, cs_sp.slipPause,
                                                       cs_sp.slipCancel))

  def test_the_light_is_published_and_pauses(self):
    self.rig.long_active = False
    self.rig.lamp = 4
    cs_sp, _ = self.rig.run(0.4)
    self.assertEqual((4, True, False), (cs_sp.slipLamp, cs_sp.slipPause, cs_sp.slipCancel))
    self.rig.lamp = 0
    cs_sp, _ = self.rig.run(0.35)
    self.assertEqual((0, True), (cs_sp.slipLamp, cs_sp.slipPause))  # the hold
    cs_sp, _ = self.rig.run(1.0)
    self.assertFalse(cs_sp.slipPause)

  def test_the_two_bits_are_published(self):
    self.rig.long_active = False
    self.rig.abs = 1
    cs_sp, _ = self.rig.step()
    self.assertEqual((False, True, False, False), (cs_sp.slipVscBit, cs_sp.slipAbsBit, cs_sp.slipPause, cs_sp.slipCancel))
    self.rig.abs, self.rig.vsc = 0, 1
    cs_sp, _ = self.rig.step()
    self.assertEqual((True, False, False, False), (cs_sp.slipVscBit, cs_sp.slipAbsBit, cs_sp.slipPause, cs_sp.slipCancel))

  def test_the_stability_bit_cancels_with_openpilot_in_control(self):
    self.rig.vsc = 1
    self.rig.step()
    cs_sp, _ = self.rig.step()
    self.assertEqual((True, True, False), (cs_sp.slipVscBit, cs_sp.slipCancel, cs_sp.slipPause))

  def test_the_accelerator_makes_a_stop_a_launch(self):
    self.rig.kph = 0.
    self.rig.run(1.)
    self.rig.gas_released = 0
    self.rig.kph = 20.
    self.rig.run(1.)
    self.rig.lamp = 4
    seen = {self.rig.step()[0].slipPause for _ in range(frames(1.2))}
    self.assertEqual({False}, seen)
    self.assertEqual(4, self.rig.step()[0].slipLamp)

  def test_the_message_going_missing_ends_it(self):
    self.rig.long_active = False
    self.rig.lamp = 4
    self.rig.run(0.4)
    self.rig.lamp_alive = False
    cs_sp, _ = self.rig.run(0.5)
    self.assertEqual((4, True), (cs_sp.slipLamp, cs_sp.slipPause))
    cs_sp, _ = self.rig.run(1.0)
    self.assertEqual((0, False), (cs_sp.slipLamp, cs_sp.slipPause))

  def test_switch_off_publishes_the_raw_values_only(self):
    rig = CarRig(switch=False)
    rig.lamp, rig.vsc, rig.abs = 4, 1, 1
    seen = set()
    for _ in range(frames(3.)):
      cs_sp, _ = rig.step()
      seen.add((cs_sp.slipPause, cs_sp.slipCancel))
    self.assertEqual({(False, False)}, seen)
    self.assertEqual((4, True, True), (cs_sp.slipLamp, cs_sp.slipVscBit, cs_sp.slipAbsBit))

  def test_the_rule_is_off_until_card_switches_it_on(self):
    self.assertFalse(build_interface(switch=False).CS.slip_pause.enabled)

  def test_no_other_car_has_the_rule(self):
    for car in ("TOYOTA_RAV4_TSS2", "TOYOTA_HIGHLANDER", "TOYOTA_COROLLA_TSS2"):
      rig = CarRig(car)
      self.assertIsNone(rig.CI.CS.slip_pause, car)
      rig.lamp = 4
      cs_sp, _ = rig.run(0.5)
      self.assertEqual((0, False, False, False, False), (cs_sp.slipLamp, cs_sp.slipVscBit, cs_sp.slipAbsBit, cs_sp.slipPause,
                                                         cs_sp.slipCancel), car)


class TestSlipPauseCarController(unittest.TestCase):
  """The cancel joins the car controller's cancel request, behind the same brake gate and delay; the acceleration request
  is never changed."""

  def setUp(self):
    self.rig = CarRig()
    self.rig.CI.CS.out.cruiseState.enabled = True
    self.rig.run(1.)

  @staticmethod
  def _cancel_req(sent):
    return any(dat[3] & 0x01 for dat in sent)

  def _first_cancel(self, rig, seconds):
    for n in range(frames(seconds)):
      if self._cancel_req(rig.step()[1]):
        return n
    return None

  def test_no_light_no_cancel(self):
    self.assertIsNone(self._first_cancel(self.rig, 5.))

  def test_one_short_light_never_cancels(self):
    self.rig.lamp = 4
    self.assertIsNone(self._first_cancel(self.rig, 1.2))
    self.rig.lamp = 0
    self.assertIsNone(self._first_cancel(self.rig, 3.))

  def test_a_long_light_cancels_after_the_delay(self):
    self.rig.lamp = 4
    first = self._first_cancel(self.rig, 4.)
    self.assertIsNotNone(first)
    # more than 2 s of light (seen up to 0.3 s late), then the car controller's own delay
    self.assertGreater(first, sp.SUSTAIN_FRAMES + CRUISE_CANCEL_DELAY_FRAMES)
    self.assertLess(first, sp.SUSTAIN_FRAMES + LAMP_EVERY + CRUISE_CANCEL_DELAY_FRAMES + 5)

  def test_a_one_frame_stability_bit_still_cancels(self):
    self.rig.vsc = 1
    self.rig.step()
    self.rig.vsc = 0
    first = self._first_cancel(self.rig, 1.)
    self.assertIsNotNone(first)
    self.assertGreaterEqual(first, CRUISE_CANCEL_DELAY_FRAMES - 2)

  def test_the_delay_is_not_shortened(self):
    self.rig.vsc = 1
    sent = [self._cancel_req(self.rig.step()[1]) for _ in range(CRUISE_CANCEL_DELAY_FRAMES)]
    self.assertFalse(any(sent))

  def test_the_brake_gate_still_holds_it_back(self):
    self.rig.CI.CS.out.brakePressed = True
    self.rig.apply()
    self.rig.CI.CS.out.brakePressed = False
    self.rig.vsc = 1
    held = BRAKE_CLEAR_MIN_FRAMES - 5
    for _ in range(held):
      self.rig.update()
      self.rig.CI.CS.out.brakePressed = False  # the carstate reads no brake from these frames anyway
      self.assertFalse(self._cancel_req(self.rig.apply()))
    self.assertIsNotNone(self._first_cancel(self.rig, 1.))

  def test_not_with_openpilot_speed_control_off(self):
    self.rig.enabled = self.rig.long_active = False
    self.rig.cruise_active = False
    self.rig.CI.CS.out.cruiseState.enabled = False
    self.rig.run(0.1)
    self.rig.lamp, self.rig.vsc = 4, 1
    self.assertIsNone(self._first_cancel(self.rig, 4.))

  def test_switch_off_never_cancels(self):
    rig = CarRig(switch=False)
    rig.lamp, rig.vsc = 4, 1
    self.assertIsNone(self._first_cancel(rig, 5.))

  def test_the_acceleration_request_is_never_changed(self):
    # two cars, the same in everything but the slip indicator: every ACC_CONTROL frame is the same until the cancel, and
    # from then on differs only in the cancel bit and the checksum
    wet, dry = CarRig(), CarRig()
    for rig in (wet, dry):
      rig.kph = 0.
      rig.run(0.5)
      rig.kph, rig.accel = 12., 1.5  # openpilot pulling away by itself
    wet.lamp = 4
    compared = cancelled = 0
    for _ in range(frames(4.)):
      a, b = wet.step()[1], dry.step()[1]
      self.assertEqual(len(a), len(b))
      for x, y in zip(a, b, strict=True):
        compared += 1
        self.assertEqual(x[:3], y[:3])        # ACCEL_CMD and the bits beside it
        self.assertEqual(x[3] & 0xFE, y[3] & 0xFE)
        self.assertEqual(x[4:7], y[4:7])
        self.assertFalse(y[3] & 0x01)
        if x[3] & 0x01:
          cancelled += 1
        else:
          self.assertEqual(x, y)
    self.assertGreater(compared, 100)
    self.assertGreater(cancelled, 0)  # the light lasted more than 2 s here
    self.assertGreater(int.from_bytes(a[-1][:2], "big", signed=True) if a else 1, 0)

  def test_the_request_through_one_short_light_is_byte_for_byte_the_same(self):
    wet, dry = CarRig(), CarRig()
    for rig in (wet, dry):
      rig.kph = 0.
      rig.run(0.5)
      rig.kph, rig.accel = 12., 1.5
    for n in range(frames(4.)):
      wet.lamp = 4 if frames(0.5) <= n < frames(1.6) else 0
      cs_sp, a = wet.step()
      self.assertEqual(a, dry.step()[1])
      self.assertEqual((False, False), (cs_sp.slipPause, cs_sp.slipCancel))  # a launch: steering stays too

  def test_other_cars_are_untouched(self):
    rig = CarRig("TOYOTA_RAV4_TSS2")
    rig.CI.CS.out.cruiseState.enabled = True
    rig.lamp, rig.vsc = 4, 1
    self.assertIsNone(self._first_cancel(rig, 4.))


if __name__ == "__main__":
  unittest.main()
