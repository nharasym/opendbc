"""HL-FEAT(low-set-speed): "Cruise Below 18". The rule (opendbc/sunnypilot/car/toyota/low_set_speed.py) on the lever and
dash sequences measured on the car, the car-start latch, the real carstate from frames to CarStateSP, and the car
controller's one frame for the comma's number on the dash (0x399).

The rule tests drive it the way the carstate does: one update every 10 ms and a 0x361 frame every sixth update (the car
sends one every 64.5 ms). The car's own answers (its dash number, its cruise state) are written out in each test, because
the rule is about how it reads them.
"""
import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.values import DBC, ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_low_set_speed, setup_interfaces
from opendbc.sunnypilot.car.toyota import low_set_speed as lss
from opendbc.sunnypilot.car.toyota.low_set_speed import LeverPulse, LowSetSpeed
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_MASK
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

CAR = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
FRAME_EVERY = 6  # updates between two 0x361 frames in these tests
ON = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedDash": False}
ON_DASH = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedDash": True}
SM_EVERY = 100  # updates between two 0x399 frames of the car's in these tests (it sends one every 1.02 s, and on a change)


def true_ms(dash_mph: float) -> float:
  """The true speed (m/s) at which the dash numbers the speed as dash_mph."""
  return lss.dash_to_true_kph(dash_mph) * CV.KPH_TO_MS


def lever_frame(main=True, active=True, minus=False, plus=False, tail=(0x2A, 0x00, 0x00, 0x56, 28, 27, 0x64)) -> bytes:
  """A 0x361 frame as the car sends it: byte0 bit7 always set, bit2 main, bit1 active, bit4 "-", bit5 "+"."""
  return bytes((0x80 | (0x04 if main else 0) | (0x02 if active else 0) | (0x10 if minus else 0) | (0x20 if plus else 0), *tail))


def sm_frame(number=25, main=True, state=6, lines=3, fault=False, b0_rest=0x00, b2=0x00, tail=bytes(4)) -> bytes:
  """A 0x399 PCM_CRUISE_SM frame as the car sends it: byte0 bit4 MAIN_ON, byte1 CRUISE_CONTROL_STATE (low nibble),
  DISTANCE_LINES (bits 5-6) and TEMP_ACC_FAULTED (bit 7), byte3 UI_SET_SPEED. 0x10 0x66 is main on, active, three lines."""
  return bytes((b0_rest | (0x10 if main else 0), state | (lines << 5) | (0x80 if fault else 0), b2, number)) + bytes(tail)


class Rig:
  """One LowSetSpeed and the car around it. Not a test case: the tests hold one each."""

  def __init__(self, floor=5, dash_shown=False, active=True, dash=18):
    self.rule = LowSetSpeed(floor, dash_shown)
    self.main = True      # cruise main
    self.active = active  # CRUISE_ACTIVE
    self.state = 8        # CRUISE_STATE
    self.dash: int | None = dash  # UI_SET_SPEED in mph, None = the dash is not in miles
    self.v_ego = true_ms(25)
    self.standstill = False
    self.gas = False
    self.minus = False    # the lever as the car reports it
    self.plus = False
    self.frames = True    # the car sends 0x361
    self.sm = True        # the car sends 0x399 (every SM_EVERY updates and on a change of what it says)
    self.sm_state = None  # its CRUISE_CONTROL_STATE: None = as the cruise is (6 active, 2 armed, 0 main off)
    self._sm_last = b""
    self.t = 0
    self.shown: list[int] = []  # dash_show in every update
    self.samples(10)

  def sm_now(self) -> bytes:
    state = self.sm_state if self.sm_state is not None else (6 if self.active else 2) if self.main else 0
    return sm_frame(self.dash if self.dash is not None else 40, self.main, state)

  def step(self, n=1) -> None:
    for _ in range(n):
      packets = []
      if self.frames and self.t % FRAME_EVERY == 0:
        packets = [(self.t, [(lss.LEVER_ADDR, lever_frame(self.main, self.active, self.minus, self.plus), lss.LEVER_BUS)])]
      sm = self.sm_now()
      if self.sm and (self.t % SM_EVERY == 0 or sm != self._sm_last):
        packets.append((self.t, [(lss.SM_ADDR, sm, lss.SM_BUS)]))
        self._sm_last = sm
      self.rule.feed_frames(packets)
      self.rule.update(self.main, self.active, self.state, self.dash, self.v_ego, self.standstill, self.gas)
      self.shown.append(self.rule.dash_show)
      self.after_update()
      self.t += 1

  def after_update(self) -> None:
    """Called after every update: a subclass checks what the rule holds there."""

  def samples(self, n=1) -> None:
    self.step(n * FRAME_EVERY)

  def before_frame(self, updates: int) -> None:
    """Run on until the next 0x361 frame is this many updates away (a multiple of FRAME_EVERY: it comes with the next
    update). For what reaches the carstate ahead of the lever."""
    while (self.t + updates) % FRAME_EVERY:
      self.step()

  def pulse(self, lever: str, samples=7, dash=None, dash_at=1) -> None:
    """One lever pulse of this many 0x361 samples, then three clear. dash: the number the car changes to at sample
    dash_at, as it does for a click it took."""
    setattr(self, lever, True)
    for i in range(samples):
      if dash is not None and i == dash_at:
        self.dash = dash
      self.samples(1)
    setattr(self, lever, False)
    self.samples(3)

  def engage(self, lever: str, dash=None) -> None:
    """The lever engages the cruise the way the car does it: the bit two samples ahead of CRUISE_ACTIVE."""
    setattr(self, lever, True)
    self.samples(2)
    if dash is not None:
      self.dash = dash
    self.active = True
    self.samples(5)
    setattr(self, lever, False)
    self.samples(3)

  def brake(self) -> None:
    self.active = False
    self.samples(5)


def rig_holding_14(**kwargs) -> Rig:
  """Four clicks down from the car's 18, the last of them more than a second ago."""
  rig = Rig(**kwargs)
  for _ in range(4):
    rig.pulse("minus")
  rig.samples(15)
  return rig


def build_interface(params=None, car=CAR, hybrid=True, flags_sp=0):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  if params is not None:
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
  CP_SP.flags |= int(flags_sp)
  return CarInterface(CP, CP_SP)


class TestLowSetSpeedNumbers(unittest.TestCase):
  def test_flag_bits(self):
    self.assertEqual(2 ** 19, ToyotaFlagsSP.LOW_SET_SPEED.value)
    self.assertEqual(2 ** 18, ToyotaFlagsSP.LOW_SET_SPEED_DASH.value)
    self.assertEqual(0x40, ToyotaSafetyFlagsSP.DASH_SPEED)
    self.assertEqual(0, ToyotaSafetyFlagsSP.DASH_SPEED & TORQUE_CAP_MASK)

  def test_floor_bits_are_clear_of_every_flag(self):
    self.assertEqual(0xF << 24, lss.FLOOR_FLAGS_MASK)
    self.assertLess(lss.FLOOR_FLAGS_MASK, 2 ** 32)  # CarParamsSP.flags is UInt32
    for member in ToyotaFlagsSP:
      self.assertEqual(0, member.value & lss.FLOOR_FLAGS_MASK, member.name)

  def test_floor_code_round_trip(self):
    self.assertEqual((5, 17, 5), (lss.FLOOR_MIN_MPH, lss.FLOOR_MAX_MPH, lss.FLOOR_DEFAULT_MPH))
    self.assertEqual(0, lss.flags_floor_code(5))
    self.assertEqual(12 << 24, lss.flags_floor_code(17))
    for floor in range(5, 18):
      code = lss.flags_floor_code(floor)
      self.assertEqual(code, code & lss.FLOOR_FLAGS_MASK)
      self.assertEqual(floor, lss.floor_from_flags(code | ToyotaFlagsSP.LOW_SET_SPEED.value | ToyotaFlagsSP.LOW_SET_SPEED_DASH.value))

  def test_floor_code_out_of_range(self):
    self.assertEqual(lss.flags_floor_code(5), lss.flags_floor_code(0))
    self.assertEqual(lss.flags_floor_code(5), lss.flags_floor_code(-3))
    self.assertEqual(lss.flags_floor_code(17), lss.flags_floor_code(18))
    self.assertEqual(lss.flags_floor_code(17), lss.flags_floor_code(99))
    self.assertEqual(5, lss.floor_from_flags(0))
    self.assertEqual(17, lss.floor_from_flags(lss.FLOOR_FLAGS_MASK))  # codes 13-15: the narrowest feature
    self.assertEqual(17, lss.floor_from_flags(13 << 24))

  def test_dash_line_is_the_cars(self):
    # the PCM's own km/h for a dash number reached with the lever, as logged
    logged = {18: 28, 19: 29, 20: 31, 21: 32, 22: 34, 23: 36, 24: 37, 25: 39, 26: 40, 27: 42, 28: 43, 29: 45, 30: 46, 35: 54}
    self.assertEqual(logged, {mph: round(lss.dash_to_true_kph(mph)) for mph in logged})
    self.assertAlmostEqual(1.609344 * 0.96, lss.DASH_KPH_PER_MPH, places=9)

  def test_low_speeds_continue_the_line_below_18(self):
    self.assertAlmostEqual(26.26, lss.dash_to_true_kph(17), places=1)
    self.assertAlmostEqual(7.72, lss.dash_to_true_kph(5), places=1)
    self.assertLess(lss.dash_to_true_kph(17), 28)  # always below the car's own lowest speed

  def test_dash_number_inverts_the_line(self):
    for mph in range(1, 40):
      self.assertEqual(mph, lss.dash_number(true_ms(mph)))
    self.assertEqual(12, lss.dash_number(true_ms(12.4)))
    self.assertEqual(13, lss.dash_number(true_ms(12.6)))
    self.assertEqual(0, lss.dash_number(0.))

  def test_dash_number_of_no_speed(self):
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(float("nan")))
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(-3.))
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(float("inf")))
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(500.))

  def test_timing_constants(self):
    # in the logs a single click is 7 or 8 samples: it must stay one step, and one clear sample ends a pulse
    self.assertGreater(lss.REPEAT_START_SAMPLES, 8)
    self.assertEqual((2, 1, 10, 4), (lss.PRESS_SAMPLES, lss.RELEASE_SAMPLES, lss.REPEAT_START_SAMPLES, lss.REPEAT_EVERY_SAMPLES))
    # the dash number: 20 Hz from a car's frame no older than 1.2 s (it comes every 1.02-1.03 s), within the panda's 30
    # sends per frame of the car's (1.5 s at 20 Hz)
    self.assertEqual((5, 120, 30), (lss.DASH_SEND_EVERY, lss.DASH_FRAME_MAX_AGE, lss.DASH_SENDS_PER_FRAME))
    self.assertLess(lss.DASH_FRAME_MAX_AGE // lss.DASH_SEND_EVERY + 1, lss.DASH_SENDS_PER_FRAME)
    # a lever sample may follow what its press caused: by two updates in the logs, and by a lost 0x361 frame more
    self.assertEqual(15, lss.LEVER_LATE_FRAMES)
    self.assertLess(lss.LEVER_LATE_FRAMES, lss.ENGAGE_SETTLE_FRAMES)  # the wait after an engage ends before the car's number counts

  def test_the_timing_constants_the_tests_only_name(self):
    # the other tests use these by name, so a changed number moves the test with it: each is held to its value here. In
    # carstate updates (10 ms): the car's number may still settle for 0.2 s after an engage, and the lever reads as let
    # go after 0.3 s without a 0x361 frame (the car's longest gap is 0.14 s)
    self.assertEqual(20, lss.ENGAGE_SETTLE_FRAMES)
    self.assertEqual(30, lss.LEVER_TIMEOUT_FRAMES)
    self.assertEqual(130, lss.DASH_MAX_MPH)  # the highest number taken for a reading of the car's dash

  def test_a_speed_just_below_zero_is_no_speed(self):
    # the filtered speed can dip a little below zero as the car stops: never a speed to hold, however small
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(-0.01))
    self.assertEqual(lss.DASH_MAX_MPH, lss.dash_number(-0.3))

  def test_flag_bits_above_the_floor_code_do_not_change_the_floor(self):
    for floor in (5, 9, 17):
      self.assertEqual(floor, lss.floor_from_flags(lss.flags_floor_code(floor) | 2 ** 28 | 2 ** 31), floor)


class TestLeverPulse(unittest.TestCase):
  def setUp(self):
    self.lever = LeverPulse()

  def _samples(self, bits, dash=18, counts=True):
    for bit in bits:
      self.lever.tick()
      self.lever.sample(bool(bit), dash, counts)

  def test_starts_released(self):
    self.assertFalse(self.lever.pressed)
    self.assertEqual(0, self.lever.steps)
    self.assertEqual(lss.AGE_MAX, self.lever.since)

  def test_one_sample_is_not_a_pulse(self):
    self._samples([1])
    self.assertFalse(self.lever.pressed)
    self.assertEqual(0, self.lever.steps)
    self._samples([0, 0])
    self.assertEqual(0, self.lever.steps)

  def test_two_samples_begin_a_pulse(self):
    self._samples([1, 1])
    self.assertTrue(self.lever.pressed)
    self.assertEqual(1, self.lever.steps)

  def test_a_click_is_one_step(self):
    for length in (7, 8, 9):
      self.lever.reset()
      self._samples([1] * length)
      self.assertEqual(1, self.lever.steps, length)

  def test_a_long_pulse_repeats(self):
    worth = {}
    for length in (9, 10, 11, 13, 14, 17, 18, 22, 26):
      self.lever.reset()
      self._samples([1] * length)
      worth[length] = self.lever.steps
    self.assertEqual({9: 1, 10: 2, 11: 2, 13: 2, 14: 3, 17: 3, 18: 4, 22: 5, 26: 6}, worth)

  def test_one_clear_sample_ends_a_pulse(self):
    self._samples([1, 1, 1])
    self.assertTrue(self.lever.pressed)
    self._samples([0])
    self.assertFalse(self.lever.pressed)
    self.assertEqual((0, 0), (self.lever.steps, self.lever.run))

  def test_one_clear_sample_splits_two_clicks(self):
    # in the drive logs two clicks can be that close: never one pulse of their samples added up
    self._samples([1] * 7 + [0] + [1] * 8)
    self.assertTrue(self.lever.pressed)
    self.assertEqual((8, 8, 1), (self.lever.samples, self.lever.run, self.lever.steps))

  def test_a_new_pulse_starts_from_nothing(self):
    self._samples([1] * 12, dash=20, counts=True)
    self.lever.applied, self.lever.car_steps = 2, 1
    self._samples([0, 0])
    self._samples([1], dash=18, counts=False)
    self.assertEqual((1, 0, 0), (self.lever.samples, self.lever.applied, self.lever.car_steps))
    self.assertEqual((18, False), (self.lever.first_dash, self.lever.first_counts))

  def test_the_first_sample_decides_for_the_whole_pulse(self):
    self._samples([1], dash=19, counts=False)
    self._samples([1] * 5, dash=18, counts=True)
    self.assertEqual((19, False), (self.lever.first_dash, self.lever.first_counts))

  def test_a_pulse_is_a_click_or_a_set_never_both(self):
    for counts, is_set, expected in ((True, False, (True, False)), (True, True, (False, True)), (False, True, (False, False)),
                                     (False, False, (False, False))):
      self.lever.reset()
      self.lever.tick()
      self.lever.sample(True, 18, counts, is_set)
      self.lever.tick()
      self.lever.sample(True, 18, not counts, not is_set)  # later samples change nothing
      self.assertEqual(expected, (self.lever.first_counts, self.lever.first_set), (counts, is_set))

  def test_since_counts_updates_from_the_last_set_sample(self):
    self._samples([1, 1])
    self.assertEqual(0, self.lever.since)
    for _ in range(7):
      self.lever.tick()
    self.assertEqual(7, self.lever.since)
    for _ in range(lss.AGE_MAX * 2):
      self.lever.tick()
    self.assertEqual(lss.AGE_MAX, self.lever.since)


class TestLowSetSpeedEnter(unittest.TestCase):
  """ENTER a): a "-" pulse that began with the car's number already on 18."""

  def setUp(self):
    self.rig = Rig()
    self.rule = self.rig.rule

  def test_nothing_without_the_lever(self):
    self.rig.samples(50)
    self.assertEqual((0, False, 0., 0.), (self.rule.target, self.rule.active, self.rule.low_speed, self.rule.low_speed_cluster))

  def test_a_click_at_18_holds_17(self):
    self.rig.pulse("minus")
    self.assertEqual(17, self.rule.target)
    self.assertTrue(self.rule.active)
    self.assertAlmostEqual(17 * lss.DASH_KPH_PER_MPH / 3.6, self.rule.low_speed, places=6)
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, self.rule.low_speed_cluster, places=6)

  def test_the_step_comes_with_the_second_sample(self):
    self.rig.minus = True
    self.rig.samples(1)
    self.assertEqual(0, self.rule.target)
    self.rig.samples(1)
    self.assertEqual(17, self.rule.target)

  def test_three_clicks(self):
    for _ in range(3):
      self.rig.pulse("minus")
    self.assertEqual(15, self.rule.target)

  def test_two_clicks_one_clear_sample_apart_are_two_steps(self):
    self.rig.minus = True
    self.rig.samples(7)
    self.rig.minus = False
    self.rig.samples(1)
    self.assertEqual(17, self.rule.target)
    self.rig.minus = True
    self.rig.samples(8)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(16, self.rule.target)

  def test_eight_sample_clicks_are_one_step_each(self):
    self.rig.pulse("minus", samples=8)
    self.rig.pulse("minus", samples=8)
    self.assertEqual(16, self.rule.target)

  def test_a_click_from_19_only_reaches_the_cars_18(self):
    self.rig.dash = 19
    self.rig.samples(5)
    self.rig.pulse("minus", dash=18)
    self.assertEqual(0, self.rule.target)
    self.rig.pulse("minus")  # the next click begins on 18
    self.assertEqual(17, self.rule.target)

  def test_a_click_from_19_never_enters_however_early_the_cars_18_comes(self):
    # the car's number travels in a faster message than the lever: in the drive logs a click's new number reached the
    # carstate together with the click's first sample once, and an update ahead of it once (both far above 18)
    for lead in (0, 1, 2):
      rig = Rig(dash=19)
      rig.before_frame(lead)
      rig.dash = 18
      rig.step(lead)
      rig.pulse("minus")
      self.assertEqual(0, rig.rule.target, lead)
      rig.pulse("minus")  # the next click begins on a standing 18
      self.assertEqual(17, rig.rule.target, lead)

  def test_the_18_must_have_been_standing(self):
    for still, target in ((lss.LEVER_LATE_FRAMES - 1, 0), (lss.LEVER_LATE_FRAMES, 17)):
      rig = Rig(dash=19)
      rig.before_frame(still)
      rig.dash = 18
      rig.step(still)
      rig.pulse("minus")
      self.assertEqual(target, rig.rule.target, still)

  def test_quick_clicks_from_19_do_not_enter_in_the_same_pulse(self):
    self.rig.dash = 19
    self.rig.samples(5)
    self.rig.pulse("minus", samples=14, dash=18)  # three quick clicks read as one pulse; the car took the first
    self.assertEqual(0, self.rule.target)

  def test_a_lever_held_down_from_25_stops_at_the_cars_18(self):
    self.rig.dash = 25
    self.rig.samples(5)
    self.rig.minus = True
    self.rig.samples(9)
    self.rig.dash = 20  # the car's hold: down to the next multiple of five, then to its floor
    self.rig.samples(11)
    self.rig.dash = 18
    self.rig.samples(30)
    self.assertEqual(0, self.rule.target)
    self.rig.minus = False
    self.rig.samples(3)
    self.rig.pulse("minus")
    self.assertEqual(17, self.rule.target)

  def test_with_the_accelerator_down_well_over_18_the_lever_is_the_cars_set(self):
    for dash_speed in (22, 25):  # from 4 over, the car sets its own number to the speed driven: no entry
      rig = Rig()
      rig.gas = True
      rig.v_ego = true_ms(dash_speed)
      rig.pulse("minus", dash=dash_speed)
      self.assertEqual((0, False), (rig.rule.target, rig.rule.active), dash_speed)
    self.rig.gas = True  # nor when the car's number stays where it is
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_with_the_accelerator_down_near_18_it_is_minus(self):
    self.rig.gas = True  # 3 over the car's 18: "-" on the car too, which has nothing below 18 to show for it
    self.rig.v_ego = true_ms(21)
    self.rig.pulse("minus")
    self.assertEqual(17, self.rule.target)
    self.rig.v_ego = true_ms(15)
    self.rig.pulse("minus")
    self.assertEqual(16, self.rule.target)

  def test_not_standing(self):
    self.rig.standstill = True
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_a_minus_that_begins_as_the_car_starts_moving_does_not_count(self):
    self.rig.standstill = True
    self.rig.samples(3)
    self.rig.before_frame(0)
    self.rig.standstill = False  # moving in the very update of the first "-" sample: the state before it decides
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)
    self.rig.pulse("minus")
    self.assertEqual(17, self.rule.target)

  def test_not_in_the_standstill_hold_or_its_transition(self):
    for state in (7, 11):
      self.rig.state = state
      self.rig.samples(2)
      self.rig.pulse("minus")
      self.assertEqual(0, self.rule.target, state)

  def test_not_in_a_non_adaptive_state(self):
    for state in (1, 2, 3, 4, 5, 6):
      self.rig.state = state
      self.rig.samples(2)
      self.rig.pulse("minus")
      self.assertEqual(0, self.rule.target, state)

  def test_not_on_the_way_out(self):
    # after a cancel the car keeps CRUISE_ACTIVE set for up to 1.7 s, in state 0
    self.rig.state = 0
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_the_click_states_count(self):
    # 9 and 10 follow lever clicks and can stay for seconds: the next click still counts
    self.rig.state = 10
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(17, self.rule.target)
    self.rig.state = 9
    self.rig.pulse("minus")
    self.assertEqual(16, self.rule.target)

  def test_a_pulse_that_began_in_the_hold_never_counts(self):
    self.rig.state = 7
    self.rig.samples(2)
    self.rig.minus = True
    self.rig.samples(3)
    self.rig.state = 8  # the car left its hold under the same pulse
    self.rig.samples(20)
    self.assertEqual(0, self.rule.target)

  def test_not_with_the_cruise_off(self):
    rig = Rig(active=False)
    rig.pulse("minus")
    self.assertEqual(0, rig.rule.target)
    self.assertFalse(rig.rule.active)

  def test_not_with_cruise_main_off(self):
    self.rig.main = False
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_not_unless_the_dash_is_in_miles(self):
    self.rig.dash = None
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_a_one_sample_blip_is_nothing(self):
    self.rig.minus = True
    self.rig.samples(1)
    self.rig.minus = False
    self.rig.samples(5)
    self.assertEqual(0, self.rule.target)

  def test_a_held_lever_keeps_going_down(self):
    self.rig.minus = True
    self.rig.samples(9)
    self.assertEqual(17, self.rule.target)
    self.rig.samples(1)
    self.assertEqual(16, self.rule.target)
    self.rig.samples(3)
    self.assertEqual(16, self.rule.target)
    self.rig.samples(1)
    self.assertEqual(15, self.rule.target)
    self.rig.samples(4)
    self.assertEqual(14, self.rule.target)

  def test_two_quick_clicks_in_one_pulse_are_two_steps(self):
    self.rig.pulse("minus", samples=11)
    self.assertEqual(16, self.rule.target)

  def test_a_held_lever_stops_at_the_floor(self):
    self.rig.minus = True
    self.rig.samples(120)
    self.assertEqual(5, self.rule.target)
    self.assertTrue(self.rule.active)

  def test_the_floor_setting(self):
    rig = Rig(floor=12)
    for _ in range(9):
      rig.pulse("minus")
    self.assertEqual(12, rig.rule.target)

  def test_the_floor_is_kept_in_its_range(self):
    self.assertEqual(5, LowSetSpeed(0).floor)
    self.assertEqual(17, LowSetSpeed(40).floor)
    self.assertEqual(9, LowSetSpeed(9).floor)

  def test_the_other_bus_and_other_lengths_are_not_the_lever(self):
    rule = self.rule
    for _ in range(20):
      rule.feed_frames([(0, [(lss.LEVER_ADDR, lever_frame(minus=True), 2), (lss.LEVER_ADDR, lever_frame(minus=True), 128),
                             (lss.LEVER_ADDR, lever_frame(minus=True)[:7], 0), (0x362, lever_frame(minus=True), 0)])])
      rule.update(True, True, 8, 18, true_ms(25), False, False)
    self.assertEqual(0, rule.target)
    self.assertFalse(rule.minus)

  def test_several_frames_in_one_update_are_read_in_order(self):
    rule = self.rule
    rule.feed_frames([(0, [(lss.LEVER_ADDR, lever_frame(minus=True), 0)]), (1, [(lss.LEVER_ADDR, lever_frame(minus=True), 0)])])
    rule.update(True, True, 8, 18, true_ms(25), False, False)
    self.assertEqual(17, rule.target)
    self.assertTrue(rule.minus)
    rule.feed_frames([(2, [(lss.LEVER_ADDR, lever_frame(minus=True), 0), (lss.LEVER_ADDR, lever_frame(), 0)])])
    rule.update(True, True, 8, 18, true_ms(25), False, False)
    self.assertFalse(rule.minus)  # the latest frame
    self.assertEqual(0, rule.frame_age)

  def test_only_bits_4_and_5_are_the_lever(self):
    # byte0 of the car's frame with no lever: reverse (bit0), the car's cancel transition (bit3), bit6, cruise main off
    for byte0 in (0x87, 0x8E, 0xC6, 0x80):
      self.rule.feed_frames([(0, [(lss.LEVER_ADDR, bytes((byte0,)) + lever_frame()[1:], lss.LEVER_BUS)])])
      self.rule.update(True, True, 8, 18, true_ms(25), False, False)
      self.assertEqual((False, False), (self.rule.minus, self.rule.plus), hex(byte0))
    self.assertEqual(0, self.rule.target)

  def test_a_minus_report_running_on_after_plus_counts_as_a_held_minus(self):
    # "-" at 18 holds 17. "+" inside its stretched report (the car shows both bits) takes the car to 19 and the low speed
    # to 18: no hand-back since r93. The "-" bit running on to its tenth sample is then read as a held "-" (one more step,
    # as for any "-" pulse of that length): one click short, under the car's number, never above it
    self.rig.minus = True
    self.rig.samples(6)
    self.assertEqual(17, self.rule.target)
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(1)
    self.assertEqual((18, True), (self.rule.target, self.rule.active))
    self.rig.samples(4)
    self.rig.minus = self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((17, True), (self.rule.target, self.rule.active))

  def test_a_click_at_speed_is_no_entry_whatever_stood_on_the_dash_before(self):
    # 18 stood on the dash until the brake. SET at 70 puts the car's own 73 there, and a "-" click then is the car's
    # own click down to 72: a number that high is still a reading, never "the 18 from before"
    self.rig.brake()
    self.rig.v_ego = true_ms(73)
    self.rig.engage("minus", dash=73)
    self.rig.samples(15)
    self.rig.pulse("minus", dash=72)
    self.assertEqual((0, False), (self.rule.target, self.rule.active))
    self.rig.pulse("minus", dash=71)
    self.assertEqual((0, False), (self.rule.target, self.rule.active))

  def test_two_frames_handed_over_in_one_packet_are_two_samples(self):
    # an update that comes late hands over two of the car's frames at once: both are read, in order
    minus, idle = lever_frame(minus=True), lever_frame()
    self.rule.feed_frames([(0, [(lss.LEVER_ADDR, minus, lss.LEVER_BUS), (lss.LEVER_ADDR, minus, lss.LEVER_BUS)])])
    self.rule.update(True, True, 8, 18, true_ms(25), False, False)
    self.assertEqual((17, True), (self.rule.target, self.rule.minus))
    self.rule.feed_frames([(0, [(lss.LEVER_ADDR, minus, lss.LEVER_BUS), (lss.LEVER_ADDR, idle, lss.LEVER_BUS)])])
    self.rule.update(True, True, 8, 18, true_ms(25), False, False)
    self.assertEqual((17, False, 0), (self.rule.target, self.rule.minus, self.rule.frame_age))


class TestLowSetSpeedSet(unittest.TestCase):
  """ENTER b): SET engages the cruise while moving below 18."""

  def setUp(self):
    self.rig = Rig(active=False)
    self.rule = self.rig.rule

  def test_set_holds_the_speed_you_are_at(self):
    self.rig.v_ego = true_ms(12.2)
    self.rig.engage("minus", dash=19)  # the car itself lands on 19
    self.assertEqual(12, self.rule.target)
    self.assertTrue(self.rule.active)
    self.assertAlmostEqual(12 * CV.MPH_TO_MS, self.rule.low_speed_cluster, places=6)

  def test_set_rounds_to_the_nearest_number(self):
    self.rig.v_ego = true_ms(16.6)
    self.rig.engage("minus", dash=19)
    self.assertEqual(17, self.rule.target)

  def test_set_just_below_18(self):
    self.rig.v_ego = true_ms(17.4)
    self.rig.engage("minus", dash=19)
    self.assertEqual(17, self.rule.target)

  def test_set_at_18_is_the_cars_own_speed(self):
    self.rig.v_ego = true_ms(17.6)  # the dash numbers it 18
    self.rig.engage("minus", dash=19)
    self.assertEqual(0, self.rule.target)

  def test_set_at_speed_is_the_cars_own_speed(self):
    self.rig.v_ego = true_ms(40)
    self.rig.engage("minus", dash=40)
    self.assertEqual(0, self.rule.target)
    self.assertFalse(self.rule.active)

  def test_set_below_the_floor_holds_the_floor(self):
    self.rig.v_ego = true_ms(3)
    self.rig.engage("minus", dash=19)
    self.assertEqual(5, self.rule.target)

  def test_set_below_a_higher_floor(self):
    rig = Rig(floor=10, active=False)
    rig.v_ego = true_ms(7)
    rig.engage("minus", dash=19)
    self.assertEqual(10, rig.rule.target)

  def test_set_standing_is_the_cars_own_speed(self):
    self.rig.v_ego = 0.
    self.rig.standstill = True
    self.rig.engage("minus", dash=19)
    self.assertEqual(0, self.rule.target)

  def test_the_engaging_press_never_also_steps(self):
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.dash, self.rig.active = 19, True
    self.rig.samples(30)  # SET held on
    self.assertEqual(12, self.rule.target)

  def test_the_cars_number_arriving_late_does_not_step(self):
    # the dash showed a remembered 25 and takes its 19 a moment after the engage: neither a click nor a new set speed
    self.rig.dash = 25
    self.rig.samples(3)
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.step(10)
    self.rig.dash = 19
    self.rig.samples(10)
    self.rig.minus = False
    self.rig.samples(5)
    self.assertEqual(12, self.rule.target)

  def test_the_engaging_press_ignores_the_cars_number_however_late(self):
    self.rig.dash = 25
    self.rig.samples(3)
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.samples(8)  # past the settle time, SET still held
    self.rig.dash = 19
    self.rig.samples(4)
    self.assertEqual(12, self.rule.target)

  def test_the_cars_number_rising_late_under_the_held_set_keeps_the_speed(self):
    # the dash showed 18 and takes the SET's own 19 well after the engage, the lever still down: part of that SET
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.samples(8)
    self.rig.dash = 19
    self.rig.samples(6)
    self.rig.minus = False
    self.rig.samples(10)
    self.assertEqual(12, self.rule.target)
    self.assertTrue(self.rule.active)

  def test_the_cars_number_rising_after_set_was_let_go_keeps_the_speed(self):
    # since r93 a higher number of the car's with no lever only raises the hidden limit: handing back would speed up
    self.rig.v_ego = true_ms(12)
    self.rig.engage("minus", dash=19)
    self.assertEqual(12, self.rule.target)
    self.rig.samples(5)
    self.rig.dash = 24  # a new set speed from somewhere else, no lever
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(12, self.rule.target)  # a "+" may still be on its way
    self.rig.step(1)
    self.assertEqual((12, True), (self.rule.target, self.rule.active))
    self.rig.samples(20)
    self.assertEqual((12, True), (self.rule.target, self.rule.active))

  def test_set_seen_only_after_the_engage_still_holds_the_speed(self):
    # never so in the drive logs (SET was always seen first), but the lever's message is the slower one
    self.rig.v_ego = true_ms(12)
    self.rig.before_frame(2)
    self.rig.active = self.rig.minus = True
    self.rig.step(2)
    self.assertEqual(0, self.rule.target)
    self.rig.dash = 19
    self.rig.samples(30)  # SET held on: the engaging press never also steps
    self.assertEqual((12, True), (self.rule.target, self.rule.active))

  def test_set_standing_seen_only_after_the_engage_is_the_cars_own_speed(self):
    self.rig.v_ego = 0.
    self.rig.standstill = True
    self.rig.before_frame(2)
    self.rig.active = self.rig.minus = True
    self.rig.dash = 19
    self.rig.samples(8)
    self.assertEqual(0, self.rule.target)

  def test_engage_without_a_lever_is_the_cars_own_speed(self):
    self.rig.v_ego = true_ms(12)
    self.rig.active = True
    self.rig.samples(10)
    self.assertEqual(0, self.rule.target)

  def test_engage_with_both_levers_is_the_cars_own_speed(self):
    self.rig.v_ego = true_ms(12)
    self.rig.minus = self.rig.plus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.samples(5)
    self.assertEqual(0, self.rule.target)

  def test_set_let_go_as_the_car_engages_still_holds_the_speed(self):
    # in 2 of the 514 logged SET engages the car engaged only as a held SET was let go: the lever's clear sample came in
    # the update of the engage, or three updates ahead of it
    for ahead in (0, 3):
      rig = Rig(active=False)
      rig.v_ego = true_ms(12)
      rig.minus = True
      rig.samples(13)
      rig.minus = False
      rig.dash = 19
      rig.step(ahead)
      rig.active = True
      rig.step(1)
      self.assertEqual((12, True), (rig.rule.target, rig.rule.active), ahead)
      rig.samples(40)
      self.assertEqual((12, True), (rig.rule.target, rig.rule.active), ahead)

  def test_a_set_press_that_ended_earlier_did_not_engage_it(self):
    # SET last seen down LEVER_LATE_FRAMES before the engage is that press still. One update more and it is not
    for since, target in ((lss.LEVER_LATE_FRAMES, 12), (lss.LEVER_LATE_FRAMES + 1, 0)):
      rig = Rig(active=False)
      rig.v_ego = true_ms(12)
      rig.minus = True
      rig.samples(7)
      rig.minus = False
      rig.step(since - FRAME_EVERY)  # the last sample with SET down came FRAME_EVERY - 1 updates ago
      rig.active = True
      rig.step(1)
      self.assertEqual(since, rig.rule._minus.since)
      rig.samples(5)
      self.assertEqual(target, rig.rule.target, since)

  def test_the_first_click_after_set_counts_once(self):
    # the dash sits on 19 after a SET below 18: the click moves the car's number to 18 and the low speed by one
    self.rig.v_ego = true_ms(12)
    self.rig.engage("minus", dash=19)
    self.rig.pulse("minus", dash=18)
    self.assertEqual(11, self.rule.target)
    self.rig.pulse("minus")
    self.assertEqual(10, self.rule.target)

  def test_set_with_the_cruise_already_active_is_a_click(self):
    rig = Rig()  # active, on 18
    rig.v_ego = true_ms(12)
    rig.pulse("minus")
    self.assertEqual(17, rig.rule.target)

  def test_plus_a_third_of_a_second_after_the_engaging_set_adds_one(self):
    # the owner's habit: "+" straight after SET, inside SET's stretched report, so the car shows both bits and its
    # number goes from 19 to 20 some 0.3 s after the engage. One more on the low speed as well
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.dash, self.rig.active = 19, True
    self.rig.samples(4)
    self.rig.plus = True
    self.rig.samples(1)  # 30 updates after the engage
    self.rig.dash = 20
    self.rig.samples(2)
    self.rig.minus = False
    self.rig.samples(4)
    self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((13, True), (self.rule.target, self.rule.active))

  def test_the_cars_number_rising_one_clear_sample_after_set_keeps_the_speed(self):
    # one clear sample ends the SET press: a new number of the car's after it, with no lever, is no SET of this press and
    # no "+": the low speed stays (until r92 it handed back to the car's number)
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.dash, self.rig.active = 19, True
    self.rig.samples(5)
    self.rig.minus = False
    self.rig.before_frame(0)
    self.rig.step(1)  # the clear sample
    self.rig.dash = 24
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(12, self.rule.target)
    self.rig.step(1)
    self.assertEqual((12, True), (self.rule.target, self.rule.active))

  def test_minus_with_the_accelerator_down_at_18_under_the_cars_19_is_minus(self):
    # SET at 12 put the car's own number on 19. Sped up with the accelerator to what the dash numbers 18, the car is
    # still slower than its number: it takes "-" as minus one, and so does the low speed (no hand-back to the car's 18)
    self.rig.v_ego = true_ms(12)
    self.rig.engage("minus", dash=19)
    self.assertEqual(12, self.rule.target)
    self.rig.gas = True
    self.rig.v_ego = true_ms(18)
    self.rig.pulse("minus", dash=18)
    self.assertEqual((11, True), (self.rule.target, self.rule.active))

  def test_plus_as_the_set_report_ends_with_its_number_ahead_adds_one(self):
    # the owner's "+" straight after SET, a moment later than usual: its first sample is the one after SET's clear
    # sample, and the car's 19 -> 20 reaches the carstate one update ahead of it (the lever's message is the slower one)
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.dash, self.rig.active = 19, True
    self.rig.samples(5)
    self.rig.minus = False
    self.rig.before_frame(0)
    self.rig.step(1)  # SET's clear sample
    self.rig.plus = True
    self.rig.before_frame(1)
    self.rig.dash = 20
    self.rig.step(1)
    self.rig.samples(7)
    self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((13, True), (self.rule.target, self.rule.active))


class TestLowSetSpeedKeep(unittest.TestCase):
  """KEEP and ENTER c): the cruise going off keeps the low speed for RES; cruise main off forgets it."""

  def setUp(self):
    self.rig = rig_holding_14()
    self.rule = self.rig.rule
    self.assertEqual(14, self.rule.target)

  def test_braking_keeps_it_for_res(self):
    self.rig.brake()
    self.assertEqual((0, 14, False, 0.), (self.rule.target, self.rule.stored, self.rule.active, self.rule.low_speed))
    self.rig.engage("plus")
    self.assertEqual((14, 0, True), (self.rule.target, self.rule.stored, self.rule.active))

  def test_res_twice(self):
    self.rig.brake()
    self.rig.engage("plus")
    self.rig.brake()
    self.rig.engage("plus")
    self.assertEqual(14, self.rule.target)

  def test_res_with_nothing_kept(self):
    rig = Rig(active=False)
    rig.engage("plus")
    self.assertEqual(0, rig.rule.target)

  def test_set_after_braking_takes_the_new_speed(self):
    self.rig.brake()
    self.rig.v_ego = true_ms(9)
    self.rig.engage("minus", dash=19)
    self.assertEqual((9, 0), (self.rule.target, self.rule.stored))

  def test_set_at_speed_after_braking_forgets_it(self):
    self.rig.brake()
    self.rig.v_ego = true_ms(30)
    self.rig.engage("minus", dash=30)
    self.assertEqual((0, 0), (self.rule.target, self.rule.stored))
    self.rig.brake()
    self.rig.engage("plus")
    self.assertEqual(0, self.rule.target)

  def test_engage_without_a_lever_forgets_it(self):
    self.rig.brake()
    self.rig.active = True
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual((14, 0, True), (self.rule.target, self.rule.stored, self.rule.active))  # the lever may still come
    self.rig.step(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_res_seen_only_after_the_engage_brings_it_back(self):
    # in the drive logs the cruise went active up to two updates before the first RES sample (2 of 22 engages)
    self.rig.brake()
    self.rig.before_frame(2)
    self.rig.active = self.rig.plus = True
    self.rig.step(2)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))  # held until the lever says which press it was
    self.rig.samples(5)
    self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((14, 0, True), (self.rule.target, self.rule.stored, self.rule.active))

  def test_a_lever_seen_later_than_the_wait_is_not_the_engaging_press(self):
    for late, kept in ((lss.LEVER_LATE_FRAMES, 14), (lss.LEVER_LATE_FRAMES + 1, 0)):
      rig = rig_holding_14()
      rig.brake()
      rig.before_frame(late)
      rig.active = True
      rig.step(late)
      rig.pulse("plus")
      self.assertEqual((kept, 0), (rig.rule.target, rig.rule.stored), late)

  def test_set_seen_only_after_the_engage_takes_the_new_speed(self):
    self.rig.brake()
    self.rig.v_ego = true_ms(9)
    self.rig.before_frame(2)
    self.rig.active = self.rig.minus = True
    self.rig.step(2)
    self.assertEqual(14, self.rule.target)
    self.rig.dash = 19
    self.rig.samples(30)  # SET held on: the engaging press never also steps
    self.assertEqual((9, 0), (self.rule.target, self.rule.stored))

  def test_set_at_speed_seen_only_after_the_engage_forgets_it(self):
    self.rig.brake()
    self.rig.v_ego = true_ms(30)
    self.rig.before_frame(1)
    self.rig.active = self.rig.minus = True
    self.rig.dash = 30
    self.rig.samples(8)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_both_levers_seen_only_after_the_engage_is_the_cars_own_speed(self):
    self.rig.brake()
    self.rig.before_frame(1)
    self.rig.active = self.rig.minus = self.rig.plus = True
    self.rig.samples(3)
    self.assertEqual((0, 0), (self.rule.target, self.rule.stored))

  def test_the_cruise_going_off_again_before_the_lever_is_seen_keeps_it(self):
    self.rig.brake()
    self.rig.active = True
    self.rig.step(3)
    self.rig.active = False
    self.rig.step(3)
    self.assertEqual((0, 14), (self.rule.target, self.rule.stored))
    self.rig.samples(5)
    self.rig.plus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.step()
    self.rig.plus = False  # RES let go right after the engage: no wait is left over from before to run out without it
    self.rig.samples(5)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))

  def test_res_let_go_as_the_car_engages_brings_it_back(self):
    for ahead in (0, 3):
      rig = rig_holding_14()
      rig.brake()
      rig.plus = True
      rig.samples(7)
      rig.plus = False
      rig.step(ahead)
      rig.active = True
      rig.step(1)
      self.assertEqual((14, 0, True), (rig.rule.target, rig.rule.stored, rig.rule.active), ahead)
      rig.samples(10)
      self.assertEqual((14, 0, True), (rig.rule.target, rig.rule.stored, rig.rule.active), ahead)

  def test_a_res_press_that_ended_earlier_did_not_engage_it(self):
    for since, target in ((lss.LEVER_LATE_FRAMES, 14), (lss.LEVER_LATE_FRAMES + 1, 0)):
      rig = rig_holding_14()
      rig.brake()
      rig.plus = True
      rig.samples(7)
      rig.plus = False
      rig.step(since - FRAME_EVERY)
      rig.active = True
      rig.step(1)
      self.assertEqual(since, rig.rule._plus.since)
      rig.samples(5)
      self.assertEqual((target, 0), (rig.rule.target, rig.rule.stored), since)

  def test_one_lever_let_go_and_the_other_down_at_the_engage_is_the_cars_own_speed(self):
    # which of the two engaged the cruise is not known: the car's own number, as with both down at once
    for first, then in (("minus", "plus"), ("plus", "minus")):
      rig = rig_holding_14()
      rig.brake()
      rig.v_ego = true_ms(11)
      setattr(rig, first, True)
      rig.samples(7)
      setattr(rig, first, False)
      setattr(rig, then, True)
      rig.samples(1)
      rig.active = True
      rig.samples(5)
      setattr(rig, then, False)
      rig.samples(3)
      self.assertEqual((0, 0), (rig.rule.target, rig.rule.stored), first)

  def test_a_click_that_ended_before_the_engage_did_not_engage_it(self):
    # "-", the brake and RES inside one second, the RES sample late: the click is no SET at the speed driven
    for lead in (1, 2):
      rig = rig_holding_14()
      rig.v_ego = true_ms(11)
      rig.pulse("minus")
      rig.active = False
      rig.samples(2)
      self.assertEqual((0, 13), (rig.rule.target, rig.rule.stored), lead)
      rig.before_frame(lead)
      rig.active = rig.plus = True
      rig.step(lead)
      rig.samples(7)
      rig.plus = False
      rig.samples(3)
      self.assertEqual((13, True), (rig.rule.target, rig.rule.active), lead)

  def test_a_held_minus_under_which_the_cruise_goes_off_and_on_is_set_and_no_more(self):
    self.rig.v_ego = true_ms(11)
    self.rig.minus = True
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)  # a "-" at first
    self.rig.active = False
    self.rig.samples(1)
    self.rig.active = True  # the cruise back on under the same held lever: SET, the speed driven
    self.rig.samples(1)
    self.assertEqual(11, self.rule.target)
    self.rig.samples(20)  # still held: no step of its own and no repeat
    self.assertEqual(11, self.rule.target)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual((11, True), (self.rule.target, self.rule.active))

  def test_a_minus_pulse_from_before_an_engage_never_steps_after_it(self):
    # its first sample came with the cruise active, the cruise went off under it and came back with the lever's frames
    # stopped: too old to be the engaging press, and no step on the speed that came back either
    self.rig.before_frame(0)
    self.rig.minus = True
    self.rig.step(1)
    self.rig.active = False
    self.rig.step(FRAME_EVERY)  # its second sample, with the cruise off
    self.assertEqual((0, 14), (self.rule.target, self.rule.stored))
    self.rig.frames = False
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.rig.active = True
    self.rig.step(1)
    self.assertEqual(lss.LEVER_LATE_FRAMES + 1, self.rule._minus.since)
    self.rig.step(lss.LEVER_LATE_FRAMES - 1)
    self.assertEqual((14, 0), (self.rule.target, self.rule.stored))

  def test_the_cars_number_moving_right_after_an_engage_is_not_a_step(self):
    # RES still held, the car's number settling: a step only once ENGAGE_SETTLE_FRAMES have passed since the engage
    for updates, target in ((lss.ENGAGE_SETTLE_FRAMES - 1, 14), (lss.ENGAGE_SETTLE_FRAMES, 15)):
      rig = rig_holding_14()
      rig.brake()
      rig.plus = True
      rig.samples(2)
      rig.active = True
      rig.step(updates)
      rig.dash = 19
      rig.step(1)
      rig.samples(2)
      rig.plus = False
      rig.samples(3)
      self.assertEqual(target, rig.rule.target, updates)

  def test_a_lever_left_down_when_its_frames_stopped_did_not_engage_it(self):
    self.rig.brake()
    self.rig.v_ego = true_ms(11)
    self.rig.minus = True
    self.rig.samples(1)  # down in the car's last frame
    self.rig.frames = False
    self.rig.step(lss.LEVER_TIMEOUT_FRAMES + 1)
    self.rig.active = True
    self.rig.step(lss.LEVER_LATE_FRAMES + 2)
    self.assertEqual((0, 0), (self.rule.target, self.rule.stored))  # no lever known: the car's own number

  def test_set_seen_only_after_the_engage_with_the_accelerator_down_takes_the_speed_once(self):
    self.rig.brake()
    self.rig.gas = True
    self.rig.v_ego = true_ms(16)
    self.rig.before_frame(2)
    self.rig.active = self.rig.minus = True
    self.rig.step(3)  # the first SET sample came with the last of these
    self.assertEqual(16, self.rule.target)
    self.rig.v_ego = true_ms(17.4)  # still held, still accelerating
    self.rig.samples(20)
    self.assertEqual(16, self.rule.target)

  def test_cruise_main_off_forgets_it(self):
    self.rig.main = False
    self.rig.active = False
    self.rig.samples(2)
    self.assertEqual((0, 0), (self.rule.target, self.rule.stored))
    self.rig.main = True
    self.rig.samples(2)
    self.rig.engage("plus")
    self.assertEqual(0, self.rule.target)

  def test_cruise_main_off_after_braking_forgets_it(self):
    self.rig.brake()
    self.rig.main = False
    self.rig.samples(2)
    self.assertEqual(0, self.rule.stored)

  def test_a_dash_that_leaves_miles_forgets_it(self):
    self.rig.dash = None
    self.rig.samples(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_the_standstill_hold_keeps_it(self):
    # the car stops behind a lead and holds (CRUISE_ACTIVE stays set): RES at the stop only makes the car go
    self.rig.standstill, self.rig.state, self.rig.v_ego = True, 7, 0.
    self.rig.samples(20)
    self.rig.pulse("plus")
    self.rig.standstill, self.rig.state, self.rig.v_ego = False, 8, true_ms(8)
    self.rig.samples(20)
    self.assertEqual(14, self.rule.target)
    self.assertTrue(self.rule.active)

  def test_a_new_drive_starts_with_nothing(self):
    self.assertEqual((0, 0), (LowSetSpeed().target, LowSetSpeed().stored))

  def test_a_click_inside_the_report_of_the_engaging_res_steps_once(self):
    # RES brings 14 back; "-" pressed while the car still reports that RES (both bits), 60 ms after the engage: one click
    self.rig.brake()
    self.rig.plus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.samples(1)
    self.assertEqual(14, self.rule.target)
    self.rig.minus = True
    self.rig.samples(4)
    self.rig.plus = False
    self.rig.samples(3)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)

  def test_a_set_press_the_cruise_goes_off_under_keeps_the_low_speed(self):
    # the accelerator down at speed, SET: its first sample with the cruise still active, the cruise off before the second.
    # No SET was taken, so the low speed is kept for RES
    self.rig.gas = True
    self.rig.v_ego = true_ms(20)
    self.rig.before_frame(0)
    self.rig.minus = True
    self.rig.step(1)
    self.rig.active = False
    self.rig.samples(4)
    self.assertEqual((0, 14), (self.rule.target, self.rule.stored))
    self.rig.minus = self.rig.gas = False
    self.rig.samples(5)
    self.rig.engage("plus")
    self.assertEqual(14, self.rule.target)

  def test_a_held_engaging_set_never_steps_whatever_plus_did_earlier(self):
    # a "+" click earlier in the drive, the brake, then SET at 12 held for a second: the car repeats its own "-" under
    # the held lever (19 to 18). The engaging press never steps the low speed
    self.rig.pulse("plus", dash=19)
    self.assertEqual(15, self.rule.target)
    self.rig.brake()
    self.rig.v_ego = true_ms(12)
    self.rig.minus = True
    self.rig.samples(2)
    self.rig.active = True
    self.rig.samples(10)
    self.assertEqual(12, self.rule.target)
    self.rig.dash = 18
    self.rig.samples(5)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(12, self.rule.target)

  def test_a_rise_the_cruise_went_off_under_is_not_added_to_the_next_plus(self):
    # the car's number up with no "+" seen yet, the brake, RES: 14 is back, and a later "+" whose number comes ahead of
    # its lever sample is one step, not two
    self.rig.dash = 19
    self.rig.step(5)
    self.rig.brake()
    self.rig.engage("plus")
    self.rig.samples(10)
    self.assertEqual(14, self.rule.target)
    self.rig.before_frame(1)
    self.rig.dash = 20
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(15, self.rule.target)

  def test_a_wait_for_plus_the_cruise_went_off_under_is_over(self):
    # the car's number up with no "+" seen yet, the brake, then RES let go just as the car engages: no "+" sample
    # follows the engage, and the wait from before the brake must not run out on the speed that came back
    self.rig.dash = 19
    self.rig.step(5)
    self.rig.brake()
    self.rig.plus = True
    self.rig.samples(3)
    self.rig.plus = False
    self.rig.before_frame(0)
    self.rig.active = True
    self.rig.step(1)  # the engage, with the lever's clear sample
    self.assertEqual(14, self.rule.target)
    self.rig.samples(10)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))

  def test_set_well_over_the_kept_speed_seen_only_after_the_engage_takes_the_speed_once(self):
    # 10 kept, the accelerator down at 16: SET by the car's own line as well, its first sample two updates after the
    # engage. It is the engaging press, taken once: still held and still speeding up, no second SET at its second sample
    for _ in range(4):
      self.rig.pulse("minus")
    self.rig.samples(15)
    self.assertEqual(10, self.rule.target)
    self.rig.brake()
    self.rig.gas = True
    self.rig.v_ego = true_ms(16)
    self.rig.before_frame(2)
    self.rig.active = self.rig.minus = True
    self.rig.step(3)  # the first SET sample came with the last of these
    self.assertEqual(16, self.rule.target)
    self.rig.v_ego = true_ms(17.4)
    self.rig.samples(20)
    self.assertEqual(16, self.rule.target)


class TestLowSetSpeedSteps(unittest.TestCase):
  """STEP and LEAVE with a low speed held: 14 under the car's 18."""

  def setUp(self):
    self.rig = Rig()
    self.rule = self.rig.rule
    for _ in range(4):
      self.rig.pulse("minus")
    self.assertEqual(14, self.rule.target)

  def test_plus_follows_the_cars_number(self):
    self.rig.pulse("plus", dash=19)
    self.assertEqual(15, self.rule.target)
    self.rig.pulse("plus", dash=20)
    self.assertEqual(16, self.rule.target)

  def test_plus_without_the_cars_number_moving_is_nothing(self):
    self.rig.pulse("plus")
    self.assertEqual(14, self.rule.target)

  def test_plus_past_18_keeps_counting_one_per_click(self):
    # until r92 the "+" that reached 18 handed back to the car's 22: now it is 18, then 19, one per click
    for dash in (19, 20, 21):
      self.rig.pulse("plus", dash=dash)
    self.assertEqual(17, self.rule.target)
    self.rig.pulse("plus", dash=22)
    self.assertEqual((18, 0, True), (self.rule.target, self.rule.stored, self.rule.active))
    self.assertAlmostEqual(true_ms(18), self.rule.low_speed, places=9)
    self.assertAlmostEqual(18 * CV.MPH_TO_MS, self.rule.low_speed_cluster, places=9)
    self.rig.pulse("plus", dash=23)
    self.assertEqual((19, True), (self.rule.target, self.rule.active))

  def test_a_held_plus_jumps_with_the_car(self):
    self.rig.plus = True
    self.rig.samples(2)
    self.rig.dash = 20  # the car's hold: up to the next multiple of five
    self.rig.samples(2)
    self.assertEqual(16, self.rule.target)
    self.rig.samples(9)
    self.rig.dash = 25
    self.rig.samples(2)
    self.assertEqual((21, True), (self.rule.target, self.rule.active))  # 16 + 5: no jump to the car's 25

  def test_the_cars_number_rising_without_plus_keeps_the_speed(self):
    # until r92 this handed back to the car's 31 (a speed-up); now only the hidden limit rose
    self.rig.dash = 31  # a new set speed from somewhere else, no lever
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)  # a "+" may still be on its way
    self.rig.step(1)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))
    self.rig.pulse("plus", dash=32)  # and the next "+" counts one, from 14
    self.assertEqual(15, self.rule.target)

  def test_the_cars_number_with_the_first_plus_sample_is_a_step_at_once(self):
    self.rig.plus, self.rig.dash = True, 19
    self.rig.step(1)
    self.assertEqual(15, self.rule.target)

  def test_the_cars_number_after_the_last_plus_sample_still_belongs_to_it(self):
    self.rig.plus = True
    self.rig.samples(6)
    self.rig.step(3)  # the seventh sample came with the first of these
    self.rig.plus = False  # the next sample will be clear
    self.rig.dash = 19
    self.rig.samples(4)
    self.assertEqual(15, self.rule.target)

  def test_the_cars_number_just_after_plus_was_let_go_still_belongs_to_it(self):
    # the number of a "+" may also come after the lever's clear sample: a press let go as the car's hold fires
    for samples in (7, 9):
      for after in (FRAME_EVERY - 1, FRAME_EVERY, FRAME_EVERY + 2, lss.LEVER_LATE_FRAMES - 1):
        rig = rig_holding_14()
        rig.before_frame(0)
        rig.plus = True
        rig.step((samples - 1) * FRAME_EVERY + 1)  # the last sample with "+" came with the last of these
        rig.plus = False
        rig.step(after)  # the clear sample came FRAME_EVERY - 1 updates on
        rig.dash = 19
        rig.step(1)
        self.assertEqual(15, rig.rule.target, (samples, after))
        rig.samples(10)
        self.assertEqual((15, True), (rig.rule.target, rig.rule.active), (samples, after))

  def test_the_cars_number_later_than_that_after_plus_is_not_a_step(self):
    self.rig.before_frame(0)
    self.rig.plus = True
    self.rig.step(6 * FRAME_EVERY + 1)  # seven samples
    self.rig.plus = False
    self.rig.step(lss.LEVER_LATE_FRAMES)  # one update more than a "+" explains
    self.rig.dash = 19
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))  # kept: only the hidden limit rose

  def test_the_cars_number_rising_after_plus_was_let_go_is_not_a_step(self):
    self.rig.pulse("plus")  # nothing moved under it, and it is over
    self.rig.dash = 19
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))

  def test_the_cars_number_rising_just_ahead_of_plus_is_a_step(self):
    # the car's number travels in a faster message than the lever, so it may come first
    for lead in (1, 2):
      rig = rig_holding_14()
      rig.before_frame(lead)
      rig.dash = 19
      rig.step(lead)
      self.assertEqual(14, rig.rule.target, lead)
      rig.pulse("plus")
      self.assertEqual((15, True), (rig.rule.target, rig.rule.active), lead)

  def test_a_plus_seen_later_than_the_wait_does_not_explain_the_rise(self):
    for late, target in ((lss.LEVER_LATE_FRAMES, 15), (lss.LEVER_LATE_FRAMES + 1, 14)):
      rig = rig_holding_14()
      rig.before_frame(late)
      rig.dash = 19
      rig.step(late)
      rig.pulse("plus")
      self.assertEqual(target, rig.rule.target, late)

  def test_the_wait_for_plus_does_not_start_over(self):
    # a "+" first seen LEVER_LATE_FRAMES + 1 after the first rise explains neither rise, though the second came later
    self.rig.before_frame(lss.LEVER_LATE_FRAMES + 1)
    self.rig.dash = 19
    self.rig.step(10)
    self.rig.dash = 20  # up again, still no "+"
    self.rig.step(lss.LEVER_LATE_FRAMES + 1 - 10)
    self.rig.pulse("plus")
    self.assertEqual((14, True), (self.rule.target, self.rule.active))

  def test_every_step_ahead_of_the_plus_counts(self):
    self.rig.before_frame(2)
    self.rig.dash = 19
    self.rig.step(1)
    self.rig.dash = 20
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(16, self.rule.target)

  def test_a_step_ahead_of_plus_past_18_keeps_counting(self):
    rig = Rig()
    rig.pulse("minus")
    self.assertEqual(17, rig.rule.target)
    rig.before_frame(1)
    rig.dash = 19
    rig.step(1)
    rig.pulse("plus")
    self.assertEqual((18, True), (rig.rule.target, rig.rule.active))

  def test_a_rise_no_plus_explained_is_forgotten(self):
    self.rig.dash = 19  # no "+": only the hidden limit rose
    self.rig.step(lss.LEVER_LATE_FRAMES + 1)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))
    self.rig.samples(5)
    self.rig.before_frame(1)
    self.rig.dash = 20  # and the next early number is one step, not two
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(15, self.rule.target)

  def test_the_cruise_going_off_ends_the_wait_for_plus(self):
    self.rig.dash = 19
    self.rig.step(5)
    self.rig.brake()
    self.assertEqual((0, 14), (self.rule.target, self.rule.stored))
    self.rig.engage("plus")
    self.rig.samples(10)
    self.assertEqual(14, self.rule.target)

  def test_set_with_the_accelerator_down_at_speed_hands_back(self):
    self.rig.gas = True
    self.rig.v_ego = true_ms(27)
    self.rig.pulse("minus", dash=27)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_set_with_the_accelerator_down_at_speed_hands_back_whatever_the_dash_does(self):
    self.rig.gas = True
    self.rig.v_ego = true_ms(21)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)

  def test_set_with_the_accelerator_down_below_18_holds_the_speed_driven(self):
    for _ in range(4):
      self.rig.pulse("minus")  # 10 held
    self.rig.gas = True
    self.rig.v_ego = true_ms(16.2)
    self.rig.pulse("minus")
    self.assertEqual(16, self.rule.target)
    self.assertTrue(self.rule.active)
    self.rig.gas = False
    self.rig.pulse("minus")  # and "-" steps from there
    self.assertEqual(15, self.rule.target)

  def test_set_with_the_accelerator_down_takes_the_speed_once(self):
    for _ in range(4):
      self.rig.pulse("minus")  # 10 held
    self.rig.gas = True
    self.rig.v_ego = true_ms(14)
    self.rig.minus = True
    self.rig.samples(3)
    self.assertEqual(14, self.rule.target)
    self.rig.v_ego = true_ms(16.4)  # still held, still accelerating: neither a second SET nor a held "-"
    self.rig.samples(20)
    self.assertEqual(14, self.rule.target)

  def test_set_with_the_accelerator_down_and_the_cars_number_moving(self):
    # whatever the car's own number does under that SET (its 19, early or late, up or down), the speed driven is held
    for dash, dash_at in ((19, 0), (19, 1), (19, 4), (17, 1)):
      rig = Rig()
      for _ in range(8):
        rig.pulse("minus")
      if dash == 17:  # the car's number above its floor first, so that it can drop
        rig.pulse("plus", dash=19)
        rig.pulse("plus", dash=20)
        dash = 19
      held = rig.rule.target
      rig.gas = True
      rig.v_ego = true_ms(held + 4.2)
      rig.pulse("minus", dash=dash, dash_at=dash_at)
      self.assertEqual(held + 4, rig.rule.target, (dash, dash_at))

  def test_set_with_the_accelerator_down_and_its_number_ahead_of_the_lever(self):
    for lead in (1, 2):
      rig = Rig()
      for _ in range(8):
        rig.pulse("minus")  # 10 held
      rig.samples(15)
      rig.gas = True
      rig.v_ego = true_ms(16.2)
      rig.before_frame(lead)
      rig.dash = 19  # the car's number moving for that SET, before the SET itself is seen
      rig.step(lead)
      rig.pulse("minus")
      self.assertEqual((16, True), (rig.rule.target, rig.rule.active), lead)
      rig.samples(5)
      self.assertEqual(16, rig.rule.target, lead)

  def test_minus_with_the_accelerator_down_is_minus_as_on_the_car(self):
    for dash_speed in (10, 14.4, 15.4, 17.4):  # slower than the 14 held, the same, 1 over, 3 over: none of them a SET
      rig = rig_holding_14()
      rig.gas = True
      rig.v_ego = true_ms(dash_speed)
      rig.pulse("minus")
      self.assertEqual(13, rig.rule.target, dash_speed)

  def test_set_begins_four_over_the_low_speed(self):
    for clicks, dash_speed, target in ((8, 13.4, 9), (8, 13.6, 14), (5, 16.4, 12), (5, 16.6, 17)):
      rig = Rig()
      for _ in range(clicks):
        rig.pulse("minus")  # 10 held, or 13
      rig.gas = True
      rig.v_ego = true_ms(dash_speed)
      rig.pulse("minus")
      self.assertEqual(target, rig.rule.target, (clicks, dash_speed))

  def test_set_four_over_a_low_speed_of_14_is_the_cars_own_number(self):
    self.rig.gas = True
    self.rig.v_ego = true_ms(17.6)  # numbered 18: nothing below the car's own number is left to hold
    self.rig.pulse("minus")
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_minus_with_the_accelerator_down_and_the_cars_number_dropping_counts_once(self):
    self.rig.pulse("plus", dash=19)  # 15 under the car's 19
    self.rig.gas = True
    self.rig.v_ego = true_ms(16.6)
    self.rig.pulse("minus", dash=18)  # the car answers as it does for "-"
    self.assertEqual(14, self.rule.target)

  def test_a_held_minus_with_the_accelerator_down_keeps_going_down(self):
    self.rig.gas = True
    self.rig.v_ego = true_ms(15)
    self.rig.minus = True
    self.rig.samples(18)
    self.assertEqual(10, self.rule.target)  # one, one more at the 10th sample, and two more by the 18th

  def test_a_held_minus_stops_counting_when_the_car_stands_or_holds(self):
    for change in ("standstill", "state"):
      rig = rig_holding_14()
      rig.minus = True
      rig.samples(10)
      self.assertEqual(12, rig.rule.target, change)
      if change == "standstill":
        rig.standstill = True
      else:
        rig.state = 7
      rig.samples(12)
      self.assertEqual(12, rig.rule.target, change)

  def _rig_with_the_cars_number_ahead(self, set_at, plus_clicks) -> Rig:
    """SET at a low speed (the car's 19), then "+" clicks: the low speed and the car's number both go up."""
    rig = Rig(active=False, dash=30)
    rig.v_ego = true_ms(set_at)
    rig.engage("minus", dash=19)
    for n in range(plus_clicks):
      rig.pulse("plus", dash=20 + n)
    self.assertEqual((set_at + plus_clicks, 19 + plus_clicks), (rig.rule.target, rig.dash))
    return rig

  def test_set_at_speed_under_a_cars_number_that_ran_ahead_is_minus(self):
    rig = self._rig_with_the_cars_number_ahead(11, 3)  # 14 under the car's 22
    rig.gas = True
    rig.v_ego = true_ms(19)  # 5 over and numbered 19: a SET would hand back to a number above the speed driven
    rig.pulse("minus", dash=21)  # and the car itself takes the lever as "-"
    self.assertEqual((13, True), (rig.rule.target, rig.rule.active))

  def test_set_at_speed_with_the_cars_number_not_above_it_hands_back(self):
    rig = self._rig_with_the_cars_number_ahead(11, 3)  # 14 under the car's 22
    rig.gas = True
    rig.v_ego = true_ms(22.2)
    rig.pulse("minus", dash=21)
    self.assertEqual((0, 0, False), (rig.rule.target, rig.rule.stored, rig.rule.active))

  def test_the_cars_number_dropping_by_five_under_a_held_minus(self):
    rig = self._rig_with_the_cars_number_ahead(8, 7)  # 15 under the car's 26
    rig.minus = True
    rig.samples(1)
    rig.dash = 25
    rig.samples(8)
    self.assertEqual(14, rig.rule.target)
    rig.dash = 20  # held, the car goes on in fives
    rig.samples(1)
    self.assertEqual(9, rig.rule.target)
    rig.dash = 18
    rig.samples(1)
    self.assertEqual(7, rig.rule.target)
    rig.minus = False
    rig.samples(3)
    self.assertEqual(7, rig.rule.target)

  def test_the_accelerator_coming_down_during_a_click_does_not_make_it_a_set(self):
    self.rig.v_ego = true_ms(16.2)
    self.rig.minus = True
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)
    self.rig.gas = True
    self.rig.samples(4)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)

  def test_minus_with_the_cars_number_above_18_counts_once(self):
    self.rig.pulse("plus", dash=19)
    self.rig.pulse("plus", dash=20)
    self.assertEqual(16, self.rule.target)
    self.rig.pulse("minus", dash=19)
    self.assertEqual(15, self.rule.target)
    self.rig.pulse("minus", dash=18)
    self.assertEqual(14, self.rule.target)
    self.rig.pulse("minus")
    self.assertEqual(13, self.rule.target)

  def test_two_quick_clicks_the_car_took_count_twice_not_four_times(self):
    self.rig.pulse("plus", dash=19)
    self.rig.pulse("plus", dash=20)
    self.rig.minus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(3)
    self.rig.dash = 18
    self.rig.samples(7)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(14, self.rule.target)

  def test_the_cars_number_dropping_further_than_the_pulse_counts(self):
    # three quick clicks the car took, in a pulse the count alone would call two
    for dash in (19, 20, 21):
      self.rig.pulse("plus", dash=dash)
    self.assertEqual(17, self.rule.target)
    self.rig.minus = True
    self.rig.samples(1)
    self.rig.dash = 20
    self.rig.samples(3)
    self.rig.dash = 19
    self.rig.samples(3)
    self.rig.dash = 18
    self.rig.samples(6)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(14, self.rule.target)

  def test_a_quick_clicks_number_ahead_of_its_lever_is_not_also_given_to_the_click_before(self):
    for lead in (1, 2):
      rig = rig_holding_14()
      rig.pulse("plus", dash=19)
      rig.pulse("plus", dash=20)
      rig.minus = True
      rig.samples(1)
      rig.dash = 19
      rig.samples(6)
      rig.minus = False
      rig.step(FRAME_EVERY - lead)  # one clear sample: the shortest gap between two clicks
      rig.dash = 18  # the car took the next click before its first sample is seen
      rig.step(lead)
      rig.pulse("minus")
      self.assertEqual(14, rig.rule.target, lead)  # two clicks from 16

  def test_the_cars_number_belongs_to_the_lever_only_while_it_is_down(self):
    for down, target in ((True, 14), (False, 15)):
      rig = rig_holding_14()
      rig.pulse("plus", dash=19)
      rig.pulse("plus", dash=20)
      rig.minus = True
      rig.samples(1)
      rig.dash = 19
      rig.samples(5)
      rig.step(FRAME_EVERY - 1)  # the seventh sample with "-", and the updates up to the next sample
      rig.minus = False
      if not down:
        rig.step(1)  # that sample: clear
      rig.dash = 18
      rig.samples(3)
      self.assertEqual(target, rig.rule.target, down)

  def test_a_drop_before_the_second_sample_counts_for_its_pulse(self):
    # three quick clicks the car took in a pulse the count alone would call two, the first before the pulse's second sample
    for dash in (19, 20, 21):
      self.rig.pulse("plus", dash=dash)
    self.assertEqual(17, self.rule.target)
    self.rig.minus = True
    self.rig.step(2)
    self.rig.dash = 20
    self.rig.step(FRAME_EVERY - 2)
    self.rig.samples(3)
    self.rig.dash = 19
    self.rig.samples(3)
    self.rig.dash = 18
    self.rig.samples(6)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(14, self.rule.target)

  def test_the_cars_number_dropping_without_minus_is_nothing(self):
    self.rig.pulse("plus", dash=19)
    self.rig.samples(20)
    self.rig.dash = 18
    self.rig.samples(5)
    self.assertEqual(15, self.rule.target)

  def test_plus_with_the_accelerator_down_still_follows_the_car(self):
    self.rig.gas = True
    self.rig.v_ego = true_ms(16)
    self.rig.pulse("plus", dash=19)
    self.assertEqual(15, self.rule.target)

  def test_minus_on_the_way_out_is_nothing(self):
    self.rig.state = 0  # the cancel is under way, CRUISE_ACTIVE still set
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(14, self.rule.target)

  def test_minus_standing_is_nothing(self):
    self.rig.standstill, self.rig.state = True, 7
    self.rig.samples(2)
    self.rig.pulse("minus")
    self.assertEqual(14, self.rule.target)

  def test_a_number_that_is_not_a_reading_is_ignored(self):
    for dash in (0, 17, 131, 255):
      self.rig.dash = dash
      self.rig.samples(3)
      self.assertEqual(14, self.rule.target, dash)
    self.rig.dash = 18
    self.rig.samples(3)
    self.assertEqual(14, self.rule.target)

  def test_the_first_reading_ever_is_not_a_step(self):
    rule = LowSetSpeed()
    for _ in range(40):  # engaged with no reading yet
      rule.update(True, True, 8, 0, true_ms(25), False, False)
    rule.target = 14
    rule.update(True, True, 8, 35, true_ms(25), False, False)
    self.assertEqual(14, rule.target)

  def test_the_lever_going_silent_reads_as_released(self):
    self.rig.minus = True
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)
    self.assertTrue(self.rule.minus)
    self.rig.frames = False
    self.rig.step(lss.LEVER_TIMEOUT_FRAMES + 2)
    self.assertFalse(self.rule.minus)
    self.rig.step(300)
    self.assertEqual(13, self.rule.target)  # no repeat from a frame that never ended
    self.rig.frames, self.rig.minus = True, False
    self.rig.samples(3)
    self.rig.pulse("minus")
    self.assertEqual(12, self.rule.target)

  def test_the_lever_bits_are_published_as_received(self):
    self.rig.plus = True
    self.rig.samples(1)
    self.assertEqual((False, True), (self.rule.minus, self.rule.plus))
    self.rig.plus, self.rig.minus = False, True
    self.rig.samples(1)
    self.assertEqual((True, False), (self.rule.minus, self.rule.plus))

  def test_set_with_the_accelerator_down_takes_the_speed_at_its_second_sample(self):
    # a pulse is a press from its second sample: still speeding up, the speed held is the one driven then
    for _ in range(4):
      self.rig.pulse("minus")  # 10 held
    self.rig.gas = True
    self.rig.v_ego = true_ms(14.4)
    self.rig.minus = True
    self.rig.samples(1)
    self.assertEqual(10, self.rule.target)
    self.rig.v_ego = true_ms(14.6)
    self.rig.samples(1)
    self.assertEqual(15, self.rule.target)

  def test_a_set_press_that_begins_as_the_cars_cancel_begins_is_nothing(self):
    # the accelerator down, SET: its first sample in the very update the car starts its way out (state 0, still active)
    for _ in range(4):
      self.rig.pulse("minus")  # 10 held
    self.rig.gas = True
    self.rig.v_ego = true_ms(16)
    self.rig.before_frame(0)
    self.rig.minus = True
    self.rig.state = 0
    self.rig.samples(3)
    self.assertEqual(10, self.rule.target)
    self.rig.active = False
    self.rig.samples(2)
    self.assertEqual((0, 10), (self.rule.target, self.rule.stored))

  def test_the_lever_reads_as_released_after_30_updates_without_a_frame(self):
    self.rig.plus = True
    self.rig.before_frame(0)
    self.rig.step(1)  # the car's last frame
    self.rig.frames = False
    self.rig.step(30)
    self.assertEqual((30, True), (self.rule.frame_age, self.rule.plus))
    self.rig.step(1)
    self.assertEqual((False, False), (self.rule.minus, self.rule.plus))
    self.assertEqual(0, self.rule._plus.run)

  def test_a_lever_still_down_after_a_silence_is_a_new_press(self):
    self.rig.minus = True
    self.rig.samples(3)
    self.assertEqual(13, self.rule.target)
    self.rig.frames = False
    self.rig.step(40)  # read as released meanwhile
    self.rig.frames = True
    self.rig.samples(2)
    self.assertEqual(12, self.rule.target)
    self.rig.samples(4)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(12, self.rule.target)

  def test_the_cars_number_rising_in_a_silence_is_not_the_plus_from_before_it(self):
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(2)
    self.assertEqual(15, self.rule.target)
    self.rig.frames = False
    self.rig.step(40)  # "+" read as released meanwhile
    self.rig.dash = 20
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(15, self.rule.target)
    self.rig.step(1)
    self.assertEqual((15, True), (self.rule.target, self.rule.active))  # a higher number with no "+": kept

  def test_two_plus_clicks_each_with_its_number_ahead_count_one_each(self):
    for dash, target in ((19, 15), (20, 16)):
      self.rig.before_frame(1)
      self.rig.dash = dash  # the car's number one update ahead of the first "+" sample
      self.rig.step(1)
      self.rig.pulse("plus")
      self.rig.samples(5)
      self.assertEqual(target, self.rule.target)

  def test_a_set_whose_number_came_early_leaves_nothing_for_the_next_plus(self):
    # the accelerator well down at 23 under the car's 18: SET is the car's own 23, and that number reaches the carstate
    # one update before the lever's first sample. It was that SET's own number
    self.rig.gas = True
    self.rig.v_ego = true_ms(23)
    self.rig.before_frame(1)
    self.rig.dash = 23
    self.rig.step(1)
    self.rig.pulse("minus")
    self.assertEqual(0, self.rule.target)
    self.rig.gas = False
    for dash in (22, 21, 20, 19, 18):
      self.rig.pulse("minus", dash=dash)
    self.rig.samples(15)
    for _ in range(3):
      self.rig.pulse("minus")
    self.assertEqual(15, self.rule.target)
    self.rig.samples(15)
    self.rig.before_frame(1)
    self.rig.dash = 19  # and a "+" click later, its number ahead of it as well: one step
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(16, self.rule.target)

  def test_the_first_reading_ever_is_not_a_rise_either(self):
    # started in the middle of a drive: SET at 12 before the dash's first number has come (it is sent once a second),
    # and that first number, well after the engage and after SET was let go, is no step of the car's
    rig = Rig(active=False, dash=0)
    rig.v_ego = true_ms(12)
    rig.engage("minus")
    self.assertEqual(12, rig.rule.target)
    rig.dash = 19
    rig.step(lss.LEVER_LATE_FRAMES + 5)  # no "+" either: a rise would hand back by now
    self.assertEqual((12, True), (rig.rule.target, rig.rule.active))

  def test_a_jump_of_the_cars_number_ahead_of_plus_counts_in_full(self):
    self.rig.before_frame(1)
    self.rig.dash = 20  # two up at once, one update ahead of the first "+" sample
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(16, self.rule.target)

  def test_130_is_the_highest_reading(self):
    self.rig.before_frame(1)
    self.rig.dash = 130  # a reading (131 is none): a "+" that comes with it is a step of 112
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual((126, True), (self.rule.target, self.rule.active))
    self.rig.before_frame(1)
    self.rig.dash = 131  # not a reading: the car's number stays 130 for the rule, and nothing moves
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual((126, True), (self.rule.target, self.rule.active))

  def test_plus_inside_the_report_of_a_minus_click_with_its_number_ahead_adds_one(self):
    # "-" (13), then "+" while the car still reports that "-" (both bits), the car's 18 -> 19 one update ahead of the
    # first "+" sample: the "-" still running is no SET, so the higher number waits for its "+" and counts
    self.rig.minus = True
    self.rig.samples(4)
    self.assertEqual(13, self.rule.target)
    self.rig.step(1)  # a fifth sample of "-" alone
    self.rig.plus = True
    self.rig.before_frame(1)
    self.rig.dash = 19
    self.rig.step(1)
    self.rig.samples(3)
    self.rig.minus = False
    self.rig.samples(4)
    self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((14, True), (self.rule.target, self.rule.active))


def rig_set_at(set_at: int, dash_before: int = 30) -> Rig:
  """SET engages the cruise at set_at (below 18): the low speed set_at under the car's own 19."""
  rig = Rig(active=False, dash=dash_before)
  rig.v_ego = true_ms(set_at)
  rig.engage("minus", dash=19)
  rig.samples(15)
  return rig


class TestLowSetSpeedNoJump(unittest.TestCase):
  """Change A (r93): once the comma holds a number it keeps it above 18 too; the car's number is a hidden upper limit, and
  a hand-back only ever goes to a car's number that is not above the comma's."""

  def setUp(self):
    self.rig = rig_set_at(11)  # the r92 drive: SET at 11, the car's 19: a gap of 8
    self.rule = self.rig.rule
    self.assertEqual((11, 19, True), (self.rule.target, self.rig.dash, self.rule.active))

  def _plus(self, n=1) -> None:
    for _ in range(n):
      self.rig.pulse("plus", dash=self.rig.dash + 1)

  def test_one_per_tap_past_18(self):
    # the logged jumps (17 to 26, 31, 28) were this: 17 under the car's 25, then "+". Now 18, 19, 20 ... one per tap
    seen = []
    for _ in range(14):
      self._plus()
      seen.append((self.rule.target, self.rig.dash))
    self.assertEqual([(12 + n, 20 + n) for n in range(14)], seen)
    self.assertTrue(self.rule.active)
    self.assertAlmostEqual(true_ms(25), self.rule.low_speed, places=9)
    self.assertAlmostEqual(25 * CV.MPH_TO_MS, self.rule.low_speed_cluster, places=9)

  def test_a_held_plus_moves_it_by_the_cars_jump(self):
    self._plus(5)  # 16 under 24
    self.rig.plus = True
    self.rig.samples(2)
    self.rig.dash = 25  # the car's hold: up to the next multiple of five, then five at a time
    self.rig.samples(9)
    self.assertEqual(17, self.rule.target)
    self.rig.dash = 30
    self.rig.samples(9)
    self.assertEqual(22, self.rule.target)
    self.rig.dash = 35
    self.rig.samples(2)
    self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((27, True), (self.rule.target, self.rule.active))

  def test_minus_above_18_follows_the_cars_drop(self):
    self._plus(12)  # 23 under 31
    self.rig.pulse("minus", dash=30)
    self.assertEqual(22, self.rule.target)
    self.rig.pulse("minus", dash=29)
    self.assertEqual(21, self.rule.target)

  def test_a_held_minus_above_18_follows_the_cars_drops(self):
    self._plus(12)  # 23 under 31
    self.rig.minus = True
    self.rig.samples(1)
    self.rig.dash = 30
    self.rig.samples(8)
    self.rig.dash = 25  # the car's hold: down to the multiple of five
    self.rig.samples(2)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual((17, True), (self.rule.target, self.rule.active))  # 23 - 1 - 5

  def test_down_through_18_and_back(self):
    self._plus(8)  # 19 under 27
    for car in range(26, 22, -1):
      self.rig.pulse("minus", dash=car)
    self.assertEqual((15, 23), (self.rule.target, self.rig.dash))
    self._plus(4)
    self.assertEqual((19, 27, True), (self.rule.target, self.rig.dash, self.rule.active))

  def test_the_floor_still_holds(self):
    for car in range(18, 17, -1):
      self.rig.pulse("minus", dash=car)
    self.rig.dash = 18
    for _ in range(10):
      self.rig.pulse("minus")
    self.assertEqual((5, True), (self.rule.target, self.rule.active))

  def test_dash_max_is_the_upper_bound(self):
    self.rule.target = lss.DASH_MAX_MPH - 2
    self.rule._step(5)
    self.assertEqual(lss.DASH_MAX_MPH, self.rule.target)
    self.rule._step(-200)
    self.assertEqual(self.rule.floor, self.rule.target)

  def test_brake_keeps_a_number_above_18_for_res(self):
    self._plus(14)  # 25 under 33
    self.rig.brake()
    self.assertEqual((0, 25, False, 0.), (self.rule.target, self.rule.stored, self.rule.active, self.rule.low_speed))
    self.rig.engage("plus")
    self.assertEqual((25, 0, True), (self.rule.target, self.rule.stored, self.rule.active))
    self.assertEqual(33, self.rig.dash)

  def test_cancel_and_res_twice_above_18(self):
    self._plus(10)  # 21 under 29
    for _ in range(2):
      self.rig.brake()
      self.rig.engage("plus")
    self.assertEqual((21, True), (self.rule.target, self.rule.active))

  def test_res_to_a_car_number_not_above_the_kept_one_hands_back(self):
    # never seen on the car (it keeps its number while armed), but if the car's number is at or below the kept one, RES
    # is the car's own number: no faster than the kept one
    self._plus(10)  # 21 under 29
    self.rig.brake()
    self.rig.dash = 21
    self.rig.engage("plus")
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_main_off_forgets_a_number_above_18(self):
    self._plus(10)
    self.rig.brake()
    self.rig.main = False
    self.rig.samples(2)
    self.rig.main = True
    self.rig.samples(2)
    self.rig.engage("plus")
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_a_metric_dash_forgets_a_number_above_18(self):
    self._plus(10)
    self.rig.dash = None
    self.rig.samples(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_set_at_speed_hands_back_to_the_speed_driven(self):
    # SET while driving at 18 or more with the car's number not above the speed driven: both become the speed driven,
    # and the car's own cruise is back. The way to get normal cruise back
    self._plus(10)  # 21 under 29
    self.rig.gas = True
    self.rig.v_ego = true_ms(40)
    self.rig.pulse("minus", dash=40)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))
    self.rig.gas = False
    self._plus(1)  # the car's own cruise from now on
    self.assertEqual((0, False), (self.rule.target, self.rule.active))

  def test_set_under_a_car_number_above_the_speed_driven_is_minus(self):
    self._plus(10)  # 21 under 29
    self.rig.gas = True
    self.rig.v_ego = true_ms(27)  # 6 over the 21, but under the car's 29: the car steps its number down
    self.rig.pulse("minus", dash=28)
    self.assertEqual((20, True), (self.rule.target, self.rule.active))

  def test_set_near_the_low_speed_is_minus(self):
    self._plus(10)  # 21 under 29
    self.rig.gas = True
    self.rig.v_ego = true_ms(24)  # 3 over: "-" with the accelerator down, as the car takes it
    self.rig.pulse("minus", dash=28)
    self.assertEqual((20, True), (self.rule.target, self.rule.active))

  def test_minus_from_18_one_under_the_cars_number(self):
    # entered at 17 under the car's 18, "+" to 18 under 19: one apart. "-" takes the car to 18 and the low speed to 17,
    # in the same update when the car's drop comes with the lever's first sample or after it: no hand-back between
    rig = Rig()
    rig.pulse("minus")
    rig.pulse("plus", dash=19)
    self.assertEqual((18, 19), (rig.rule.target, rig.dash))
    for drop_at in (0, 1, 3):
      rig.pulse("minus", dash=18, dash_at=drop_at)
      self.assertEqual((17, True), (rig.rule.target, rig.rule.active), drop_at)
      rig.pulse("plus", dash=19)
      self.assertEqual((18, True), (rig.rule.target, rig.rule.active), drop_at)

  def test_a_drop_ahead_of_its_lever_one_apart_hands_back_there(self):
    # the 1 in 540 "-" clicks whose number came an update before the lever's first sample: one apart, the car's number
    # is then the low speed, and it hands back there: one click short, never faster
    rig = Rig()
    rig.pulse("minus")
    rig.pulse("plus", dash=19)
    rig.samples(5)
    rig.before_frame(1)
    rig.dash = 18
    rig.step(1)
    self.assertEqual((0, 0, False), (rig.rule.target, rig.rule.stored, rig.rule.active))
    rig.pulse("minus")
    self.assertEqual((0, False), (rig.rule.target, rig.rule.active))  # the car's 18 only just came: no entry from it

  def test_a_drop_with_no_lever_to_the_low_speed_hands_back(self):
    self._plus(10)  # 21 under 29
    self.rig.dash = 22  # the car's number down some other way, still above: nothing
    self.rig.samples(5)
    self.assertEqual((21, True), (self.rule.target, self.rule.active))
    self.rig.dash = 21  # at the low speed: the car's own number again, the same speed
    self.rig.step(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_a_drop_with_no_lever_below_the_low_speed_hands_back(self):
    self._plus(10)  # 21 under 29
    self.rig.dash = 20
    self.rig.step(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

  def test_a_rise_with_no_lever_above_18_keeps_it(self):
    self._plus(10)  # 21 under 29
    self.rig.dash = 40
    self.rig.samples(10)
    self.assertEqual((21, True), (self.rule.target, self.rule.active))

  def test_the_standstill_hold_keeps_a_number_above_18(self):
    self._plus(10)
    self.rig.state, self.rig.standstill, self.rig.v_ego = 7, True, 0.
    self.rig.samples(20)
    self.assertEqual((21, True), (self.rule.target, self.rule.active))


class NeverFasterRig(Rig):
  """A Rig that checks, after every update, the property behind Change A: a low speed in force is below the car's own
  number, and with the cruise staying on the rule lets go of a low speed only to a car's number not above it, or by a SET
  (the accelerator and the lever down) at a speed driven of 18 or more that the car's number is not above."""

  def __init__(self, test: unittest.TestCase, seed: int):
    self.test, self.seed = test, seed
    self.hand_backs = self.in_force = self.above_18 = 0
    self._prev = (0, False)
    super().__init__()

  def after_update(self) -> None:
    rule, (prev_target, prev_active) = self.rule, self._prev
    if rule.active:
      self.test.assertTrue(self.dash is not None and 0 < rule.target < self.dash, (self.seed, self.t, rule.target, self.dash))
      self.test.assertLess(rule.low_speed, true_ms(self.dash))
      self.in_force += 1
      self.above_18 += rule.target >= 18
    if prev_active and not rule.target and self.main and self.active and self.dash is not None:
      number = lss.dash_number(self.v_ego)
      by_set = self.gas and self.minus and number >= 18 and self.dash <= number
      self.test.assertTrue(self.dash <= prev_target or by_set, (self.seed, self.t, prev_target, self.dash, number))
      self.hand_backs += 1
    self._prev = (rule.target, rule.active)


class TestLowSetSpeedNeverFaster(unittest.TestCase):
  def _drive(self, seed: int) -> NeverFasterRig:
    """A random drive: clicks and held levers the car answers, SET with the accelerator, brake and RES or SET, the car's
    number moving with no lever, speed changes, cruise main off, stops in the hold."""
    rng = random.Random(seed)
    rig = NeverFasterRig(self, seed)
    rig.dash = rng.choice((18, 19, 25, 33))
    for _ in range(140):
      action = rng.choice(("plus", "plus", "plus", "minus", "minus", "held_plus", "held_minus", "set_gas", "set_low",
                           "brake_res", "rise", "drop", "speed", "wait", "main", "stand"))
      car = rig.dash
      if action in ("plus", "minus"):
        moved = min(car + 1, 130) if action == "plus" else max(car - 1, 18)
        rig.pulse(action, dash=moved if rig.active else None, dash_at=rng.randrange(0, 4))
      elif action == "held_plus":
        rig.pulse("plus", samples=rng.randrange(10, 20), dash=min((car // 5 + 1) * 5, 130) if rig.active else None)
      elif action == "held_minus":
        rig.pulse("minus", samples=rng.randrange(10, 20), dash=max(((car - 1) // 5) * 5, 18) if rig.active else None)
      elif action == "set_gas":
        rig.gas = True
        rig.v_ego = true_ms(rng.randrange(8, 60))
        number = lss.dash_number(rig.v_ego)
        took = number >= 18 and car <= number  # the car's own SET with the accelerator down; else it steps down
        rig.pulse("minus", dash=(number if took else max(car - 1, 18)) if rig.active else None, dash_at=3)
        rig.gas = False
      elif action == "set_low":
        rig.brake()
        rig.v_ego = true_ms(rng.randrange(5, 18))
        rig.engage("minus", dash=19)
      elif action == "brake_res":
        rig.brake()
        rig.samples(rng.randrange(1, 20))
        rig.engage(rng.choice(("plus", "plus", "minus")))
      elif action in ("rise", "drop"):
        rig.dash = min(car + rng.randrange(1, 8), 130) if action == "rise" else max(car - rng.randrange(1, 4), 18)
        rig.samples(rng.randrange(1, 8))
      elif action == "speed":
        rig.v_ego = true_ms(rng.randrange(5, 60))
        rig.samples(3)
      elif action == "wait":
        rig.samples(rng.randrange(1, 30))
      elif action == "main":
        rig.main = rig.active = False
        rig.samples(3)
        rig.main = True
        rig.samples(3)
      else:
        rig.standstill, rig.v_ego, rig.state = True, 0., 7
        rig.samples(10)
        rig.standstill, rig.v_ego, rig.state = False, true_ms(12), 8
        rig.samples(5)
    return rig

  def test_never_above_the_cars_number_and_no_hand_back_speeds_up(self):
    in_force = above_18 = hand_backs = 0
    for seed in range(60):
      rig = self._drive(seed)
      in_force, above_18, hand_backs = in_force + rig.in_force, above_18 + rig.above_18, hand_backs + rig.hand_backs
    # the drives did hold low speeds, above 18 as well, and did let go of them
    self.assertGreater(in_force, 100000)
    self.assertGreater(above_18, 10000)
    self.assertGreater(hand_backs, 30)


class TestLowSetSpeedDashNumber(unittest.TestCase):
  """Change B (r93, its own switch): the number the car controller shows on the dash in the car's own 0x399 frame."""

  def setUp(self):
    self.rig = Rig(dash_shown=True)
    self.rule = self.rig.rule
    for _ in range(4):
      self.rig.pulse("minus")
    self.assertEqual(14, self.rule.target)

  def _feed(self, *frames, src=0) -> None:
    """These frames of the car's in the next update, and from then on no frames of the Rig's own."""
    self.rig.sm = False
    self.rule.feed_frames([(0, [(lss.SM_ADDR, f, src) for f in frames])])
    self.rig.step(1)

  def test_shows_the_low_speed_in_the_cars_frame(self):
    self.assertEqual(14, self.rule.dash_show)
    self.assertEqual(sm_frame(18), self.rule.sm_frame)
    self.assertEqual(bytes((0x10, 0x66, 0x00, 14, 0, 0, 0, 0)), self.rule.dash_frame)

  def test_only_byte3_is_changed(self):
    car = bytes((0x1F, 0x46, 0x02, 33, 0xAA, 0x00, 0x20, 0xFF))
    self._feed(car)
    self.assertEqual(car[:3] + bytes((14,)) + car[4:], self.rule.dash_frame)

  def test_it_follows_the_low_speed_past_18(self):
    shown = []
    for n in range(8):
      self.rig.pulse("plus", dash=19 + n)
      shown.append(self.rule.dash_show)
    self.assertEqual(list(range(15, 23)), shown)
    self.assertEqual(sm_frame(26)[:3] + bytes((22,)) + sm_frame(26)[4:], self.rule.dash_frame)

  def test_in_the_active_and_standstill_hold_states_only(self):
    for state in range(16):
      self._feed(sm_frame(18, state=state))
      self.assertEqual(14 if state in (5, 6, 10, 11) else 0, self.rule.dash_show, state)
      self.assertEqual(state in (5, 6, 10, 11), self.rule.dash_frame is not None, state)

  def test_not_with_main_off_in_the_cars_frame(self):
    self._feed(sm_frame(18, main=False))
    self.assertEqual((0, None), (self.rule.dash_show, self.rule.dash_frame))

  def test_the_other_bits_of_the_frame_do_not_matter(self):
    for car in (sm_frame(18, lines=0), sm_frame(18, fault=True), sm_frame(18, b0_rest=0xEF), sm_frame(18, tail=b"\xff" * 4)):
      self._feed(car)
      self.assertEqual(14, self.rule.dash_show, car.hex())

  def test_stops_in_the_update_the_cars_frame_says_armed(self):
    self._feed(sm_frame(18, state=2))
    self.assertEqual(0, self.rule.dash_show)
    self.assertTrue(self.rule.active)  # the low speed itself is not the frame's business
    self._feed(sm_frame(18))
    self.assertEqual(14, self.rule.dash_show)

  def test_stops_with_the_cruise_off_before_the_cars_frame_says_so(self):
    self.rig.sm = False  # the car's last frame still says active
    self.rig.active = False
    self.rig.step(1)
    self.assertEqual((0, None, 14), (self.rule.dash_show, self.rule.dash_frame, self.rule.stored))

  def test_brake_and_res(self):
    self.rig.brake()
    self.assertEqual(0, self.rule.dash_show)
    self.assertEqual([0] * 5 * FRAME_EVERY, self.rig.shown[-5 * FRAME_EVERY:])
    self.rig.engage("plus")
    self.assertEqual(14, self.rule.dash_show)

  def test_not_from_a_frame_older_than_1_2_s(self):
    self._feed(sm_frame(18))
    self.rig.sm = False
    self.rig.step(lss.DASH_FRAME_MAX_AGE)
    self.assertEqual(14, self.rule.dash_show)  # 120 updates after it
    self.rig.step(1)
    self.assertEqual((0, None), (self.rule.dash_show, self.rule.dash_frame))
    self._feed(sm_frame(18))
    self.assertEqual(14, self.rule.dash_show)

  def test_the_cars_rate_keeps_it_going(self):
    # one frame every 1.02 s (102 updates), and nothing else: shown in every update
    self.rig.sm = False
    shown = []
    for _ in range(5):
      self._feed(sm_frame(18))
      shown.append(self.rule.dash_show)
      for _ in range(101):
        self.rig.step(1)
        shown.append(self.rule.dash_show)
    self.assertEqual([14] * len(shown), shown)

  def test_never_above_the_cars_own_number(self):
    self.assertEqual(14, lss.dash_number_shown(sm_frame(14), 14))
    self.assertEqual(0, lss.dash_number_shown(sm_frame(14), 15))
    self.assertEqual(0, lss.dash_number_shown(sm_frame(0), 5))
    self.assertEqual(0, lss.dash_number_shown(sm_frame(18), 0))
    self.assertEqual(1, lss.dash_number_shown(sm_frame(18), 1))
    self.assertEqual(0, lss.dash_number_shown(sm_frame(18)[:7], 5))
    self.assertEqual(0, lss.dash_number_shown(b"", 5))
    for car in range(256):
      for low in range(0, 140, 7):
        shown = lss.dash_number_shown(sm_frame(car), low)
        self.assertTrue(shown == 0 or 1 <= shown <= car, (car, low))

  def test_dash_frame(self):
    self.assertIsNone(lss.dash_frame(sm_frame(18), 0))
    self.assertIsNone(lss.dash_frame(b"", 14))
    self.assertIsNone(lss.dash_frame(sm_frame(18)[:7], 14))
    car = bytes(range(10, 18))
    self.assertEqual(bytes((10, 11, 12, 9, 14, 15, 16, 17)), lss.dash_frame(car, 9))

  def test_only_the_cars_frames_from_bus_0_with_8_bytes(self):
    self.rig.sm = False
    for src, frame in ((2, sm_frame(18, state=2)), (128, sm_frame(18, state=2)), (130, sm_frame(18, state=2)), (0, sm_frame(18, state=2)[:7])):
      self.rule.feed_frames([(0, [(lss.SM_ADDR, frame, src)])])
      self.rig.step(1)
      self.assertEqual((sm_frame(18), 14), (self.rule.sm_frame, self.rule.dash_show), src)

  def test_the_latest_frame_of_an_update(self):
    self._feed(sm_frame(18), sm_frame(18, state=2))
    self.assertEqual(0, self.rule.dash_show)
    self._feed(sm_frame(18, state=2), sm_frame(18))
    self.assertEqual(14, self.rule.dash_show)

  def test_nothing_while_no_low_speed_is_held(self):
    rig = Rig(dash_shown=True)
    rig.samples(30)
    self.assertEqual({0}, set(rig.shown))
    rig.pulse("minus")
    rig.pulse("plus", dash=19)
    rig.gas, rig.v_ego = True, true_ms(30)
    rig.pulse("minus", dash=30)  # SET at speed: the car's own cruise again
    rig.samples(30)
    self.assertEqual(([0] * 30 * FRAME_EVERY, 0), (rig.shown[-30 * FRAME_EVERY:], rig.rule.target))

  def test_also_in_the_standstill_hold_states(self):
    # stopped in traffic the dash keeps the comma's number instead of flipping to the car's at every stop
    self.rig.state, self.rig.standstill, self.rig.v_ego = 7, True, 0.
    for state in (10, 11):
      self.rig.sm_state = state
      self.rig.samples(2)
      self.assertEqual((14, True), (self.rule.dash_show, self.rule.active), state)
    self.rig.sm_state = None
    self.rig.samples(2)
    self.assertEqual(14, self.rule.dash_show)


class TraceRig(Rig):
  """A Rig that keeps what the rule held in every update (all but the dash number)."""

  def __init__(self, **kwargs):
    self.trace: list[tuple] = []
    super().__init__(**kwargs)

  def after_update(self) -> None:
    r = self.rule
    self.trace.append((r.target, r.stored, r.active, r.low_speed, r.low_speed_cluster, r.minus, r.plus))


class TestLowSetSpeedSwitchOff(unittest.TestCase):
  """With a switch off nothing it would add may happen: the dash switch only adds the number, and Cruise Below 18 off is
  the car as without the feature, with the dash switch on or off."""

  def _drive(self, rig: Rig) -> None:
    for _ in range(3):
      rig.pulse("minus")
    for n in range(10):
      rig.pulse("plus", dash=19 + n)
    rig.brake()
    rig.engage("plus")
    rig.pulse("minus", dash=27)
    rig.gas, rig.v_ego = True, true_ms(40)
    rig.pulse("minus", dash=40)

  def test_the_dash_switch_changes_nothing_but_the_number(self):
    rigs = [TraceRig(dash_shown=False), TraceRig(dash_shown=True)]
    for rig in rigs:
      self._drive(rig)
    self.assertEqual(rigs[0].trace, rigs[1].trace)
    self.assertGreater(sum(1 for t in rigs[0].trace if t[2]), 500)  # a low speed in force for most of it
    self.assertEqual({0}, set(rigs[0].shown))
    self.assertGreater(sum(1 for x in rigs[1].shown if x), 500)

  def _car(self, params) -> list:
    """The real car interface over the same frames: "-" clicks on the car's 18, "+" clicks it takes, the car's 0x399 on
    every change and every second. What it publishes and sends, in every update."""
    CI = build_interface(params)
    CI.update([])
    pack = CANPacker(DBC[CAR][Bus.pt]).make_can_msg
    CC_SP = structs.CarControlSP()
    out, dash, sm_last = [], 18, b""
    for n in range(2400):
      phase = n % 300
      minus = n < 600 and 100 <= phase < 145
      plus = n >= 600 and 100 <= phase < 145
      if plus and phase == 110:
        dash += 1
      frames = [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": 1, "CRUISE_STATE": 8, "GAS_RELEASED": 1}),
                pack("PCM_CRUISE_2", 0, {"MAIN_ON": 1, "SET_SPEED": 28}),
                pack("BODY_CONTROL_STATE_2", 0, {"UNITS": 3}),
                pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": 20. for w in ("FL", "FR", "RL", "RR")})]
      if n % FRAME_EVERY == 0:
        frames.append(CanData(lss.LEVER_ADDR, lever_frame(minus=minus, plus=plus), 0))
      if n % 100 == 0 or sm_frame(dash) != sm_last:
        sm_last = sm_frame(dash)
        frames.append(CanData(lss.SM_ADDR, sm_last, 0))
      cs, cs_sp = CI.update([(n * 10_000_000, frames)])
      CC = structs.CarControl()
      CC.enabled, CC.longActive = True, True
      _, msgs = CI.apply(CC.as_reader(), CC_SP, n * 10_000_000)
      out.append((repr(cs), cs_sp, [(a, bytes(d), b) for a, d, b in msgs]))
    return out

  def test_cruise_below_18_off_is_the_car_without_it(self):
    plain = self._car({})
    for params in ({"ToyotaLowSetSpeed": False, "ToyotaLowSetSpeedFloor": 9, "ToyotaLowSetSpeedDash": True},
                   {"ToyotaLowSetSpeed": 0, "ToyotaLowSetSpeedDash": 1}, {"ToyotaLowSetSpeedDash": True}):
      self.assertEqual(plain, self._car(params), params)
    self.assertEqual({(0., 0., 0)}, {(sp.cruiseLowSpeed, sp.cruiseLowSpeedCluster, sp.cruiseLowDash) for _, sp, _ in plain})

  def test_the_dash_switch_off_sends_and_publishes_no_number(self):
    off, on = self._car(ON), self._car(ON_DASH)
    self.assertEqual([cs for cs, _, _ in off], [cs for cs, _, _ in on])
    for (_, sp_off, msgs_off), (_, sp_on, msgs_on) in zip(off, on, strict=True):
      self.assertEqual(0, sp_off.cruiseLowDash)
      self.assertEqual(sp_off, structs.CarStateSP(**{**sp_on.__dict__, "cruiseLowDash": 0}))
      self.assertEqual(msgs_off, [m for m in msgs_on if m[0] != lss.SM_ADDR])
      self.assertEqual([], [m for m in msgs_off if m[0] in (lss.SM_ADDR, lss.LEVER_ADDR)])
    held = [sp.cruiseLowSpeedCluster for _, sp, _ in on]
    shown = [sp.cruiseLowDash for _, sp, _ in on]
    self.assertEqual(sorted({round(v / CV.MPH_TO_MS) for v in held if v}), list(range(16, 23)))  # 17, 16, then up past 18
    self.assertEqual({round(v / CV.MPH_TO_MS) for v in held if v}, {s for s in shown if s})
    sends = [m for _, _, msgs in on for m in msgs if m[0] == lss.SM_ADDR]
    self.assertGreater(len(sends), 150)
    self.assertTrue(all(m[2] == 0 and len(m[1]) == 8 and 16 <= m[1][3] <= 22 for m in sends))


class TestLowSetSpeedMinusPressRemoved(unittest.TestCase):
  """r93: the comma's own "-" press (r90, proven inert on the car) is gone, with its switch, its flags and its field."""

  def test_no_rule_part_left(self):
    for name in ("MinusPress", "minus_frame", "LEVER_IDLE", "LEVER_IDLE_MINUS", "MINUS_PRESS_FRAMES", "MINUS_PRESS_SEND_AGE",
                 "MINUS_PRESS_SETTLE_FRAMES", "MINUS_PRESS_WAIT_FRAMES", "MINUS_PRESS_WATCH_FRAMES", "MINUS_PRESS_BLANK_FRAMES"):
      self.assertFalse(hasattr(lss, name), name)
    rule = LowSetSpeed()
    for name in ("send_minus", "minus_state", "minus_press_enabled", "minus_frame", "frame", "_blank", "_goal", "_timer"):
      self.assertFalse(hasattr(rule, name), name)

  def test_no_flag_left(self):
    self.assertNotIn("LOW_SET_SPEED_MINUS_PRESS", ToyotaFlagsSP.__members__)
    self.assertFalse(hasattr(ToyotaSafetyFlagsSP, "LEVER_MINUS"))
    self.assertEqual(ToyotaFlagsSP.LOW_SET_SPEED_DASH.value, 2 ** 18)  # its bit, now the dash's
    self.assertEqual(ToyotaSafetyFlagsSP.DASH_SPEED, 0x40)

  def test_no_field_left(self):
    fields = structs.CarStateSP.__dataclass_fields__
    self.assertNotIn("cruiseLowMinusPress", fields)
    self.assertEqual(0, structs.CarStateSP().cruiseLowDash)
    self.assertIs(int, type(structs.CarStateSP().cruiseLowDash))

  def test_the_old_switch_latches_nothing(self):
    old = build_interface({**ON, "ToyotaLowSetSpeedMinusPress": True})
    plain = build_interface(ON)
    self.assertEqual((plain.CP_SP.flags, plain.CP_SP.safetyParam), (old.CP_SP.flags, old.CP_SP.safetyParam))
    self.assertEqual(0, old.CP_SP.safetyParam)
    self.assertFalse(old.CC.low_set_speed_dash)


class TestLowSetSpeedCarStart(unittest.TestCase):
  def _latched(self, params, car=CAR, hybrid=True):
    CI = build_interface(params, car, hybrid)
    flags = CI.CP_SP.flags
    return (bool(flags & ToyotaFlagsSP.LOW_SET_SPEED), bool(flags & ToyotaFlagsSP.LOW_SET_SPEED_DASH),
            (flags & lss.FLOOR_FLAGS_MASK) >> lss.FLOOR_FLAGS_SHIFT, CI.CP_SP.safetyParam & ToyotaSafetyFlagsSP.DASH_SPEED)

  def test_off_by_default(self):
    CI = build_interface({})
    self.assertEqual((0, 0), (CI.CP_SP.flags & (ToyotaFlagsSP.LOW_SET_SPEED | ToyotaFlagsSP.LOW_SET_SPEED_DASH | lss.FLOOR_FLAGS_MASK),
                              CI.CP_SP.safetyParam))
    self.assertIsNone(CI.CS.low_set_speed)
    self.assertFalse(CI.CC.low_set_speed_dash)

  def test_off_when_switched_off(self):
    self.assertEqual((False, False, 0, 0), self._latched({"ToyotaLowSetSpeed": False, "ToyotaLowSetSpeedFloor": 9, "ToyotaLowSetSpeedDash": True}))

  def test_on(self):
    self.assertEqual((True, False, 0, 0), self._latched(ON))
    CI = build_interface(ON)
    self.assertIsNotNone(CI.CS.low_set_speed)
    self.assertEqual((5, False), (CI.CS.low_set_speed.floor, CI.CS.low_set_speed.dash_enabled))
    self.assertFalse(CI.CC.low_set_speed_dash)
    self.assertEqual(0, CI.CP_SP.safetyParam)  # the feature itself asks nothing of the panda

  def test_the_floor_setting(self):
    for floor in (5, 9, 12, 17):
      CI = build_interface({**ON, "ToyotaLowSetSpeedFloor": floor})
      self.assertEqual(floor, CI.CS.low_set_speed.floor)
      self.assertEqual(floor - 5, (CI.CP_SP.flags & lss.FLOOR_FLAGS_MASK) >> lss.FLOOR_FLAGS_SHIFT)

  def test_a_floor_out_of_range(self):
    self.assertEqual(5, build_interface({**ON, "ToyotaLowSetSpeedFloor": 0}).CS.low_set_speed.floor)
    self.assertEqual(17, build_interface({**ON, "ToyotaLowSetSpeedFloor": 18}).CS.low_set_speed.floor)
    self.assertEqual(17, build_interface({**ON, "ToyotaLowSetSpeedFloor": 250}).CS.low_set_speed.floor)

  def test_values_that_are_not_numbers(self):
    self.assertEqual(5, build_interface({**ON, "ToyotaLowSetSpeedFloor": None}).CS.low_set_speed.floor)
    self.assertEqual(5, build_interface({**ON, "ToyotaLowSetSpeedFloor": "x"}).CS.low_set_speed.floor)
    self.assertEqual((False, False, 0, 0), self._latched({"ToyotaLowSetSpeed": None, "ToyotaLowSetSpeedFloor": None,
                                                           "ToyotaLowSetSpeedDash": None}))
    self.assertEqual((True, False, 0, 0), self._latched({**ON, "ToyotaLowSetSpeedDash": None}))
    for value in (float("inf"), float("-inf"), float("nan")):
      self.assertEqual((False, False, 0, 0), self._latched({**ON_DASH, "ToyotaLowSetSpeed": value}), value)
      self.assertEqual((True, False, 0, 0), self._latched({**ON_DASH, "ToyotaLowSetSpeedDash": value}), value)
      self.assertEqual(5, build_interface({**ON, "ToyotaLowSetSpeedFloor": value}).CS.low_set_speed.floor, value)

  def test_stored_as_text(self):
    self.assertEqual((True, True, 7, 0x40), self._latched({"ToyotaLowSetSpeed": "1", "ToyotaLowSetSpeedFloor": "12",
                                                           "ToyotaLowSetSpeedDash": "1"}))

  def test_the_dash_switch(self):
    self.assertEqual((True, True, 0, 0x40), self._latched(ON_DASH))
    CI = build_interface(ON_DASH)
    self.assertTrue(CI.CS.low_set_speed.dash_enabled)
    self.assertTrue(CI.CC.low_set_speed_dash)
    self.assertEqual(0x40, CI.CP_SP.safetyParam)

  def test_the_dash_switch_alone_is_nothing(self):
    self.assertEqual((False, False, 0, 0), self._latched({"ToyotaLowSetSpeed": False, "ToyotaLowSetSpeedDash": True}))

  def test_not_with_stock_longitudinal(self):
    self.assertEqual((False, False, 0, 0), self._latched({**ON_DASH, "ToyotaEnforceStockLongitudinal": True}))

  def test_not_on_a_car_that_is_not_a_hybrid(self):
    self.assertEqual((False, False, 0, 0), self._latched(ON_DASH, hybrid=False))

  def test_not_before_tss2(self):
    self.assertEqual((False, False, 0, 0), self._latched(ON_DASH, car="TOYOTA_COROLLA"))
    CI = build_interface()  # and the condition on its own
    CP_SP = structs.CarParamsSP()
    CI.CP.flags &= ~ToyotaFlags.TSS2.value
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_DASH)
    self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_a_switch_is_on_only_as_1(self):
    self.assertEqual((False, False, 0, 0), self._latched({**ON_DASH, "ToyotaLowSetSpeed": 2}))
    self.assertEqual((True, False, 0, 0), self._latched({**ON_DASH, "ToyotaLowSetSpeedDash": 2}))

  def test_only_on_the_car_it_was_measured_on(self):
    self.assertEqual("TOYOTA_HIGHLANDER_TSS2", lss.MEASURED_CAR)
    for car in ("TOYOTA_RAV4_TSS2", "TOYOTA_RAV4_TSS2_2022", "TOYOTA_CAMRY_TSS2", "LEXUS_RX_TSS2", "TOYOTA_HIGHLANDER"):
      self.assertEqual((False, False, 0, 0), self._latched(ON_DASH, car=car), car)
      CI = build_interface(ON_DASH, car)
      self.assertIsNone(CI.CS.low_set_speed, car)
      self.assertFalse(CI.CC.low_set_speed_dash, car)

  def test_not_with_secoc_or_the_gas_interceptor(self):
    CI = build_interface()
    for change in ("secoc", "interceptor"):
      CP_SP = structs.CarParamsSP()
      flags = CI.CP.flags
      if change == "secoc":
        CI.CP.flags |= ToyotaFlags.SECOC.value
      else:
        CP_SP.enableGasInterceptor = True
      _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_DASH)
      CI.CP.flags = flags
      self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam), change)

  def test_not_without_the_cars_own_cruise(self):
    CI = build_interface()
    CP_SP = structs.CarParamsSP()
    CI.CP.pcmCruise = False
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_DASH)
    self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_the_dash_needs_the_plain_rx_set(self):
    # the panda keeps the car's 0x399 frame only with its plain torque RX set: not LTA, not alt brake, not a DSU-less car
    CI = build_interface()
    base = CI.CP.safetyConfigs[0].safetyParam
    for flag in (ToyotaSafetyFlags.LTA, ToyotaSafetyFlags.ALT_BRAKE):
      CP_SP = structs.CarParamsSP()
      CI.CP.safetyConfigs[0].safetyParam = base | flag.value
      _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_DASH)
      self.assertEqual((ToyotaFlagsSP.LOW_SET_SPEED.value, 0), (CP_SP.flags, CP_SP.safetyParam), flag)
    CI.CP.safetyConfigs[0].safetyParam = base
    CP_SP = structs.CarParamsSP()
    CI.CP.flags |= ToyotaFlags.UNSUPPORTED_DSU.value
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_DASH)
    self.assertEqual((ToyotaFlagsSP.LOW_SET_SPEED.value, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_nothing_else_is_touched(self):
    plain, on = build_interface({}), build_interface(ON_DASH)
    ours = ToyotaFlagsSP.LOW_SET_SPEED | ToyotaFlagsSP.LOW_SET_SPEED_DASH | lss.FLOOR_FLAGS_MASK
    self.assertEqual(plain.CP_SP.flags, on.CP_SP.flags & ~ours)
    self.assertEqual(plain.CP_SP.safetyParam, on.CP_SP.safetyParam & ~ToyotaSafetyFlagsSP.DASH_SPEED)
    self.assertEqual(plain.CP.safetyConfigs[0].safetyParam, on.CP.safetyConfigs[0].safetyParam)
    self.assertEqual(plain.CP.flags, on.CP.flags)

  def test_what_other_features_latched_is_kept(self):
    # the brake-hold bits and the steering torque cap code are latched before this one, in the same two fields
    CI = build_interface()
    CP_SP = structs.CarParamsSP()
    flags = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD.value | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value
    safety = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES | TORQUE_CAP_MASK
    CP_SP.flags, CP_SP.safetyParam = flags, safety
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, {**ON_DASH, "ToyotaLowSetSpeedFloor": 9})
    ours = ToyotaFlagsSP.LOW_SET_SPEED.value | ToyotaFlagsSP.LOW_SET_SPEED_DASH.value | lss.flags_floor_code(9)
    self.assertEqual(flags | ours, CP_SP.flags)
    self.assertEqual(safety | ToyotaSafetyFlagsSP.DASH_SPEED, CP_SP.safetyParam)


class TestLowSetSpeedCarState(unittest.TestCase):
  """The real Toyota carstate: the car's frames in, CarStateSP out."""

  def setUp(self):
    self.CI = build_interface(ON)
    self.packer = CANPacker(DBC[CAR][Bus.pt])
    self.CI.update([])
    self.nanos = 0
    self.units = 3      # BODY_CONTROL_STATE_2.UNITS: miles
    self.dash = 18
    self.active = True
    self.state = 8
    self.kph = 20.
    self.gas_released = 1
    self.main_on = 1
    self.n = 0
    self._run(60)

  def _update(self, minus=False, plus=False, lever=True):
    pack = self.packer.make_can_msg
    frames = [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": self.active, "CRUISE_STATE": self.state, "GAS_RELEASED": self.gas_released}),
              pack("PCM_CRUISE_2", 0, {"MAIN_ON": self.main_on, "SET_SPEED": 28}),
              pack("PCM_CRUISE_SM", 0, {"UI_SET_SPEED": self.dash}),
              pack("BODY_CONTROL_STATE_2", 0, {"UNITS": self.units}),
              pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.kph for w in ("FL", "FR", "RL", "RR")})]
    if lever and self.n % FRAME_EVERY == 0:
      frames.append(CanData(lss.LEVER_ADDR, lever_frame(active=self.active, minus=minus, plus=plus), 0))
    self.n += 1
    self.nanos += 10_000_000
    return self.CI.update([(self.nanos, frames)])

  def _run(self, n, **lever):
    out = None
    for _ in range(n):
      out = self._update(**lever)
    return out

  def test_idle(self):
    _, cs_sp = self._run(10)
    self.assertEqual((False, False, 0., 0., 0), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus, cs_sp.cruiseLowSpeed,
                                                 cs_sp.cruiseLowSpeedCluster, cs_sp.cruiseLowDash))

  def test_a_click_at_18_is_published(self):
    _, cs_sp = self._run(7 * FRAME_EVERY, minus=True)
    self.assertTrue(cs_sp.cruiseLeverMinus)
    self.assertFalse(cs_sp.cruiseLeverPlus)
    cs, cs_sp = self._run(3 * FRAME_EVERY)
    self.assertFalse(cs_sp.cruiseLeverMinus)
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)
    self.assertAlmostEqual(17 * lss.DASH_KPH_PER_MPH / 3.6, cs_sp.cruiseLowSpeed, places=5)
    self.assertLess(cs_sp.cruiseLowSpeed, cs.cruiseState.speed)  # below the car's own 28 km/h
    self.assertTrue(cs.cruiseState.enabled)

  def test_the_plus_bit_is_published(self):
    _, cs_sp = self._run(2 * FRAME_EVERY, plus=True)
    self.assertEqual((False, True), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))

  def test_a_dash_in_km_is_inert(self):
    for units in (1, 2):
      self.units = units
      self._run(7 * FRAME_EVERY, minus=True)
      _, cs_sp = self._run(3 * FRAME_EVERY)
      self.assertEqual((0., 0.), (cs_sp.cruiseLowSpeed, cs_sp.cruiseLowSpeedCluster), units)

  def test_both_mile_settings_work(self):
    self.units = 4
    self._run(7 * FRAME_EVERY, minus=True)
    _, cs_sp = self._run(3 * FRAME_EVERY)
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)

  def test_no_units_reading_is_inert(self):
    self.units = 0
    self._run(7 * FRAME_EVERY, minus=True)
    _, cs_sp = self._run(3 * FRAME_EVERY)
    self.assertEqual(0., cs_sp.cruiseLowSpeedCluster)

  def test_the_cruise_off_publishes_nothing(self):
    self._run(7 * FRAME_EVERY, minus=True)
    self._run(3 * FRAME_EVERY)
    self.active = False
    _, cs_sp = self._run(5)
    self.assertEqual((0., 0.), (cs_sp.cruiseLowSpeed, cs_sp.cruiseLowSpeedCluster))
    self.assertEqual(17, self.CI.CS.low_set_speed.stored)

  def test_the_standstill_hold_state_reaches_the_rule(self):
    self.state = 7
    self._run(5)
    self._run(7 * FRAME_EVERY, minus=True)
    _, cs_sp = self._run(3 * FRAME_EVERY)
    self.assertEqual(0., cs_sp.cruiseLowSpeedCluster)

  def test_standing_reaches_the_rule(self):
    self.kph = 0.
    self._run(5)
    self._run(7 * FRAME_EVERY, minus=True)
    _, cs_sp = self._run(3 * FRAME_EVERY)
    self.assertEqual(0., cs_sp.cruiseLowSpeedCluster)

  def _click(self, **lever):
    self._run(7 * FRAME_EVERY, **lever)
    return self._run(3 * FRAME_EVERY)

  def test_the_speed_driven_reaches_the_rule(self):
    self.active = False
    self._run(3 * FRAME_EVERY)
    self.kph = 20.  # numbered 13 on the dash
    self._run(2 * FRAME_EVERY, minus=True)
    self.active, self.dash = True, 19  # SET engages below 18: the car's own number is 19
    _, cs_sp = self._run(5 * FRAME_EVERY, minus=True)
    self.assertAlmostEqual(13 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)

  def test_the_accelerator_reaches_the_rule(self):
    for gas_released, number in ((1, 12), (0, 17)):
      self.setUp()
      for _ in range(5):
        _, cs_sp = self._click(minus=True)
      self.assertAlmostEqual(13 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)
      self.kph = 17 * lss.DASH_KPH_PER_MPH  # 4 over the 13 held: SET with the accelerator down, "-" with it up
      self.gas_released = gas_released
      self._run(200)  # the carstate's speed filter settles
      _, cs_sp = self._click(minus=True)
      self.assertAlmostEqual(number * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5, msg=gas_released)

  def test_cruise_main_off_reaches_the_rule(self):
    self._click(minus=True)
    self.active = False
    self._run(5)
    self.assertEqual(17, self.CI.CS.low_set_speed.stored)
    self.main_on = 0
    _, cs_sp = self._run(5)
    self.assertEqual((0, 0), (self.CI.CS.low_set_speed.target, self.CI.CS.low_set_speed.stored))
    self.assertEqual(0., cs_sp.cruiseLowSpeedCluster)

  def test_the_dash_number_is_published(self):
    # with the dash switch: the low speed, once the car's 0x399 says main on and active. _update packs PCM_CRUISE_SM with
    # UI_SET_SPEED alone (MAIN_ON 0, CRUISE_CONTROL_STATE 0): a frame to show nothing in
    self.CI = build_interface(ON_DASH)
    self.CI.update([])
    self._run(60)
    _, cs_sp = self._click(minus=True)
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)
    self.assertEqual(0, cs_sp.cruiseLowDash)  # the car's frame says state 0: not one to show a number in
    self.nanos += 10_000_000
    _, cs_sp = self.CI.update([(self.nanos, [CanData(lss.SM_ADDR, sm_frame(18), 0)])])
    self.assertEqual(17, cs_sp.cruiseLowDash)
    self.assertEqual(sm_frame(17), self.CI.CS.low_set_speed.dash_frame)
    self.nanos += 10_000_000
    _, cs_sp = self.CI.update([(self.nanos, [CanData(lss.SM_ADDR, sm_frame(18, state=2), 0)])])  # armed: stop at once
    self.assertEqual(0, cs_sp.cruiseLowDash)
    self.assertIsNone(self.CI.CS.low_set_speed.dash_frame)

  def test_the_dash_number_without_its_switch_is_0(self):
    self._click(minus=True)
    self.nanos += 10_000_000
    _, cs_sp = self.CI.update([(self.nanos, [CanData(lss.SM_ADDR, sm_frame(18), 0)])])
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)
    self.assertEqual(0, cs_sp.cruiseLowDash)
    self.assertIsNone(self.CI.CS.low_set_speed.dash_frame)

  def test_feature_off_reads_nothing(self):
    CI = build_interface({})
    CI.update([])
    for n in range(60):
      _, cs_sp = CI.update([(n * 10_000_000, [CanData(lss.LEVER_ADDR, lever_frame(minus=True), 0)])])
    self.assertEqual((False, False, 0., 0., 0), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus, cs_sp.cruiseLowSpeed,
                                                 cs_sp.cruiseLowSpeedCluster, cs_sp.cruiseLowDash))

  def test_other_flags_alone_do_not_start_the_rule(self):
    # the brake-hold switches on, and even the dash bit and a floor code, with Cruise Below 18 itself off
    flags = (ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES | ToyotaFlagsSP.LOW_SET_SPEED_DASH
             | lss.flags_floor_code(9))
    CI = build_interface({}, flags_sp=flags)
    self.assertIsNone(CI.CS.low_set_speed)
    CI.update([])
    for n in range(20):
      _, cs_sp = CI.update([(n * 10_000_000, [CanData(lss.LEVER_ADDR, lever_frame(minus=True), 0)])])
    self.assertEqual((False, 0., 0.), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLowSpeed, cs_sp.cruiseLowSpeedCluster))

  def test_the_true_speed_reaches_the_rule_not_the_cluster_speed(self):
    self.active = False
    self.kph = 12.4 * lss.DASH_KPH_PER_MPH
    self._run(300)  # the carstate's speed filter settles
    self._run(2 * FRAME_EVERY, minus=True)
    self.active, self.dash = True, 19
    cs, cs_sp = self._run(5 * FRAME_EVERY, minus=True)
    self.assertEqual((12, 13), (lss.dash_number(cs.vEgo), lss.dash_number(cs.vEgoCluster)))
    self.assertAlmostEqual(12 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)

  def test_the_filtered_speed_reaches_the_rule_not_the_raw_one(self):
    # the wheels a step ahead of carState.vEgo as the car speeds up: SET holds vEgo, as the dash numbers it
    self.active = False
    self.kph = 12.3 * lss.DASH_KPH_PER_MPH
    self._run(300)
    self._run(2 * FRAME_EVERY, minus=True)
    self.kph = 13.7 * lss.DASH_KPH_PER_MPH
    self.active, self.dash = True, 19
    cs, cs_sp = self._update(minus=True)  # the update of the engage
    self.assertEqual((13, 14), (lss.dash_number(cs.vEgo), lss.dash_number(cs.vEgoRaw)))
    self.assertAlmostEqual(13 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)

  def test_the_lever_bits_are_published_from_the_first_sample(self):
    while self.n % FRAME_EVERY:
      self._update()
    _, cs_sp = self._update(minus=True)  # one sample: not a pulse yet, but the car's bit as received
    self.assertEqual((True, False), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))
    _, cs_sp = self._run(FRAME_EVERY, plus=True)
    self.assertEqual((False, True), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))

  def test_every_packet_of_an_update_reaches_the_rule_in_order(self):
    # card hands over every packet that came in since the last update: the lever's frame may be in any of them, and it
    # is read in the update it arrived in
    def lever(**bits):
      return [CanData(lss.LEVER_ADDR, lever_frame(**bits), 0)]

    def update(first, second):
      self.nanos += 10_000_000
      return self.CI.update([(self.nanos, first), (self.nanos + 1, second)])[1]

    cs_sp = update(lever(minus=True), [])
    self.assertEqual((True, False), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))
    cs_sp = update([], lever(plus=True))
    self.assertEqual((False, True), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))
    cs_sp = update(lever(minus=True), lever())
    self.assertEqual((False, False), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus))  # the later packet's frame is the latest
    update([CanData(lss.SM_ADDR, sm_frame(30), 0)], [CanData(lss.SM_ADDR, sm_frame(31), 0)])
    self.assertEqual(sm_frame(31), self.CI.CS.low_set_speed.sm_frame)  # and the 0x399 frames the same way


class TestLowSetSpeedCarController(unittest.TestCase):
  """The comma's number on the dash: the rule's dash_frame on bus 0, every DASH_SEND_EVERY frames, only with openpilot
  engaged and the dash switch latched."""

  def setUp(self):
    self.CI = build_interface(ON_DASH)
    self.CI.update([])
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.rule = self.CI.CS.low_set_speed
    self.rule.sm_frame = sm_frame(25)
    self.rule.dash_show = 14
    out = self.CI.CS.out
    out.gearShifter = structs.CarState.GearShifter.drive
    out.cruiseState.enabled = True
    self.CI.CS.pcm_acc_status = 8

  def _apply(self, CI=None, enabled=True, long_active=True):
    CI = CI or self.CI
    CC = structs.CarControl()
    CC.enabled, CC.longActive = enabled, long_active
    _, msgs = CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += 10_000_000
    return msgs

  def _dash_sends(self, CI=None, enabled=True, long_active=True):
    return [(addr, bytes(dat), bus) for addr, dat, bus in self._apply(CI, enabled, long_active) if addr == lss.SM_ADDR]

  def test_sends_the_cars_frame_with_the_low_speed(self):
    self.assertEqual([(0x399, bytes((0x10, 0x66, 0x00, 14, 0, 0, 0, 0)), 0)], self._dash_sends())

  def test_only_byte3_is_changed(self):
    for car in (sm_frame(40, b0_rest=0x0F, b2=0x02, tail=bytes((1, 2, 3, 4))), sm_frame(25, lines=1, state=5)):
      self.rule.sm_frame = car
      sends = self._dash_sends()
      self.assertEqual(1, len(sends))
      sent = sends[0][1]
      self.assertEqual(car[:3] + bytes((14,)) + car[4:], sent)
      for _ in range(lss.DASH_SEND_EVERY - 1):
        self._apply()

  def test_every_fifth_frame(self):
    sent = [bool(self._dash_sends()) for _ in range(20)]
    self.assertEqual([n % 5 == 0 for n in range(20)], sent)  # 20 Hz from the car controller's own frame count

  def test_exactly_the_published_number(self):
    for shown in (1, 5, 17, 18, 24, 25):
      self.rule.dash_show = shown
      sends = self._dash_sends()
      self.assertEqual(shown, sends[0][1][3], shown)
      for _ in range(lss.DASH_SEND_EVERY - 1):
        self.assertEqual([], self._dash_sends())

  def test_not_when_the_rule_shows_nothing(self):
    self.rule.dash_show = 0
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends()])

  def test_not_without_a_frame_of_the_cars(self):
    for frame in (b"", sm_frame(25)[:7]):
      self.rule.sm_frame = frame
      self.assertEqual([], [m for _ in range(10) for m in self._dash_sends()], frame.hex())

  def test_not_when_openpilot_is_off(self):
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends(enabled=False, long_active=False)])
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends(enabled=False, long_active=True)])

  def test_the_accelerator_does_not_stop_it(self):
    # longActive drops with the accelerator down; the cruise and openpilot stay engaged, and so does the number
    self.assertEqual(1, len([m for _ in range(5) for m in self._dash_sends(long_active=False)]))

  def test_not_with_the_brake_down(self):
    # the panda ends controls on the brake press itself; CC still says engaged for a few frames, the car's frame here
    # holds the send back (test_toyota_low_set_speed_lockstep: no refusal at a brake)
    self.CI.CS.out.brakePressed = True
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends()])
    self.CI.CS.out.brakePressed = False
    self.assertEqual(1, len([m for _ in range(5) for m in self._dash_sends()]))

  def test_not_without_the_dash_switch(self):
    CI = build_interface(ON)
    CI.update([])
    CI.CS.low_set_speed.sm_frame = sm_frame(25)
    CI.CS.low_set_speed.dash_show = 14
    CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends(CI)])

  def test_not_with_the_feature_off(self):
    CI = build_interface({})
    CI.update([])
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends(CI)])

  def test_the_dash_bit_without_the_feature_sends_nothing(self):
    # never latched like this at car start; if it ever were, there is no rule to show a number and nothing goes out
    CI = build_interface({}, flags_sp=ToyotaFlagsSP.LOW_SET_SPEED_DASH)
    CI.update([])
    CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
    self.assertIsNone(CI.CS.low_set_speed)
    self.assertTrue(CI.CC.low_set_speed_dash)
    self.assertEqual([], [m for _ in range(10) for m in self._dash_sends(CI)])

  def test_no_0x361_is_ever_sent(self):
    # the r90 "-" press is gone: the car controller sends nothing on the lever's address, whatever the rule holds
    for CI in (self.CI, build_interface(ON), build_interface({})):
      CI.update([])
      CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
      self.assertEqual([], [m for _ in range(30) for m in self._apply(CI) if m[0] == lss.LEVER_ADDR])

  def test_nothing_else_changes(self):
    # the same updates with a number shown and without: every other frame is the same, byte for byte
    other = build_interface(ON_DASH)
    other.update([])
    other.CS.low_set_speed.sm_frame = sm_frame(25)
    other.CS.low_set_speed.dash_show = 0
    other.CS.out.gearShifter = structs.CarState.GearShifter.drive
    other.CS.out.cruiseState.enabled = True
    other.CS.pcm_acc_status = 8
    for n in range(120):
      CC = structs.CarControl()
      CC.enabled, CC.longActive = True, True
      _, with_dash = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
      _, without = other.apply(CC.as_reader(), self.CC_SP, self.now)
      self.now += 10_000_000
      rest = [(a, bytes(d), b) for a, d, b in with_dash if a != lss.SM_ADDR]
      self.assertEqual([(a, bytes(d), b) for a, d, b in without], rest)
      self.assertEqual(len(without) + (n % lss.DASH_SEND_EVERY == 0), len(with_dash))


if __name__ == "__main__":
  unittest.main()
