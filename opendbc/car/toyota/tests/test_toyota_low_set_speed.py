"""HL-FEAT(low-set-speed): "Cruise Below 18". The rule (opendbc/sunnypilot/car/toyota/low_set_speed.py) on the lever and
dash sequences measured on the car, the car-start latch, the real carstate from frames to CarStateSP, and the car
controller's one frame for the comma's own "-" press.

The rule tests drive it the way the carstate does: one update every 10 ms and a 0x361 frame every sixth update (the car
sends one every 64.5 ms). The car's own answers (its dash number, its cruise state) are written out in each test, because
the rule is about how it reads them.
"""
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.car_helpers import interfaces
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.values import DBC, ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.interfaces import _initialize_toyota_low_set_speed, setup_interfaces
from opendbc.sunnypilot.car.toyota import low_set_speed as lss
from opendbc.sunnypilot.car.toyota.low_set_speed import LeverPulse, LowSetSpeed, MinusPress
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_MASK
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

CAR = "TOYOTA_HIGHLANDER_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
FRAME_EVERY = 6  # updates between two 0x361 frames in these tests
ON = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedMinusPress": False}
ON_PRESS = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedMinusPress": True}


def true_ms(dash_mph: float) -> float:
  """The true speed (m/s) at which the dash numbers the speed as dash_mph."""
  return lss.dash_to_true_kph(dash_mph) * CV.KPH_TO_MS


def lever_frame(main=True, active=True, minus=False, plus=False, tail=(0x2A, 0x00, 0x00, 0x56, 28, 27, 0x64)) -> bytes:
  """A 0x361 frame as the car sends it: byte0 bit7 always set, bit2 main, bit1 active, bit4 "-", bit5 "+"."""
  return bytes((0x80 | (0x04 if main else 0) | (0x02 if active else 0) | (0x10 if minus else 0) | (0x20 if plus else 0), *tail))


class Rig:
  """One LowSetSpeed and the car around it. Not a test case: the tests hold one each."""

  def __init__(self, floor=5, minus_press=False, active=True, dash=18):
    self.rule = LowSetSpeed(floor, minus_press)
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
    self.t = 0
    self.sends = 0        # updates in which the rule asked the car controller to send
    self.samples(10)

  def step(self, n=1) -> None:
    for _ in range(n):
      packets = []
      if self.frames and self.t % FRAME_EVERY == 0:
        packets = [(self.t, [(lss.LEVER_ADDR, lever_frame(self.main, self.active, self.minus, self.plus), lss.LEVER_BUS)])]
      self.rule.feed_frames(packets)
      self.rule.update(self.main, self.active, self.state, self.dash, self.v_ego, self.standstill, self.gas)
      self.sends += int(self.rule.send_minus)
      self.t += 1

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
    self.assertEqual(2 ** 18, ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS.value)
    self.assertEqual(0x40, ToyotaSafetyFlagsSP.LEVER_MINUS)
    self.assertEqual(0, ToyotaSafetyFlagsSP.LEVER_MINUS & TORQUE_CAP_MASK)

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
      self.assertEqual(floor, lss.floor_from_flags(code | ToyotaFlagsSP.LOW_SET_SPEED.value | ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS.value))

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

  def test_minus_frame(self):
    car = lever_frame()
    self.assertEqual(0x86, car[0])
    sent = lss.minus_frame(car)
    self.assertEqual(0x96, sent[0])
    self.assertEqual(car[1:], sent[1:])
    self.assertEqual(lever_frame(minus=True), sent)  # exactly what the car sends for "-" with the cruise active

  def test_minus_frame_only_for_the_plain_active_frame(self):
    self.assertIsNone(lss.minus_frame(lever_frame(active=False)))              # 0x84 main on, cruise off: SET would engage
    self.assertIsNone(lss.minus_frame(lever_frame(main=False, active=False)))  # 0x80
    self.assertIsNone(lss.minus_frame(lever_frame(minus=True)))                # 0x96 the driver's own "-"
    self.assertIsNone(lss.minus_frame(lever_frame(plus=True)))                 # 0xa6
    for byte0 in (0x8E, 0x87, 0x06, 0xC6, 0x82, 0x00, 0xFF):                   # bit3, reverse, bit7 clear, bit6, main off
      self.assertIsNone(lss.minus_frame(bytes((byte0,)) + lever_frame()[1:]), hex(byte0))
    self.assertIsNone(lss.minus_frame(lever_frame()[:7]))
    self.assertIsNone(lss.minus_frame(lever_frame() + b"\x00"))
    self.assertIsNone(lss.minus_frame(b""))

  def test_every_byte0_but_one_is_refused(self):
    allowed = [byte0 for byte0 in range(256) if lss.minus_frame(bytes((byte0,)) + bytes(7)) is not None]
    self.assertEqual([0x86], allowed)

  def test_timing_constants(self):
    # in the logs a single click is 7 or 8 samples: it must stay one step, and one clear sample ends a pulse
    self.assertGreater(lss.REPEAT_START_SAMPLES, 8)
    self.assertEqual((2, 1, 10, 4), (lss.PRESS_SAMPLES, lss.RELEASE_SAMPLES, lss.REPEAT_START_SAMPLES, lss.REPEAT_EVERY_SAMPLES))
    # the comma's own press is a click: shorter than the car's hold threshold (0.55 s), judged within 1.5 s
    self.assertLess(lss.MINUS_PRESS_FRAMES, 55)
    self.assertGreater(lss.MINUS_PRESS_WATCH_FRAMES, lss.MINUS_PRESS_FRAMES + 100)
    self.assertEqual(2, lss.MINUS_PRESS_SEND_AGE)  # three sends per frame of the car: the panda allows no more
    # a lever sample may follow what its press caused: by two updates in the logs, and by a lost 0x361 frame more
    self.assertEqual(15, lss.LEVER_LATE_FRAMES)
    self.assertLess(lss.LEVER_LATE_FRAMES, lss.ENGAGE_SETTLE_FRAMES)  # the wait after an engage ends before the car's number counts

  def test_the_timing_constants_the_tests_only_name(self):
    # the other tests use these by name, so a changed number moves the test with it: each is held to its value here. In
    # carstate updates (10 ms): the car's number may still settle for 0.2 s after an engage, and the lever reads as let
    # go after 0.3 s without a 0x361 frame (the car's longest gap is 0.14 s)
    self.assertEqual(20, lss.ENGAGE_SETTLE_FRAMES)
    self.assertEqual(30, lss.LEVER_TIMEOUT_FRAMES)
    # the comma's own press: 0.3 s after the driver's "+", given up after 2 s of a "+" that does not end, a 0.3 s press,
    # judged 1.5 s from its start, and a driver's "-" ignored until 0.3 s after it
    self.assertEqual((30, 200, 30, 150, 30), (lss.MINUS_PRESS_SETTLE_FRAMES, lss.MINUS_PRESS_WAIT_FRAMES, lss.MINUS_PRESS_FRAMES,
                                              lss.MINUS_PRESS_WATCH_FRAMES, lss.MINUS_PRESS_BLANK_FRAMES))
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
    self.assertEqual(lever_frame(), rule.frame)

  def test_only_bits_4_and_5_are_the_lever(self):
    # byte0 of the car's frame with no lever: reverse (bit0), the car's cancel transition (bit3), bit6, cruise main off
    for byte0 in (0x87, 0x8E, 0xC6, 0x80):
      self.rule.feed_frames([(0, [(lss.LEVER_ADDR, bytes((byte0,)) + lever_frame()[1:], lss.LEVER_BUS)])])
      self.rule.update(True, True, 8, 18, true_ms(25), False, False)
      self.assertEqual((False, False), (self.rule.minus, self.rule.plus), hex(byte0))
    self.assertEqual(0, self.rule.target)

  def test_a_minus_report_running_on_after_plus_handed_back_does_not_enter_again(self):
    # "-" at 18 holds 17. "+" inside its stretched report (the car shows both bits) takes the car to 19 and hands back.
    # The "-" bit running on to its tenth sample is no second click: the car's number is not on 18 any more
    self.rig.minus = True
    self.rig.samples(6)
    self.assertEqual(17, self.rule.target)
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(1)
    self.assertEqual(0, self.rule.target)
    self.rig.samples(4)
    self.rig.minus = self.rig.plus = False
    self.rig.samples(3)
    self.assertEqual((0, False), (self.rule.target, self.rule.active))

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
    self.assertEqual((17, False, idle), (self.rule.target, self.rule.minus, self.rule.frame))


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

  def test_the_cars_number_rising_after_set_was_let_go_hands_back(self):
    self.rig.v_ego = true_ms(12)
    self.rig.engage("minus", dash=19)
    self.assertEqual(12, self.rule.target)
    self.rig.samples(5)
    self.rig.dash = 24  # a new set speed from somewhere else, no lever
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(12, self.rule.target)  # a "+" may still be on its way
    self.rig.step(1)
    self.assertEqual(0, self.rule.target)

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

  def test_the_cars_number_rising_one_clear_sample_after_set_hands_back(self):
    # one clear sample ends the SET press: a new number of the car's after it, with no lever, is the car's own speed
    # (the rule's own line: every logged change of the car's number came with its lever down)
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
    self.assertEqual(0, self.rule.target)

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

  def test_plus_up_to_18_hands_back_to_the_car(self):
    for dash in (19, 20, 21):
      self.rig.pulse("plus", dash=dash)
    self.assertEqual(17, self.rule.target)
    self.rig.pulse("plus", dash=22)
    self.assertEqual((0, 0, False, 0.), (self.rule.target, self.rule.stored, self.rule.active, self.rule.low_speed))
    self.rig.pulse("plus", dash=23)
    self.assertEqual(0, self.rule.target)

  def test_a_held_plus_jumps_with_the_car(self):
    self.rig.plus = True
    self.rig.samples(2)
    self.rig.dash = 20  # the car's hold: up to the next multiple of five
    self.rig.samples(2)
    self.assertEqual(16, self.rule.target)
    self.rig.samples(9)
    self.rig.dash = 25
    self.rig.samples(2)
    self.assertEqual(0, self.rule.target)

  def test_the_cars_number_rising_without_plus_hands_back(self):
    self.rig.dash = 31  # a new set speed from somewhere else, no lever
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)  # a "+" may still be on its way
    self.rig.step(1)
    self.assertEqual((0, 0, False), (self.rule.target, self.rule.stored, self.rule.active))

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

  def test_the_cars_number_later_than_that_after_plus_hands_back(self):
    self.rig.before_frame(0)
    self.rig.plus = True
    self.rig.step(6 * FRAME_EVERY + 1)  # seven samples
    self.rig.plus = False
    self.rig.step(lss.LEVER_LATE_FRAMES)  # one update more than a "+" explains
    self.rig.dash = 19
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual(0, self.rule.target)

  def test_the_cars_number_rising_after_plus_was_let_go_hands_back(self):
    self.rig.pulse("plus")  # nothing moved under it, and it is over
    self.rig.dash = 19
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual(0, self.rule.target)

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
    for late, target in ((lss.LEVER_LATE_FRAMES, 15), (lss.LEVER_LATE_FRAMES + 1, 0)):
      rig = rig_holding_14()
      rig.before_frame(late)
      rig.dash = 19
      rig.step(late)
      rig.pulse("plus")
      self.assertEqual(target, rig.rule.target, late)

  def test_the_wait_for_plus_does_not_start_over(self):
    self.rig.dash = 19
    self.rig.step(10)
    self.rig.dash = 20  # up again, still no "+"
    self.rig.step(lss.LEVER_LATE_FRAMES - 10)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual(0, self.rule.target)

  def test_every_step_ahead_of_the_plus_counts(self):
    self.rig.before_frame(2)
    self.rig.dash = 19
    self.rig.step(1)
    self.rig.dash = 20
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(16, self.rule.target)

  def test_a_step_ahead_of_plus_up_to_18_hands_back_to_the_car(self):
    rig = Rig()
    rig.pulse("minus")
    self.assertEqual(17, rig.rule.target)
    rig.before_frame(1)
    rig.dash = 19
    rig.step(1)
    rig.pulse("plus")
    self.assertEqual((0, 0, False), (rig.rule.target, rig.rule.stored, rig.rule.active))

  def test_a_rise_that_was_handed_back_is_forgotten(self):
    self.rig.dash = 19  # no "+": handed back
    self.rig.step(lss.LEVER_LATE_FRAMES + 1)
    self.assertEqual(0, self.rule.target)
    self.rig.samples(5)
    self.rig.pulse("minus", dash=18)
    for _ in range(3):
      self.rig.pulse("minus")
    self.assertEqual(15, self.rule.target)
    self.rig.before_frame(1)
    self.rig.dash = 19  # and the next early number is one step, not two
    self.rig.step(1)
    self.rig.pulse("plus")
    self.assertEqual(16, self.rule.target)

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
    self.assertEqual(0, self.rule.target)  # a higher number with no "+": the car's own speed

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
    self.rig.dash = 130  # a reading (131 is none): a higher number with no "+" is the car's own speed
    self.rig.step(lss.LEVER_LATE_FRAMES)
    self.assertEqual(14, self.rule.target)
    self.rig.step(1)
    self.assertEqual(0, self.rule.target)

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


class TestLowSetSpeedMinusPress(unittest.TestCase):
  """The comma's own "-" press after a "+": 14 held under the car's 18, the experiment switched on."""

  def setUp(self):
    self.rig = Rig(minus_press=True)
    self.rule = self.rig.rule
    for _ in range(4):
      self.rig.pulse("minus")
    self.assertEqual(14, self.rule.target)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)

  def _plus(self, dash=19) -> None:
    """One "+" click the car took, up to the lever's release."""
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = dash
    self.rig.samples(6)
    self.rig.plus = False

  def _until(self, state, limit=400) -> int:
    for n in range(limit):
      if self.rule.minus_state == state:
        return n
      self.rig.step(1)
    self.fail(f"never reached state {state}, at {self.rule.minus_state}")

  def test_states(self):
    self.assertEqual((0, 1, 2, 3, 4, 5), (MinusPress.IDLE, MinusPress.WAITING, MinusPress.PRESSING, MinusPress.WATCHING,
                                          MinusPress.WORKED, MinusPress.NO_EFFECT))

  def test_off_without_the_switch(self):
    rig = Rig()
    for _ in range(4):
      rig.pulse("minus")
    rig.pulse("plus", dash=19)
    rig.step(400)
    self.assertEqual((15, MinusPress.IDLE, 0), (rig.rule.target, rig.rule.minus_state, rig.sends))

  def test_a_plus_starts_a_try(self):
    self._plus()
    self.assertEqual((15, MinusPress.WAITING, 0), (self.rule.target, self.rule.minus_state, self.rig.sends))

  def test_a_plus_seen_after_the_cars_number_still_starts_a_try(self):
    self.rig.before_frame(1)
    self.rig.dash = 19
    self.rig.step(1)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.rig.plus = True
    self.rig.samples(7)
    self.rig.plus = False
    self.assertEqual((15, MinusPress.WAITING, 0), (self.rule.target, self.rule.minus_state, self.rig.sends))
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertGreater(self.rig.sends, 0)

  def test_a_plus_let_go_just_before_the_cars_number_still_starts_a_try(self):
    self.rig.before_frame(0)
    self.rig.plus = True
    self.rig.step(6 * FRAME_EVERY + 1)  # seven samples
    self.rig.plus = False
    self.rig.step(FRAME_EVERY)  # the clear sample is in
    self.assertEqual((14, MinusPress.IDLE), (self.rule.target, self.rule.minus_state))
    self.rig.dash = 19
    self.rig.step(1)
    self.assertEqual((15, MinusPress.WAITING, 0), (self.rule.target, self.rule.minus_state, self.rig.sends))
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertGreater(self.rig.sends, 0)

  def test_it_waits_for_the_plus_to_end(self):
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(20)  # "+" held on, the number does not move again
    self.assertEqual(MinusPress.WAITING, self.rule.minus_state)
    self.assertEqual(0, self.rig.sends)

  def test_it_gives_up_waiting(self):
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.step(lss.MINUS_PRESS_WAIT_FRAMES + 10)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertEqual(0, self.rig.sends)

  def test_the_press_starts_after_the_settle_time(self):
    self._plus()
    waited = self._until(MinusPress.PRESSING)
    self.assertTrue(lss.MINUS_PRESS_SETTLE_FRAMES - FRAME_EVERY <= waited <= lss.MINUS_PRESS_SETTLE_FRAMES + FRAME_EVERY, waited)
    self.assertEqual(0, self.rig.sends)

  def test_three_sends_for_each_frame_of_the_car(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    asked = []
    for _ in range(lss.MINUS_PRESS_FRAMES):
      self.rig.step(1)
      asked.append((self.rule.frame_age, self.rule.send_minus))
    self.assertTrue(all(send == (age <= 2) for age, send in asked), asked)
    self.assertEqual(lss.MINUS_PRESS_FRAMES // FRAME_EVERY * 3, self.rig.sends)

  def test_the_frame_to_send_is_the_cars_latest_with_minus(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertEqual(lever_frame(), self.rule.frame)
    self.assertEqual(lever_frame(minus=True), self.rule.minus_frame)

  def test_no_effect_ends_it_for_the_drive(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(lss.MINUS_PRESS_FRAMES + 1)
    self.assertEqual(MinusPress.WATCHING, self.rule.minus_state)
    sends = self.rig.sends
    self.rig.step(lss.MINUS_PRESS_WATCH_FRAMES)
    self.assertEqual(MinusPress.NO_EFFECT, self.rule.minus_state)
    self.assertEqual(sends, self.rig.sends)  # nothing sent while watching
    self.assertEqual(15, self.rule.target)
    self.rig.pulse("plus", dash=20)
    self.rig.step(400)
    self.assertEqual((16, MinusPress.NO_EFFECT, sends), (self.rule.target, self.rule.minus_state, self.rig.sends))

  def test_no_effect_survives_the_cruise_going_off(self):
    self._plus()
    self._until(MinusPress.NO_EFFECT)
    self.rig.brake()
    self.rig.engage("plus")
    self.assertEqual(15, self.rule.target)
    self.rig.pulse("plus", dash=20)
    self.rig.step(300)
    self.assertEqual(MinusPress.NO_EFFECT, self.rule.minus_state)

  def test_it_worked_when_the_number_comes_back(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(12)
    self.rig.dash = 18  # the car took the comma's "-"
    self.rig.step(2)
    self.assertEqual(MinusPress.WORKED, self.rule.minus_state)
    self.assertFalse(self.rule.send_minus)
    self.rig.step(200)
    self.assertEqual((15, MinusPress.WORKED), (self.rule.target, self.rule.minus_state))  # the low speed did not step down

  def test_it_worked_while_watching(self):
    self._plus()
    self._until(MinusPress.WATCHING)
    self.rig.step(40)
    self.rig.dash = 18
    self.rig.step(2)
    self.assertEqual((15, MinusPress.WORKED), (self.rule.target, self.rule.minus_state))

  def test_after_it_worked_the_next_plus_tries_again(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.dash = 18
    self._until(MinusPress.WORKED)
    self.rig.samples(10)
    sends = self.rig.sends
    self._plus()
    self.assertEqual((16, MinusPress.WAITING), (self.rule.target, self.rule.minus_state))
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertGreater(self.rig.sends, sends)

  def test_the_accelerator_drops_the_try_without_a_verdict(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.gas = True
    self.rig.step(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertFalse(self.rule.send_minus)
    self.rig.gas = False
    self.rig.samples(10)
    self._plus(dash=20)
    self.assertEqual(MinusPress.WAITING, self.rule.minus_state)

  def test_the_cruise_going_off_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.active = False
    self.rig.step(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertFalse(self.rule.send_minus)

  def test_standing_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.standstill = True
    self.rig.step(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)

  def test_the_standstill_hold_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.state = 7
    self.rig.step(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)

  def test_the_way_out_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.state = 0  # a cancel under way, CRUISE_ACTIVE still set
    self.rig.step(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertFalse(self.rule.send_minus)

  def test_a_second_plus_while_waiting_drops_the_try(self):
    self._plus()
    self.rig.samples(2)
    self.assertEqual(MinusPress.WAITING, self.rule.minus_state)
    self._plus(dash=20)
    self.assertEqual((16, MinusPress.IDLE), (self.rule.target, self.rule.minus_state))
    self.rig.step(300)
    self.assertEqual(0, self.rig.sends)

  def test_the_drivers_plus_during_the_press_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(5)
    self.rig.plus = True
    self.rig.samples(2)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertFalse(self.rule.send_minus)

  def test_the_drivers_minus_while_waiting_drops_the_try(self):
    self._plus()
    self.rig.samples(1)
    self.rig.pulse("minus", dash=18)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.assertEqual(14, self.rule.target)  # their own click counted, once
    self.rig.step(300)
    self.assertEqual(0, self.rig.sends)

  def test_the_drivers_minus_during_the_press_is_no_verdict_and_no_step(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.rig.minus = True
    self.rig.samples(1)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.rig.dash = 18  # the car took their click: not the comma's doing, so no "it worked"
    self.rig.samples(6)
    self.rig.minus = False
    self.rig.samples(10)
    self.assertEqual((15, MinusPress.IDLE), (self.rule.target, self.rule.minus_state))

  def test_a_minus_right_after_the_press_never_steps(self):
    self._plus()
    self._until(MinusPress.WATCHING)
    self.rig.dash = 18
    self._until(MinusPress.WORKED)
    self.rig.minus = True  # within the blank time after the try
    self.rig.samples(7)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(15, self.rule.target)
    self.rig.samples(10)
    self.rig.pulse("minus")  # later clicks count again
    self.assertEqual(14, self.rule.target)

  def test_a_set_right_after_the_press_is_ignored(self):
    self._plus()
    self._until(MinusPress.WATCHING)
    self.rig.dash = 18
    self._until(MinusPress.WORKED)
    self.rig.gas = True
    self.rig.v_ego = true_ms(19.4)
    self.rig.minus = True  # within the blank time after the try
    self.rig.samples(4)
    self.rig.minus = False
    self.rig.samples(3)
    self.assertEqual(15, self.rule.target)

  def test_the_drivers_minus_while_watching_is_no_verdict_and_no_step(self):
    self._plus()
    self._until(MinusPress.WATCHING)
    self.rig.step(40)
    self.rig.minus = True
    self.rig.samples(1)
    self.assertEqual(MinusPress.IDLE, self.rule.minus_state)
    self.rig.dash = 18  # the car took their click: the comma cannot tell it from its own press, so it steps nothing
    self.rig.samples(6)
    self.rig.minus = False
    self.rig.samples(10)
    self.assertEqual((15, MinusPress.IDLE), (self.rule.target, self.rule.minus_state))
    self.rig.pulse("minus")  # later clicks count again
    self.assertEqual(14, self.rule.target)

  def test_the_low_speed_handed_back_during_the_press_drops_the_try(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertGreater(self.rig.sends, 0)
    self.rig.dash = 25  # the car took a new set speed some other way
    self.rig.step(lss.LEVER_LATE_FRAMES + 1)
    self.assertEqual((0, False, MinusPress.IDLE), (self.rule.target, self.rule.active, self.rule.minus_state))
    sends = self.rig.sends
    self.rig.step(300)
    self.assertEqual((sends, MinusPress.IDLE), (self.rig.sends, self.rule.minus_state))

  def test_a_jump_of_the_cars_number_does_not_start_a_try(self):
    self.rig.plus = True
    self.rig.samples(9)
    self.rig.dash = 20  # a held "+": 18 -> 20
    self.rig.samples(2)
    self.rig.plus = False
    self.rig.step(300)
    self.assertEqual((16, MinusPress.IDLE, 0), (self.rule.target, self.rule.minus_state, self.rig.sends))

  def test_plus_reaching_18_does_not_start_a_try(self):
    rig = Rig(minus_press=True)
    rig.pulse("minus")
    self.assertEqual(17, rig.rule.target)
    rig.pulse("plus", dash=19)
    self.assertEqual((0, MinusPress.IDLE), (rig.rule.target, rig.rule.minus_state))
    rig.step(300)
    self.assertEqual(0, rig.sends)

  def test_no_send_unless_the_cars_frame_is_the_plain_active_one(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rule.feed_frames([(0, [(lss.LEVER_ADDR, bytes((0x8E,)) + lever_frame()[1:], 0)])])
    self.rule.update(True, True, 8, 19, true_ms(25), False, False)
    self.assertEqual(MinusPress.PRESSING, self.rule.minus_state)
    self.assertIsNone(self.rule.minus_frame)
    self.assertFalse(self.rule.send_minus)

  def test_no_send_once_the_cars_frames_stop(self):
    self._plus()
    self._until(MinusPress.PRESSING)
    self.rig.frames = False
    self.rig.step(FRAME_EVERY)
    sends = self.rig.sends
    self.rig.step(20)
    self.assertEqual(sends, self.rig.sends)

  def test_never_a_send_outside_the_press(self):
    self._plus()
    self._until(MinusPress.NO_EFFECT)
    self.assertEqual(lss.MINUS_PRESS_FRAMES // FRAME_EVERY * 3, self.rig.sends)

  def test_each_try_has_its_own_clock(self):
    # the first try worked late (the number back 1.3 s into it). The next "+", held for 0.8 s, is waited out and pressed
    # for like the first: the time of the try before does not count against it
    self._plus()
    self._until(MinusPress.WATCHING)
    self.rig.step(100)
    self.rig.dash = 18
    self._until(MinusPress.WORKED)
    self.rig.samples(10)
    sends = self.rig.sends
    self.rig.plus = True
    self.rig.samples(1)
    self.rig.dash = 19
    self.rig.samples(12)
    self.rig.plus = False
    self._until(MinusPress.PRESSING)
    self.rig.step(FRAME_EVERY)
    self.assertGreater(self.rig.sends, sends)

  def test_a_drivers_minus_as_the_commas_press_begins_does_not_step_inside_the_blank(self):
    # the car's frames come every 6 or 7 updates, so the driver's own "-" can show first in the very update after the
    # comma's press began. The try is dropped, and for the 0.3 s after it the low speed does not move
    self._plus()
    self._until(MinusPress.PRESSING)
    self.assertEqual(15, self.rule.target)
    self.rig.frames = False  # the car's frames by hand from here, off the Rig's own beat
    for n in range(lss.MINUS_PRESS_BLANK_FRAMES):
      if n % FRAME_EVERY == 0:
        if n:
          self.rig.dash = 18  # the car takes the driver's "-"
        self.rule.feed_frames([(0, [(lss.LEVER_ADDR, lever_frame(minus=True), lss.LEVER_BUS)])])
      self.rig.step(1)
      self.assertEqual((15, MinusPress.IDLE), (self.rule.target, self.rule.minus_state), n)
    self.assertEqual(0, self.rig.sends)


class TestLowSetSpeedCarStart(unittest.TestCase):
  def _latched(self, params, car=CAR, hybrid=True):
    CI = build_interface(params, car, hybrid)
    flags = CI.CP_SP.flags
    return (bool(flags & ToyotaFlagsSP.LOW_SET_SPEED), bool(flags & ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS),
            (flags & lss.FLOOR_FLAGS_MASK) >> lss.FLOOR_FLAGS_SHIFT, CI.CP_SP.safetyParam & ToyotaSafetyFlagsSP.LEVER_MINUS)

  def test_off_by_default(self):
    CI = build_interface({})
    self.assertEqual((0, 0), (CI.CP_SP.flags & (ToyotaFlagsSP.LOW_SET_SPEED | ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS | lss.FLOOR_FLAGS_MASK),
                              CI.CP_SP.safetyParam))
    self.assertIsNone(CI.CS.low_set_speed)
    self.assertFalse(CI.CC.low_set_speed_minus)

  def test_off_when_switched_off(self):
    self.assertEqual((False, False, 0, 0), self._latched({"ToyotaLowSetSpeed": False, "ToyotaLowSetSpeedFloor": 9, "ToyotaLowSetSpeedMinusPress": True}))

  def test_on(self):
    self.assertEqual((True, False, 0, 0), self._latched(ON))
    CI = build_interface(ON)
    self.assertIsNotNone(CI.CS.low_set_speed)
    self.assertEqual((5, False), (CI.CS.low_set_speed.floor, CI.CS.low_set_speed.minus_press_enabled))
    self.assertFalse(CI.CC.low_set_speed_minus)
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
                                                           "ToyotaLowSetSpeedMinusPress": None}))
    self.assertEqual((True, False, 0, 0), self._latched({**ON, "ToyotaLowSetSpeedMinusPress": None}))
    for value in (float("inf"), float("-inf"), float("nan")):
      self.assertEqual((False, False, 0, 0), self._latched({**ON_PRESS, "ToyotaLowSetSpeed": value}), value)
      self.assertEqual((True, False, 0, 0), self._latched({**ON_PRESS, "ToyotaLowSetSpeedMinusPress": value}), value)
      self.assertEqual(5, build_interface({**ON, "ToyotaLowSetSpeedFloor": value}).CS.low_set_speed.floor, value)

  def test_stored_as_text(self):
    self.assertEqual((True, True, 7, 0x40), self._latched({"ToyotaLowSetSpeed": "1", "ToyotaLowSetSpeedFloor": "12",
                                                           "ToyotaLowSetSpeedMinusPress": "1"}))

  def test_the_minus_press(self):
    self.assertEqual((True, True, 0, 0x40), self._latched(ON_PRESS))
    CI = build_interface(ON_PRESS)
    self.assertTrue(CI.CS.low_set_speed.minus_press_enabled)
    self.assertTrue(CI.CC.low_set_speed_minus)
    self.assertEqual(0x40, CI.CP_SP.safetyParam)

  def test_the_minus_press_alone_is_nothing(self):
    self.assertEqual((False, False, 0, 0), self._latched({"ToyotaLowSetSpeed": False, "ToyotaLowSetSpeedMinusPress": True}))

  def test_not_with_stock_longitudinal(self):
    self.assertEqual((False, False, 0, 0), self._latched({**ON_PRESS, "ToyotaEnforceStockLongitudinal": True}))

  def test_not_on_a_car_that_is_not_a_hybrid(self):
    self.assertEqual((False, False, 0, 0), self._latched(ON_PRESS, hybrid=False))

  def test_not_before_tss2(self):
    self.assertEqual((False, False, 0, 0), self._latched(ON_PRESS, car="TOYOTA_COROLLA"))
    CI = build_interface()  # and the condition on its own
    CP_SP = structs.CarParamsSP()
    CI.CP.flags &= ~ToyotaFlags.TSS2.value
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_PRESS)
    self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_a_switch_is_on_only_as_1(self):
    self.assertEqual((False, False, 0, 0), self._latched({**ON_PRESS, "ToyotaLowSetSpeed": 2}))
    self.assertEqual((True, False, 0, 0), self._latched({**ON_PRESS, "ToyotaLowSetSpeedMinusPress": 2}))

  def test_only_on_the_car_it_was_measured_on(self):
    self.assertEqual("TOYOTA_HIGHLANDER_TSS2", lss.MEASURED_CAR)
    for car in ("TOYOTA_RAV4_TSS2", "TOYOTA_RAV4_TSS2_2022", "TOYOTA_CAMRY_TSS2", "LEXUS_RX_TSS2", "TOYOTA_HIGHLANDER"):
      self.assertEqual((False, False, 0, 0), self._latched(ON_PRESS, car=car), car)
      CI = build_interface(ON_PRESS, car)
      self.assertIsNone(CI.CS.low_set_speed, car)
      self.assertFalse(CI.CC.low_set_speed_minus, car)

  def test_not_with_secoc_or_the_gas_interceptor(self):
    CI = build_interface()
    for change in ("secoc", "interceptor"):
      CP_SP = structs.CarParamsSP()
      flags = CI.CP.flags
      if change == "secoc":
        CI.CP.flags |= ToyotaFlags.SECOC.value
      else:
        CP_SP.enableGasInterceptor = True
      _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_PRESS)
      CI.CP.flags = flags
      self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam), change)

  def test_not_without_the_cars_own_cruise(self):
    CI = build_interface()
    CP_SP = structs.CarParamsSP()
    CI.CP.pcmCruise = False
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_PRESS)
    self.assertEqual((0, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_the_minus_press_needs_the_plain_rx_set(self):
    # the panda keeps the car's 0x361 frame only with its plain torque RX set: not LTA, not alt brake, not a DSU-less car
    CI = build_interface()
    base = CI.CP.safetyConfigs[0].safetyParam
    for flag in (ToyotaSafetyFlags.LTA, ToyotaSafetyFlags.ALT_BRAKE):
      CP_SP = structs.CarParamsSP()
      CI.CP.safetyConfigs[0].safetyParam = base | flag.value
      _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_PRESS)
      self.assertEqual((ToyotaFlagsSP.LOW_SET_SPEED.value, 0), (CP_SP.flags, CP_SP.safetyParam), flag)
    CI.CP.safetyConfigs[0].safetyParam = base
    CP_SP = structs.CarParamsSP()
    CI.CP.flags |= ToyotaFlags.UNSUPPORTED_DSU.value
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, ON_PRESS)
    self.assertEqual((ToyotaFlagsSP.LOW_SET_SPEED.value, 0), (CP_SP.flags, CP_SP.safetyParam))

  def test_nothing_else_is_touched(self):
    plain, on = build_interface({}), build_interface(ON_PRESS)
    ours = ToyotaFlagsSP.LOW_SET_SPEED | ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS | lss.FLOOR_FLAGS_MASK
    self.assertEqual(plain.CP_SP.flags, on.CP_SP.flags & ~ours)
    self.assertEqual(plain.CP_SP.safetyParam, on.CP_SP.safetyParam & ~ToyotaSafetyFlagsSP.LEVER_MINUS)
    self.assertEqual(plain.CP.safetyConfigs[0].safetyParam, on.CP.safetyConfigs[0].safetyParam)
    self.assertEqual(plain.CP.flags, on.CP.flags)

  def test_what_other_features_latched_is_kept(self):
    # the brake-hold bits and the steering torque cap code are latched before this one, in the same two fields
    CI = build_interface()
    CP_SP = structs.CarParamsSP()
    flags = ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD.value | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value
    safety = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES | TORQUE_CAP_MASK
    CP_SP.flags, CP_SP.safetyParam = flags, safety
    _initialize_toyota_low_set_speed(CI.CP, CP_SP, {**ON_PRESS, "ToyotaLowSetSpeedFloor": 9})
    ours = ToyotaFlagsSP.LOW_SET_SPEED.value | ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS.value | lss.flags_floor_code(9)
    self.assertEqual(flags | ours, CP_SP.flags)
    self.assertEqual(safety | ToyotaSafetyFlagsSP.LEVER_MINUS, CP_SP.safetyParam)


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
                                                 cs_sp.cruiseLowSpeedCluster, cs_sp.cruiseLowMinusPress))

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

  def test_the_press_state_is_published(self):
    self.CI = build_interface(ON_PRESS)
    self.CI.update([])
    self._run(60)
    self._click(minus=True)
    self._click(minus=True)
    self._run(FRAME_EVERY, plus=True)
    self.dash = 19
    _, cs_sp = self._run(6 * FRAME_EVERY, plus=True)
    self.assertAlmostEqual(17 * CV.MPH_TO_MS, cs_sp.cruiseLowSpeedCluster, places=5)
    self.assertEqual(MinusPress.WAITING, cs_sp.cruiseLowMinusPress)
    _, cs_sp = self._run(lss.MINUS_PRESS_SETTLE_FRAMES + FRAME_EVERY)
    self.assertEqual(MinusPress.PRESSING, cs_sp.cruiseLowMinusPress)

  def test_feature_off_reads_nothing(self):
    CI = build_interface({})
    CI.update([])
    for n in range(60):
      _, cs_sp = CI.update([(n * 10_000_000, [CanData(lss.LEVER_ADDR, lever_frame(minus=True), 0)])])
    self.assertEqual((False, False, 0., 0., 0), (cs_sp.cruiseLeverMinus, cs_sp.cruiseLeverPlus, cs_sp.cruiseLowSpeed,
                                                 cs_sp.cruiseLowSpeedCluster, cs_sp.cruiseLowMinusPress))

  def test_other_flags_alone_do_not_start_the_rule(self):
    # the brake-hold switches on, and even the experiment bit and a floor code, with Cruise Below 18 itself off
    flags = (ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES | ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS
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
    self.assertEqual(lever_frame(), self.CI.CS.low_set_speed.frame)


class TestLowSetSpeedCarController(unittest.TestCase):
  """The comma's own "-" press: one frame, only while the rule asks and openpilot holds the speed with the brake up."""

  def setUp(self):
    self.CI = build_interface(ON_PRESS)
    self.CI.update([])
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.rule = self.CI.CS.low_set_speed
    self.rule.frame = lever_frame()
    self.rule.send_minus = True
    out = self.CI.CS.out
    out.gearShifter = structs.CarState.GearShifter.drive
    out.cruiseState.enabled = True
    self.CI.CS.pcm_acc_status = 8

  def _lever_sends(self, CI=None, enabled=True, long_active=True):
    CI = CI or self.CI
    CC = structs.CarControl()
    CC.enabled, CC.longActive = enabled, long_active
    _, msgs = CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += 10_000_000
    return [(addr, bytes(dat), bus) for addr, dat, bus in msgs if addr == lss.LEVER_ADDR]

  def test_sends_the_cars_frame_with_minus(self):
    self.assertEqual([(0x361, lever_frame(minus=True), 0)], self._lever_sends())

  def test_one_frame_per_update_while_asked(self):
    self.assertEqual(1, len(self._lever_sends()))
    self.assertEqual(1, len(self._lever_sends()))
    self.rule.send_minus = False
    self.assertEqual([], self._lever_sends())

  def test_not_when_the_rule_does_not_ask(self):
    self.rule.send_minus = False
    self.assertEqual([], self._lever_sends())

  def test_not_when_openpilot_is_off(self):
    self.assertEqual([], self._lever_sends(enabled=False, long_active=False))

  def test_not_without_longitudinal_control(self):
    self.assertEqual([], self._lever_sends(long_active=False))

  def test_not_with_the_brake_down(self):
    self.CI.CS.out.brakePressed = True
    self.assertEqual([], self._lever_sends())

  def test_not_for_a_frame_that_is_not_the_plain_active_one(self):
    for frame in (lever_frame(active=False), lever_frame(minus=True), lever_frame(plus=True), b""):
      self.rule.frame = frame
      self.assertEqual([], self._lever_sends(), frame.hex())

  def test_not_without_the_experiment_switch(self):
    CI = build_interface(ON)
    CI.update([])
    CI.CS.low_set_speed.frame = lever_frame()
    CI.CS.low_set_speed.send_minus = True
    CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
    self.assertEqual([], self._lever_sends(CI))

  def test_not_with_the_feature_off(self):
    CI = build_interface({})
    CI.update([])
    self.assertEqual([], self._lever_sends(CI))

  def test_nothing_else_changes(self):
    # the same updates with the rule asking and not asking: every other frame is the same, byte for byte
    other = build_interface(ON_PRESS)
    other.update([])
    other.CS.low_set_speed.frame = lever_frame()
    other.CS.low_set_speed.send_minus = False
    other.CS.out.gearShifter = structs.CarState.GearShifter.drive
    other.CS.out.cruiseState.enabled = True
    other.CS.pcm_acc_status = 8
    for _ in range(120):
      CC = structs.CarControl()
      CC.enabled, CC.longActive = True, True
      _, with_press = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
      _, without = other.apply(CC.as_reader(), self.CC_SP, self.now)
      self.now += 10_000_000
      rest = [(a, bytes(d), b) for a, d, b in with_press if a != lss.LEVER_ADDR]
      self.assertEqual([(a, bytes(d), b) for a, d, b in without], rest)
      self.assertEqual(len(without) + 1, len(with_press))

  def test_not_when_openpilot_is_off_whatever_longitudinal_says(self):
    self.assertEqual([], self._lever_sends(enabled=False, long_active=True))

  def test_the_experiment_bit_without_the_feature_sends_nothing(self):
    # never latched like this at car start; if it ever were, there is no rule to ask and nothing goes out
    CI = build_interface({}, flags_sp=ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS)
    CI.update([])
    CI.CS.out.gearShifter = structs.CarState.GearShifter.drive
    self.assertIsNone(CI.CS.low_set_speed)
    self.assertEqual([], self._lever_sends(CI))


if __name__ == "__main__":
  unittest.main()
