"""HL-FEAT(angle-steer): the Highlander steered by angle (ToyotaAngleSteering), car side.

1. The car-start latch (opendbc/sunnypilot/car/interfaces.py): on for the Highlander TSS2 only, off for every other car, for
   every stored value that is not 1 and with the gas interceptor; latched, the car is an angle car with the panda's LTA bit
   and this mode's bit, the torque tune is gone, the torque limit setting and the dash number are inert and the RES
   hand-back still latches.
2. The rules (opendbc/sunnypilot/car/toyota/angle_steer.py), fed plain numbers: the idle frames at the start, the wheel
   window and the 93 deg target cap, the fast wheel, the tracking window and its taper, the lateral acceleration limit with
   its speed tolerance, the mirror of the panda's torque windows (firm hand, hard hand, EPS ceiling, observe), the spring,
   the three hand rules, the watchdog on the EPS state, and values that are not numbers.
3. The car controller (opendbc/car/toyota/carcontroller.py): what goes out on STEERING_LTA and STEERING_LKA, that it shows
   the rules every control frame's torques and the EPS state, and that the switch off leaves a torque car's frames as
   they are.

Several tests carry a sentence in brackets about what the rule did before a problem these tests found was fixed (the
request lost under a hand at the firm level, the watchdog blind under a firm hand or cut off by its own learned limit,
the EPS state read on cars that have none): they are the regression tests for those fixes.
"""
import math
import random
import unittest
from collections import deque

from opendbc.can import CANDefine, CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.toyota.carcontroller import MAX_USER_TORQUE
from opendbc.car.toyota.values import CAR, DBC as DBC_BY_CAR, ToyotaFlags, ToyotaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota import angle_steer as A
from opendbc.sunnypilot.car.toyota.brake_hold import plain_torque_rx_set, res_hand_back_supported
from opendbc.sunnypilot.car.toyota.torque_cap import torque_cap_from_safety_param, torque_cap_supported
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

SteerControlType = structs.CarParams.SteerControlType
HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
DBC = "toyota_nodsu_pt_generated"
FINGERPRINT = {i: {} for i in range(7)}
GAS_INTERCEPTOR_FINGERPRINT = {**FINGERPRINT, 0: {0x201: 6}}  # the interceptor's own message on bus 0
STEERING_LKA = 0x2E4  # STEER_REQUEST = data[0] bit 0, STEER_TORQUE_CMD = data[1:3] big-endian signed
STEERING_LTA = 0x191  # STEER_REQUEST = data[0] bit 0, STEER_ANGLE_CMD = data[1:3] signed x 0.0573, REQUEST_2 = data[3] bit 1,
ANGLE_UNIT = 0.0573   # TORQUE_WIND_DOWN = data[5]
ON = {"ToyotaAngleSteering": "1"}
FEEL = {"ToyotaAngleSteering": "1", "ToyotaAngleSteeringTorqueFeel": "1"}
ACTIVE, STANDBY = A.EPS_LTA_ACTIVE, A.EPS_LTA_STANDBY
NOT_NUMBERS = (float("nan"), float("inf"), float("-inf"))
NUMBER_INPUTS = ("desired", "measured", "rate", "v", "driver", "eps")
ALL_TOYOTAS = [str(car) for car in CAR]
TOYOTAS_WITH_LTA_STATE = [name for name in ALL_TOYOTAS if "LTA_STATE" in CANDefine(DBC_BY_CAR[name][Bus.pt]).dv.get("EPS_STATUS", {})]


def build(name=HIGHLANDER, settings=None, hybrid=True, fingerprint=None):
  CarInterface = interfaces[name]
  fingerprint = FINGERPRINT if fingerprint is None else fingerprint
  CP = CarInterface.get_params(name, fingerprint, [], alpha_long=True, is_release=False, docs=False)
  if hybrid:
    CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, name, fingerprint, [], alpha_long=True, is_release_sp=False, docs=False)
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in (settings or {}).items()])
  return CarInterface, CP, CP_SP


class TestLatch(unittest.TestCase):
  def test_off_is_a_torque_car(self):
    for settings in ({}, {"ToyotaAngleSteering": "0"}, {"ToyotaAngleSteeringTorqueFeel": "1"}, {"ToyotaAngleSteering": "x"},
                     {"ToyotaAngleSteering": None}, {"ToyotaAngleSteering": "2"}, {"ToyotaAngleSteering": False}):
      with self.subTest(settings=settings):
        _, CP, CP_SP = build(settings=settings)
        self.assertEqual(SteerControlType.torque, CP.steerControlType)
        self.assertEqual("torque", CP.lateralTuning.which())
        self.assertFalse(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
        self.assertFalse(CP_SP.flags & (ToyotaFlagsSP.ANGLE_STEERING | ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
        self.assertFalse(CP_SP.safetyParam & (ToyotaSafetyFlagsSP.ANGLE_STEERING | ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
        self.assertFalse(A.angle_steer_latched(CP_SP) or A.torque_feel_latched(CP_SP) or A.angle_steer_car(CP))
        self.assertAlmostEqual(0.12, CP.steerActuatorDelay)
        self.assertAlmostEqual(0.4, CP.steerLimitTimer)

  def test_on(self):
    for settings, feel in ((ON, False), (FEEL, True), ({"ToyotaAngleSteering": True, "ToyotaAngleSteeringTorqueFeel": True}, True),
                           ({"ToyotaAngleSteering": 1, "ToyotaAngleSteeringTorqueFeel": "x"}, False)):
      with self.subTest(settings=settings):
        _, CP, CP_SP = build(settings=settings)
        self.assertEqual(SteerControlType.angle, CP.steerControlType)
        self.assertNotEqual("torque", CP.lateralTuning.which())  # sunnypilot reads a torque tune as torque control in use
        self.assertTrue(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
        self.assertFalse(CP.flags & ToyotaFlags.ANGLE_CONTROL)  # the platform flag is not ours to set
        self.assertAlmostEqual(0.18, CP.steerActuatorDelay)
        self.assertAlmostEqual(0.8, CP.steerLimitTimer)
        self.assertTrue(A.angle_steer_latched(CP_SP) and A.angle_steer_car(CP))
        self.assertEqual(feel, A.torque_feel_latched(CP_SP))
        self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.ANGLE_STEERING)
        self.assertEqual(feel, bool(CP_SP.safetyParam & ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
        self.assertEqual(feel, bool(CP_SP.flags & ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL))

  def test_gas_interceptor_stays_a_torque_car(self):
    # the panda does not run this mode's rules with the gas interceptor (toyota.h toyota_init, and
    # opendbc/safety/tests/test_toyota_angle_steer.py test_setup_flags): latched on the car side alone, the car controller
    # would send this mode's frames to a panda that judges them by comma's LTA rules and refuses them
    for settings in (ON, FEEL):
      with self.subTest(settings=settings):
        _, CP, CP_SP = build(settings=settings, fingerprint=GAS_INTERCEPTOR_FINGERPRINT)
        self.assertTrue(CP_SP.enableGasInterceptor)
        self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.GAS_INTERCEPTOR)
        self.assertEqual(SteerControlType.torque, CP.steerControlType)
        self.assertEqual("torque", CP.lateralTuning.which())
        self.assertFalse(CP.safetyConfigs[0].safetyParam & ToyotaSafetyFlags.LTA)
        self.assertFalse(CP_SP.flags & (ToyotaFlagsSP.ANGLE_STEERING | ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
        self.assertFalse(CP_SP.safetyParam & (ToyotaSafetyFlagsSP.ANGLE_STEERING | ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL))
        self.assertFalse(A.angle_steer_latched(CP_SP) or A.torque_feel_latched(CP_SP) or A.angle_steer_car(CP))
        self.assertAlmostEqual(0.12, CP.steerActuatorDelay)
        self.assertAlmostEqual(0.4, CP.steerLimitTimer)
    # the same fingerprint without the switch is the same car: the interceptor is not what keeps the torque tune
    _, base, base_sp = build(fingerprint=GAS_INTERCEPTOR_FINGERPRINT)
    _, CP, CP_SP = build(settings=FEEL, fingerprint=GAS_INTERCEPTOR_FINGERPRINT)
    self.assertEqual(base.safetyConfigs[0].safetyParam, CP.safetyConfigs[0].safetyParam)
    self.assertEqual(base_sp.safetyParam, CP_SP.safetyParam)
    self.assertEqual(base_sp.flags, CP_SP.flags)

  def test_other_cars_keep_their_control_type(self):
    for name in ("TOYOTA_RAV4_TSS2", "TOYOTA_CAMRY_TSS2", "TOYOTA_COROLLA_TSS2", "TOYOTA_PRIUS_TSS2", "TOYOTA_HIGHLANDER",
                 "TOYOTA_RAV4_TSS2_2023", "TOYOTA_SIENNA_4TH_GEN", "LEXUS_RX_TSS2"):
      with self.subTest(car=name):
        _, base, _ = build(name, hybrid=False)
        _, CP, CP_SP = build(name, FEEL, hybrid=False)
        self.assertEqual(base.steerControlType, CP.steerControlType)
        self.assertEqual(base.lateralTuning.which(), CP.lateralTuning.which())
        self.assertEqual(base.safetyConfigs[0].safetyParam, CP.safetyConfigs[0].safetyParam)
        self.assertFalse(A.angle_steer_latched(CP_SP) or A.torque_feel_latched(CP_SP) or A.angle_steer_car(CP))
        self.assertFalse(CP_SP.safetyParam & (ToyotaSafetyFlagsSP.ANGLE_STEERING | ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL))

  def test_bits_do_not_collide(self):
    sp = [ToyotaSafetyFlagsSP.UNSUPPORTED_DSU, ToyotaSafetyFlagsSP.GAS_INTERCEPTOR, ToyotaSafetyFlagsSP.ENHANCED_BSM,
          ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD, ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES, ToyotaSafetyFlagsSP.DASH_SPEED,
          ToyotaSafetyFlagsSP.ANGLE_STEERING, ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL, 0x1F80]  # 0x1F80: the torque limit code
    self.assertEqual(sum(sp), sum(sp) & 0x7FFF)  # CarParamsSP.safetyParam is Int16
    for i, a in enumerate(sp):
      for b in sp[i + 1:]:
        self.assertEqual(0, a & b, (hex(a), hex(b)))
    flags = [f.value for f in ToyotaFlagsSP]
    self.assertEqual(len(flags), len(set(flags)))
    for f in flags:
      self.assertEqual(1, bin(f).count("1"))
      self.assertEqual(0, f & (0xF << 24))  # the low-set-speed floor code

  def test_other_settings_under_the_latch(self):
    # the torque limit: inert, whatever is stored. The dash number: torque RX set only. The RES hand-back: still on.
    car = {"ToyotaStandstillBrakeHold": "1", "ToyotaSteerTorqueMax": "2100", "ToyotaLowSetSpeed": "1", "ToyotaLowSetSpeedDash": "1"}
    _, CP, CP_SP = build(settings=car)
    self.assertEqual(2100, torque_cap_from_safety_param(CP_SP.safetyParam))
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.DASH_SPEED)
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
    self.assertTrue(plain_torque_rx_set(CP) and res_hand_back_supported(CP))

    _, CP, CP_SP = build(settings={**car, **FEEL})
    self.assertFalse(torque_cap_supported(CP))
    self.assertEqual(1500, torque_cap_from_safety_param(CP_SP.safetyParam))
    self.assertFalse(CP_SP.safetyParam & ToyotaSafetyFlagsSP.DASH_SPEED)
    self.assertFalse(CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED_DASH)
    self.assertTrue(CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED)
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD)
    self.assertTrue(CP_SP.safetyParam & ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
    self.assertTrue(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
    self.assertFalse(plain_torque_rx_set(CP))
    self.assertTrue(res_hand_back_supported(CP))

  def _first_frame(self, name, settings):
    """One CarState update and one car controller frame on this platform."""
    CarInterface, CP, CP_SP = build(name, settings, hybrid=False)
    CI = CarInterface(CP, CP_SP)
    CI.update([(1_000_000_000, [])])
    CI.apply(structs.CarControl().as_reader(), structs.CarControlSP(), 1_000_000_000)
    return CI

  def test_the_tss2_toyotas_still_read_their_car_state(self):
    # the platforms whose EPS_STATUS carries LTA_STATE (the DBC this car shares): the new read of it for the watchdog works
    # on all of them, switch off or on
    for name in TOYOTAS_WITH_LTA_STATE:
      for settings in ({}, FEEL):
        with self.subTest(car=name, settings=settings):
          CI = self._first_frame(name, settings)
          self.assertEqual(name == HIGHLANDER and bool(settings), CI.CC.angle_steer is not None)
    self.assertIn(HIGHLANDER, TOYOTAS_WITH_LTA_STATE)

  def test_every_toyota_still_reads_its_car_state(self):
    # the EPS state for the watchdog (EPS_STATUS.LTA_STATE) is read only on a car that steers by angle: the DBCs of the 14
    # platforms before TSS2 have no such signal, and reading it on every Toyota raised KeyError 'LTA_STATE' in their
    # CarState.update, switch off or on. With the switch off every car must be exactly what it was
    self.assertEqual(14, len(ALL_TOYOTAS) - len(TOYOTAS_WITH_LTA_STATE))
    broken = []
    for name in ALL_TOYOTAS:
      for settings in ({}, FEEL):
        try:
          self._first_frame(name, settings)
        except KeyError as e:
          broken.append((name, str(e)))
    self.assertEqual([], sorted(set(broken)))

  def test_res_hand_back_on_other_lta_cars_stays_off(self):
    _, CP, _ = build("TOYOTA_RAV4_TSS2_2023", {"ToyotaStandstillBrakeHold": "1"}, hybrid=False)
    self.assertFalse(plain_torque_rx_set(CP) or res_hand_back_supported(CP) or A.angle_steer_car(CP))


class Rig:
  """An AngleSteer with its inputs as attributes: set what a test is about, step() the rest unchanged. engaged: the idle
  frames at the start of steering (ENGAGE_IDLE_FRAMES) are already behind it, so the first step() may set the request.
  eps_state is EPS_STATUS.LTA_STATE as the car controller hands it over; None leaves the watchdog off."""

  def __init__(self, torque_feel=False, engaged=True):
    _, self.CP, _ = build()
    self.rule = A.AngleSteer(self.CP, torque_feel)
    self.lat_active = True
    self.desired = 0.
    self.measured = 0.
    self.rate = 0.
    self.v = 20.
    self.driver = 0.
    self.eps = 0.
    self.fault = False
    self.eps_state: int | None = None
    if engaged:
      for _ in range(A.ENGAGE_IDLE_FRAMES):
        assert not self.step().request

  def step(self, n=1, **kw) -> A.AngleSteerOut:
    for k, v in kw.items():
      setattr(self, k, v)
    out = None
    for _ in range(n):
      out = self.rule.update(self.lat_active, self.desired, self.measured, self.rate, self.v, self.driver, self.eps, self.fault,
                             self.eps_state)
    return out

  def follow(self, n=1, **kw) -> A.AngleSteerOut:
    """Like step, with a wheel that goes where the last command pointed (an EPS that tracks perfectly)."""
    out = None
    for k, v in kw.items():
      setattr(self, k, v)
    for _ in range(n):
      out = self.step()
      if out.request:
        self.measured = out.angle
    return out

  def state_is_finite(self) -> bool:
    rule = self.rule
    return all(math.isfinite(x) for x in (rule.last_angle, *rule.driver_recent, rule.driver_filter.x, rule.shift,
                                          *rule.driver_samples, *rule.eps_samples))


def held_off_the_line(torque_feel: bool, v: float) -> Rig:
  """A wheel the hand holds at 0 while openpilot wants 20 deg: the target sits at the edge of the tracking window."""
  r = Rig(torque_feel=torque_feel)
  out = r.step(300, v=v, desired=20.)
  assert out.request and abs(out.angle - A.TRACK_ERROR_MAX) < 1e-9
  return r


class TestRules(unittest.TestCase):
  def test_the_numbers(self):
    # the numbers the module text and the first-drive notes speak of, pinned so that a change is a decision
    self.assertEqual((2, 0.02), (A.LTA_STEP, A.DT_LTA))
    self.assertEqual((94.9461, 93.0, 94.9, 90.0), (A.STEER_ANGLE_MAX, A.TARGET_ANGLE_MAX, A.WINDOW_OUT, A.WINDOW_IN))
    self.assertEqual((1.0, 0.75), (A.MAX_ANGLE_RATE, A.SPEED_TOLERANCE))
    self.assertEqual((75.0, 2, 25), (A.FAST_WHEEL_RATE, A.FAST_WHEEL_FRAMES, A.RELEASE_FRAMES))
    self.assertEqual((2, 10, 25, 3), (A.ENGAGE_IDLE_FRAMES, A.WATCHDOG_FRAMES, A.WATCHDOG_START_FRAMES, A.WATCHDOG_TRIES))
    self.assertEqual((6.0, 3.0, 7.0, 3.5, 50), (A.TRACK_ERROR_MAX, A.TRACK_ERROR_FIRM, A.TRACK_HARD_MAX, A.TRACK_HARD_FIRM, A.TAPER_FRAMES))
    self.assertEqual((6, 8, 15, 3, 300, 2), (A.PANDA_SAMPLES, A.HOLD_FRAMES, A.SWING_FRAMES, A.EPS_HOLD_FRAMES, A.EPS_SWING_DROP, A.OBSERVATIONS))
    self.assertEqual((80, 100, 150, 500, 1500), (A.DRIVER_DEADZONE, A.DRIVER_PRESSED, A.DRIVER_FIRM, A.DRIVER_MAX, A.LTA_MAX_MEAS_TORQUE))

  def test_constants(self):
    self.assertEqual(A.STEER_ANGLE_MAX, 94.9461)
    self.assertLess(A.WINDOW_IN, A.WINDOW_OUT)
    self.assertLess(A.WINDOW_OUT, A.STEER_ANGLE_MAX)
    # the most a set request asks for is inside the wheel window by more than a frame's step and many sensor steps, so a
    # wheel that reaches the target, or overshoots it a little, does not fall out of the window (the review's finding 2)
    self.assertLessEqual(A.TARGET_ANGLE_MAX + A.MAX_ANGLE_RATE + 10 * ANGLE_UNIT, A.WINDOW_OUT)
    self.assertLess(A.TRACK_ERROR_FIRM, A.TRACK_ERROR_MAX)
    self.assertLess(A.TRACK_ERROR_MAX, A.TRACK_HARD_MAX)
    self.assertLess(A.TRACK_ERROR_FIRM, A.TRACK_HARD_FIRM)
    self.assertLess(A.TRACK_HARD_MAX, 8.)   # toyota.h TOYOTA_SP_LTA_MAX_TRACK_ERROR
    self.assertLess(A.TRACK_HARD_FIRM, 4.)  # toyota.h TOYOTA_SP_LTA_MAX_TRACK_ERROR_FIRM
    self.assertEqual(6, A.PANDA_SAMPLES)    # opendbc/safety MAX_SAMPLE_VALS
    # the mirror of the panda's windows: a driver sample counts for longer than the panda can hold it, a swing for twice
    # the panda's window, and the EPS hold is shorter than the panda's window on purpose (eps_over)
    self.assertGreaterEqual(A.HOLD_FRAMES, A.PANDA_SAMPLES + 2)
    self.assertGreaterEqual(A.SWING_FRAMES, 2 * A.PANDA_SAMPLES)
    self.assertGreaterEqual(A.SWING_FRAMES, A.HOLD_FRAMES)
    self.assertTrue(1 <= A.EPS_HOLD_FRAMES < A.PANDA_SAMPLES)
    # the EPS's own wind-down (about 30 units per frame) stays well inside EPS_SWING_DROP over the short hold
    self.assertGreater(A.EPS_SWING_DROP, 2 * 30 * A.EPS_HOLD_FRAMES)
    self.assertLess(A.EPS_SWING_DROP, A.LTA_MAX_MEAS_TORQUE)
    self.assertEqual(A.LTA_STEP, A.OBSERVATIONS)  # one observation per control frame
    self.assertLess(A.DRIVER_DEADZONE, A.DRIVER_PRESSED)
    self.assertLess(A.DRIVER_PRESSED, A.DRIVER_FIRM)
    self.assertLess(A.DRIVER_FIRM, A.DRIVER_MAX)
    self.assertEqual(MAX_USER_TORQUE, A.DRIVER_MAX)  # the car controller stops steering where the rules drop the request
    self.assertLess(A.LETGO_RETURN_TORQUE, A.DRIVER_PRESSED)
    # the panda takes 1 m/s off its speed before it limits: the rules' own tolerance is inside that
    self.assertTrue(0. < A.SPEED_TOLERANCE < 1.)
    self.assertGreaterEqual(A.ENGAGE_IDLE_FRAMES, 1)
    self.assertEqual((5, 1), (A.EPS_LTA_ACTIVE, A.EPS_LTA_STANDBY))  # the DBC's "active" and "standby"
    self.assertGreaterEqual(A.WATCHDOG_FRAMES, 5)
    self.assertLessEqual(A.WATCHDOG_FRAMES, A.WATCHDOG_START_FRAMES)
    # a start the EPS does not answer is given up and tried again within a second, well inside the 2 s after which the EPS
    # faults for a missing message
    self.assertLessEqual((A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES) * A.DT_LTA, 1.)
    self.assertGreaterEqual(A.WATCHDOG_TRIES, 2)
    # openpilot's own commands never move the wheel as fast as the fast-wheel threshold: at least two steps of the rate
    # signal (8.33 deg/s each) under it
    self.assertLessEqual(A.MAX_ANGLE_RATE / A.DT_LTA, A.FAST_WHEEL_RATE - 2 * 8.33)
    self.assertLess(A.FAST_WHEEL_RATE, 100.)  # the EPS faults above 100 deg/s with the request set
    # below a pressed hand the spring stays under openpilot's 2.5 deg saturation threshold, which only a pressed hand
    # excuses (latcontrol_angle.py STEER_ANGLE_SATURATION_THRESHOLD): a light hand never raises "Turn Exceeds Steering Limit"
    self.assertLess((A.DRIVER_PRESSED - A.DRIVER_DEADZONE) * A.SPRING_MAX_DEG_PER_UNIT, 2.5)
    # and at a firm hand the spring's shift fits inside the tracking window that then applies
    self.assertLessEqual((A.DRIVER_FIRM - A.DRIVER_DEADZONE) * A.SPRING_MAX_DEG_PER_UNIT, A.TRACK_ERROR_MAX)

  def test_inactive_sends_the_wheel(self):
    r = Rig(engaged=False)
    for measured in (-200., -94.9461, -30., 0., 12.3, 94.9, 94.9461, 95., 300.):
      out = r.step(lat_active=False, measured=measured, desired=measured + 20.)
      self.assertEqual((False, 0), (out.request, out.wind_down))
      self.assertAlmostEqual(max(-A.STEER_ANGLE_MAX, min(measured, A.STEER_ANGLE_MAX)), out.angle)

  # *** the start of steering ***

  def test_engage_idle_frames(self):
    # openpilot starts steering: ENGAGE_IDLE_FRAMES frames go out with the request off and the wheel's own angle while the
    # wheel moves on, then the first request starts one step from the LAST of them, which is the angle the panda took as
    # the last one sent (the review's finding 1, scenario B)
    for feel in (False, True):
      for v, wheel_rate in ((20., 10.), (30., 10.), (30., -20.), (5., 0.)):
        with self.subTest(torque_feel=feel, v=v, wheel_rate=wheel_rate):
          r = Rig(torque_feel=feel, engaged=False)
          wheel = 3.
          r.step(5, lat_active=False, v=v, measured=wheel, desired=wheel - 4.)
          for i in range(A.ENGAGE_IDLE_FRAMES):
            wheel += wheel_rate * A.DT_LTA
            out = r.step(lat_active=True, measured=wheel, rate=wheel_rate)
            self.assertEqual((False, 0), (out.request, out.wind_down), i)
            self.assertAlmostEqual(wheel, out.angle)
          last_idle = wheel
          wheel += wheel_rate * A.DT_LTA
          out = r.step(measured=wheel)
          self.assertEqual((True, 100), (out.request, out.wind_down))
          step = min(get_max_angle_delta_vm(v, r.rule.VM, r.rule.limits), A.MAX_ANGLE_RATE)
          self.assertAlmostEqual(last_idle - step, out.angle)  # toward openpilot's angle, from the last idle frame

  def test_idle_frames_again_after_every_start(self):
    r = Rig()
    r.follow(50, desired=2.)
    for off_frames in (1, 2, 30):
      r.step(off_frames, lat_active=False)
      sent = [r.step(lat_active=True) for _ in range(A.ENGAGE_IDLE_FRAMES + 1)]
      self.assertEqual([False] * A.ENGAGE_IDLE_FRAMES + [True], [o.request for o in sent], off_frames)
    # a release for another reason (here a fast wheel) is not a start: the request is back the frame its own time is over.
    # The released frames carried the wheel's angle already
    r.step(A.FAST_WHEEL_FRAMES, rate=200.)
    r.step(A.RELEASE_FRAMES - 1, rate=0.)
    self.assertFalse(r.rule.request)
    self.assertTrue(r.step().request)

  def test_engage_and_track(self):
    r = Rig(engaged=False)
    for _ in range(A.ENGAGE_IDLE_FRAMES):
      out = r.step(desired=5.)
      self.assertEqual((0., False, 0), tuple(out))
    out = r.step()
    self.assertTrue(out.request)
    self.assertEqual(100, out.wind_down)
    step = min(get_max_angle_delta_vm(r.v, r.rule.VM, r.rule.limits), A.MAX_ANGLE_RATE)
    self.assertAlmostEqual(step, out.angle)
    out = r.follow(400)
    self.assertAlmostEqual(5., out.angle)
    self.assertAlmostEqual(5., r.measured)

  # *** the limits on the angle ***

  def test_rate_and_lateral_accel_limits(self):
    # openpilot wants far more than is allowed: the angle climbs at the allowed rate and then HOLDS at the lateral
    # acceleration limit, or at TARGET_ANGLE_MAX where that is lower. The request never goes off on the way or at the top
    for v in (1., 5., 12., 20., 33.):
      with self.subTest(v=v):
        r = Rig()
        last = 0.
        tops = []
        for i in range(700):
          out = r.follow(v=v, desired=400.)
          self.assertEqual((True, 100), (out.request, out.wind_down), i)
          delta = out.angle - last
          self.assertGreaterEqual(delta, -1e-9, i)
          self.assertLessEqual(delta, min(get_max_angle_delta_vm(max(v, 1.), r.rule.VM, r.rule.limits), A.MAX_ANGLE_RATE) + 1e-9)
          last = out.angle
          tops.append(out.angle)
        top = min(get_max_angle_vm(max(v, 1.), r.rule.VM, r.rule.limits), A.TARGET_ANGLE_MAX)
        self.assertAlmostEqual(top, last)
        self.assertAlmostEqual(top, min(tops[-200:]))  # held, not sawing
        if v <= 5.:
          self.assertEqual(A.TARGET_ANGLE_MAX, top)

  def _hold_at_the_limit(self, overshoot: float, frames=500):
    """A turn that needs more than the EPS accepts, at parking speed, no hand. The wheel follows the command, and once
    the command is at its cap the wheel sits `overshoot` deg past it. Released, the wheel centers itself at 40 deg/s.
    Returns the request per frame and the angles sent, from the moment the command is at its cap."""
    r = Rig(torque_feel=True)
    r.v, r.desired = 4., 150.
    sent = []
    for _ in range(200 + frames):
      out = r.step()
      if out.request:
        r.measured = out.angle + (overshoot if out.angle > A.TARGET_ANGLE_MAX - 1e-6 else 0.)
        r.rate = 0.
      else:
        r.measured -= 40. * A.DT_LTA
        r.rate = -40.
      sent.append(out)
    return sent[200:]

  def test_holding_at_the_cap_does_not_chatter(self):
    # the wheel stops short of the target, reaches it exactly, reads one sensor step past it, or overshoots it by up to
    # 1.8 deg: the request stays set and the command stays at TARGET_ANGLE_MAX for 10 s (the review's finding 2: before, a
    # wheel that reached the target fell out of the window and the request went off and on 68 times in 10 s)
    for overshoot in (-0.5, -0.05, 0., ANGLE_UNIT, 0.5, 1.0, 1.8):
      with self.subTest(overshoot=overshoot):
        sent = self._hold_at_the_limit(overshoot)
        self.assertTrue(all(o.request and o.wind_down == 100 for o in sent))
        self.assertTrue(all(o.angle == A.TARGET_ANGLE_MAX for o in sent))

  def test_overshoot_beyond_the_wheel_window_still_cycles(self):
    # what is left of finding 2, pinned so nobody reads more into the margin than is there: a wheel that overshoots the cap by
    # more than WINDOW_OUT - TARGET_ANGLE_MAX (1.9 deg) is outside what the EPS accepts, the request goes off until the
    # wheel is back inside WINDOW_IN, comes on, climbs to the cap again, and so on. Whether this EPS overshoots that much
    # when a 50 deg/s ramp stops is not known
    sent = self._hold_at_the_limit(A.WINDOW_OUT - A.TARGET_ANGLE_MAX + 0.05)
    edges = sum(1 for a, b in zip(sent, sent[1:], strict=False) if a.request != b.request)
    self.assertGreater(edges, 20)
    self.assertLess(sum(o.request for o in sent), len(sent) // 2)

  def test_target_never_beyond_the_cap(self):
    # whatever openpilot wants and wherever the wheel is, the angle of a set request ends at +-TARGET_ANGLE_MAX at most.
    # A request that starts with the wheel beyond the cap (but inside the window) walks in at the allowed rate
    for sign in (-1, 1):
      r = Rig(engaged=False)
      r.step(lat_active=False, v=3., measured=sign * 94.8, desired=sign * 200.)
      r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
      angles = []
      for _ in range(10):
        out = r.step()
        self.assertTrue(out.request)
        angles.append(sign * out.angle)
      self.assertEqual(sorted(angles, reverse=True), angles)
      self.assertAlmostEqual(94.8 - A.MAX_ANGLE_RATE, angles[0])
      self.assertEqual(A.TARGET_ANGLE_MAX, angles[-1])

  def test_wheel_window(self):
    r = Rig(torque_feel=True, engaged=False)
    r.step(lat_active=False, v=3., measured=94.8, desired=94.8)  # a frame before engaging: the angle starts at the wheel
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
    self.assertTrue(r.step().request)
    out = r.step(measured=95.0, desired=95.0)  # beyond what the EPS accepts
    self.assertEqual((False, 0), (out.request, out.wind_down))
    self.assertAlmostEqual(A.STEER_ANGLE_MAX, out.angle)
    for measured in (150., 94., 90.5, 90.0):
      self.assertFalse(r.step(measured=measured, desired=measured).request)  # not until it is back inside WINDOW_IN
    out = r.step(measured=89.9, desired=89.9)
    self.assertTrue(out.request)
    self.assertFalse(r.step(measured=-95., desired=-95.).request)
    self.assertTrue(r.step(measured=-89.9, desired=-89.9).request)

  def test_fast_wheel(self):
    r = Rig()
    self.assertTrue(r.step(rate=A.FAST_WHEEL_RATE - 1).request)
    for _ in range(A.FAST_WHEEL_FRAMES - 1):
      self.assertTrue(r.step(rate=A.FAST_WHEEL_RATE).request)  # a single fast frame is not enough
    self.assertTrue(r.step(rate=0.).request)
    for _ in range(A.FAST_WHEEL_FRAMES - 1):
      self.assertTrue(r.step(rate=-A.FAST_WHEEL_RATE).request)
    out = r.step(rate=-A.FAST_WHEEL_RATE, measured=-4., desired=1.)
    self.assertEqual((False, 0), (out.request, out.wind_down))
    self.assertAlmostEqual(-4., out.angle)  # the wheel's own angle while released
    self.assertFalse(r.step(20, rate=-300.).request)  # as long as it stays fast
    for i in range(A.RELEASE_FRAMES - 1):
      self.assertFalse(r.step(rate=0.).request, i)  # and for 0.5 s after
    self.assertTrue(r.step().request)

  def test_openpilots_own_rate_is_not_a_fast_wheel(self):
    # a wheel that follows openpilot's fastest command turns at 50 deg/s: with the rate signal saying so, the request stays
    r = Rig()
    for i in range(80):
      before = r.measured
      out = r.follow(v=3., desired=90.)
      r.rate = (r.measured - before) / A.DT_LTA
      self.assertTrue(out.request, i)
      self.assertLessEqual(abs(r.rate), A.MAX_ANGLE_RATE / A.DT_LTA + 1e-6)
    self.assertGreater(r.measured, 70.)

  def test_tracking_window(self):
    self.assertEqual(A.TRACK_ERROR_MAX, A.track_error_max(0))
    self.assertEqual(A.TRACK_ERROR_MAX, A.track_error_max(-A.DRIVER_PRESSED))
    self.assertEqual(A.TRACK_ERROR_FIRM, A.track_error_max(A.DRIVER_FIRM))
    self.assertEqual(A.TRACK_ERROR_FIRM, A.track_error_max(-900))
    mid = A.track_error_max((A.DRIVER_PRESSED + A.DRIVER_FIRM) / 2)
    self.assertAlmostEqual((A.TRACK_ERROR_MAX + A.TRACK_ERROR_FIRM) / 2, mid)

    # a wheel that does not follow (an EPS out of torque): the target stops TRACK_ERROR_MAX ahead of it
    r = Rig()
    out = r.step(200, v=5., desired=60.)
    self.assertTrue(out.request)
    self.assertAlmostEqual(A.TRACK_ERROR_MAX, out.angle)
    # the wheel moves a little: the target goes with it
    out = r.step(50, measured=2.)
    self.assertAlmostEqual(2. + A.TRACK_ERROR_MAX, out.angle)
    # and the other way
    out = r.step(200, desired=-60.)
    self.assertAlmostEqual(2. - A.TRACK_ERROR_MAX, out.angle)

  def test_cannot_follow_releases(self):
    # the wheel is pulled away faster than the target may move, but slower than a fast wheel: the request goes off for
    # 0.5 s instead of sending a target outside the window
    r = Rig()
    r.step(200, v=30., desired=10.)
    self.assertAlmostEqual(A.TRACK_ERROR_MAX, r.rule.last_angle)
    step = get_max_angle_delta_vm(30., r.rule.VM, r.rule.limits)
    self.assertLess(step, 1.0)
    out = r.step(measured=-1.5, rate=-60.)
    self.assertFalse(out.request)
    self.assertAlmostEqual(-1.5, out.angle)
    for _ in range(A.RELEASE_FRAMES - 1):
      self.assertFalse(r.step(rate=0.).request)
    self.assertTrue(r.step().request)

  def test_lateral_accel_limit_at_the_start(self):
    # the wheel itself is beyond this speed's lateral acceleration limit when steering starts. A little beyond (inside the
    # limit at SPEED_TOLERANCE less): the request starts and the angle walks down to the limit. Further: no request,
    # until the wheel is back
    probe = Rig()
    top = get_max_angle_vm(30., probe.rule.VM, probe.rule.limits)
    top_hard = get_max_angle_vm(30. - A.SPEED_TOLERANCE, probe.rule.VM, probe.rule.limits)
    step = get_max_angle_delta_vm(30., probe.rule.VM, probe.rule.limits)
    self.assertTrue(0.4 < top_hard - top < 0.7)

    r = Rig(engaged=False)
    r.step(lat_active=False, v=30., measured=top + 0.5, desired=top + 0.5)
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
    out = r.step()
    self.assertTrue(out.request)
    self.assertAlmostEqual(top + 0.5 - step, out.angle)
    self.assertAlmostEqual(top, r.step(5).angle)

    r = Rig(engaged=False)
    r.step(lat_active=False, v=30., measured=top_hard + step + 0.05, desired=top + 5.)
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
    for i in range(3 * A.RELEASE_FRAMES):
      out = r.step()
      self.assertFalse(out.request, i)
      self.assertAlmostEqual(top_hard + step + 0.05, out.angle)
    r.step(A.RELEASE_FRAMES, measured=top - 0.5, desired=top - 0.5)
    self.assertTrue(r.step().request)

  def test_request_is_never_beyond_the_speed_tolerance(self):
    # the bound the panda's own limit is compared with: whatever the speed does from frame to frame, the angle of a set
    # request is within the lateral acceleration limit at (this frame's speed - SPEED_TOLERANCE). The panda limits at its
    # lowest recent speed less 1 m/s, which is a wider limit still
    rng = random.Random(3)
    r = Rig()
    r.follow(900, v=25., desired=200.)
    on = 0
    v = 25.
    for i in range(6000):
      v += rng.uniform(-0.2, 0.2)
      if rng.random() < 0.03:
        v += rng.choice((0.5, -0.5, 0.74, 0.9, -0.9, 1.5, -1.5, 4., -4.))  # wheel-speed glitches of every size
      v = max(8., min(45., v))
      out = r.follow(v=v)
      if not out.request:
        r.measured -= math.copysign(min(abs(r.measured), 0.8), r.measured)  # let go: the wheel centers itself at 40 deg/s
      if out.request:
        on += 1
        hard = min(get_max_angle_vm(v - A.SPEED_TOLERANCE, r.rule.VM, r.rule.limits), A.STEER_ANGLE_MAX)
        self.assertLessEqual(abs(out.angle), hard + 1e-9, (i, v))
    self.assertGreater(on, 3000)

  def test_limit_that_drops_with_speed(self):
    # holding the limit while the speed rises as a car's does: the angle comes down with the limit, the request stays
    r = Rig()
    r.follow(50, v=15., desired=0.)
    r.follow(400, desired=90.)
    self.assertAlmostEqual(get_max_angle_vm(15., r.rule.VM, r.rule.limits), r.measured)
    v = 15.
    for _ in range(250):
      v += 4. * A.DT_LTA  # 4 m/s2
      out = r.follow(v=v)
      self.assertTrue(out.request)
      self.assertLessEqual(out.angle, get_max_angle_vm(v, r.rule.VM, r.rule.limits) + 1e-9)
    # a speed that jumps (a wheel-speed glitch): the angle cannot come down in one frame, so the request goes off instead
    last = r.measured
    out = r.follow(v=v + 6.)
    self.assertFalse(out.request)
    self.assertAlmostEqual(last, out.angle)

  def _speed_blip_at_the_limit(self, v: float, blip: float):
    """At the lateral acceleration limit of speed v, one speed sample `blip` m/s high. Returns the angle held before, the
    blip frame's output and how many of the following 60 frames have the request off."""
    r = Rig()
    r.follow(50, v=v, desired=0.)
    r.follow(900, desired=90.)
    held = r.measured
    out = r.follow(v=v + blip)
    off = sum(not r.follow(v=v).request for _ in range(60))
    return r, held, out, off

  def test_one_high_speed_sample_at_the_limit_does_not_release(self):
    # the review's finding 6: at the lateral acceleration limit one wheel-speed sample 0.6 m/s high cost 0.5 s of steering,
    # at the moment the car needs it most. With SPEED_TOLERANCE the frame goes out: the angle steps down by what the rate
    # allows, is above this (blip) speed's limit for a frame, inside the limit at SPEED_TOLERANCE less, and the request stays
    for v in (12., 15., 20., 30., 40.):
      for blip in (0.3, 0.6, A.SPEED_TOLERANCE, 0.8):
        with self.subTest(v=v, blip=blip):
          r, held, out, off = self._speed_blip_at_the_limit(v, blip)
          self.assertAlmostEqual(get_max_angle_vm(v, r.rule.VM, r.rule.limits), held)
          self.assertTrue(out.request)
          self.assertEqual(0, off)
          self.assertLess(out.angle, held)
          self.assertLessEqual(out.angle, get_max_angle_vm(v + blip - A.SPEED_TOLERANCE, r.rule.VM, r.rule.limits))
          self.assertGreaterEqual(out.angle, held - get_max_angle_delta_vm(v + blip, r.rule.VM, r.rule.limits) - 1e-9)

  def test_a_speed_sample_far_too_high_at_the_limit_releases(self):
    # where the release at the limit now begins. It is NOT at SPEED_TOLERANCE: the angle also steps down by one frame's
    # rate, so the sample must be high by the tolerance plus what that step is worth in speed (at 30 m/s the limit falls
    # about 0.65 deg per m/s and the step is 0.34 deg). Measured: 0.84 m/s at 12 m/s (the lowest), 0.91 at 15, 1.00 at
    # 20, 1.24 at 30, 1.62 at 40. Then the request is off for RELEASE_FRAMES and comes back
    for v, stays, releases in ((12., 0.82, 0.87), (15., 0.88, 0.94), (20., 0.96, 1.03), (30., 1.2, 1.28), (40., 1.58, 1.66)):
      with self.subTest(v=v):
        _, _, out, off = self._speed_blip_at_the_limit(v, stays)
        self.assertEqual((True, 0), (out.request, off))
        _, held, out, off = self._speed_blip_at_the_limit(v, releases)
        self.assertFalse(out.request)
        self.assertAlmostEqual(held, out.angle)  # released: the wheel's own angle
        self.assertEqual(A.RELEASE_FRAMES - 1, off)

  # *** the mirror of the panda's torque windows ***

  def _window(self, *samples, fill=20.):
    """A full window of light samples, then these, each as one STEERING_LTA frame (OBSERVATIONS entries)."""
    window = deque([fill] * (A.SWING_FRAMES * A.OBSERVATIONS), maxlen=A.SWING_FRAMES * A.OBSERVATIONS)
    for sample in samples:
      window.extend([sample] * A.OBSERVATIONS)
    return window

  def _frames_held(self, judge, window, then=20.) -> int:
    """How many STEERING_LTA frames the newest sample of this window keeps `judge` true, the frame it came in included,
    with samples of `then` after it."""
    frames = 0
    while judge(window) and frames < 100:
      frames += 1
      window.extend([then] * A.OBSERVATIONS)
    return frames

  def test_firm_hand_from_the_first_sample_for_hold_frames(self):
    for value in (A.DRIVER_FIRM, -A.DRIVER_FIRM, 499., -5000.):
      self.assertEqual(A.HOLD_FRAMES, self._frames_held(A.firm_hand, self._window(value)), value)
    for value in (A.DRIVER_FIRM - 1, -(A.DRIVER_FIRM - 1), 0.):
      self.assertFalse(A.firm_hand(self._window(value)), value)
      self.assertFalse(A.firm_hand(self._window(*[value] * A.SWING_FRAMES)), value)
    self.assertFalse(A.firm_hand(deque()))
    # a hand that stays firm stays firm; from its last firm sample the hold runs once
    window = self._window(*[200.] * 40)
    self.assertEqual(A.HOLD_FRAMES, self._frames_held(A.firm_hand, window))

  def test_firm_hand_on_a_swing_for_swing_frames(self):
    # one sample at DRIVER_FIRM on each side of zero, however far apart inside SWING_FRAMES: firm while both are in the
    # window, so for SWING_FRAMES from the first of the pair (the panda: for its 6 samples from the first), and never
    # for less than the second sample's own hold
    for gap in (0, 1, 5, A.HOLD_FRAMES, A.SWING_FRAMES - 2):
      with self.subTest(gap=gap):
        window = self._window(A.DRIVER_FIRM, *[20.] * gap, -A.DRIVER_FIRM)
        self.assertEqual(max(A.SWING_FRAMES - gap - 1, A.HOLD_FRAMES), self._frames_held(A.firm_hand, window))
    self.assertEqual(A.SWING_FRAMES - 1, self._frames_held(A.firm_hand, self._window(A.DRIVER_FIRM, -A.DRIVER_FIRM)))
    # the same pair on one side is no swing: the hold of the last sample only
    self.assertEqual(A.HOLD_FRAMES, self._frames_held(A.firm_hand, self._window(160., 160.)))
    # and a pair further apart than the window is two single samples
    window = self._window(160., *[20.] * (A.SWING_FRAMES - 1), -160.)
    self.assertEqual(A.HOLD_FRAMES, self._frames_held(A.firm_hand, window))

  def test_hard_hand_for_swing_frames(self):
    for value in (A.DRIVER_MAX, -A.DRIVER_MAX, 3000.):
      self.assertEqual(A.SWING_FRAMES, self._frames_held(A.hard_hand, self._window(value)), value)
    for value in (A.DRIVER_MAX - 1, -(A.DRIVER_MAX - 1), A.DRIVER_FIRM):
      self.assertFalse(A.hard_hand(self._window(*[value] * A.SWING_FRAMES)), value)
    self.assertFalse(A.hard_hand(deque()))

  def test_eps_over_holds(self):
    near = A.LTA_MAX_MEAS_TORQUE - A.EPS_SWING_DROP
    self.assertEqual(1200, near)
    for value in (A.LTA_MAX_MEAS_TORQUE, -A.LTA_MAX_MEAS_TORQUE, 2500.):
      side = math.copysign(1., value)
      # a sample at the ceiling and the torque stays within EPS_SWING_DROP of it on that side: EPS_HOLD_FRAMES
      for then in (A.LTA_MAX_MEAS_TORQUE - 1, 1400., near):
        self.assertEqual(A.EPS_HOLD_FRAMES, self._frames_held(A.eps_over, self._window(value), then=side * then), (value, then))
      # and the torque falls EPS_SWING_DROP or more under the ceiling on that side, or to the other side (a swing in
      # progress): HOLD_FRAMES
      for then in (near - 1, 750., 100., 0., -800., -(A.LTA_MAX_MEAS_TORQUE - 1)):
        self.assertEqual(A.HOLD_FRAMES, self._frames_held(A.eps_over, self._window(value), then=side * then), (value, then))
    # the drop counts from the frame it happens: three frames near the ceiling, then low, is still HOLD_FRAMES in all
    self.assertFalse(A.eps_over(self._window(1500., 1400., 1400., 1400.)))
    self.assertEqual(A.HOLD_FRAMES - 2, self._frames_held(A.eps_over, self._window(1500., 1400., 1400.), then=100.))
    # and once it has happened it counts until the hold is over, also with the torque back near the ceiling
    self.assertEqual(A.HOLD_FRAMES - 1, self._frames_held(A.eps_over, self._window(1500., 1100.), then=1450.))
    # what came before the sample at the ceiling does not: only what follows it
    self.assertEqual(A.EPS_HOLD_FRAMES, self._frames_held(A.eps_over, self._window(-900., 0., 1500., fill=-900.), then=1400.))
    # a new sample at the ceiling starts again: the drop before it is not a drop after it
    window = self._window(1500., 1100., 1500.)
    self.assertEqual(A.EPS_HOLD_FRAMES, self._frames_held(A.eps_over, window, then=1400.))
    # under the ceiling: never, whatever follows
    for value in (A.LTA_MAX_MEAS_TORQUE - 1, -(A.LTA_MAX_MEAS_TORQUE - 1)):
      self.assertFalse(A.eps_over(self._window(*[value] * A.SWING_FRAMES)), value)
      self.assertFalse(A.eps_over(self._window(value, 0., 0.)), value)
    self.assertFalse(A.eps_over(deque()))
    # a swing beyond the ceiling on both sides (a pothole): for SWING_FRAMES from the first of the pair, and never for
    # less than the second sample's own hold
    for gap in (0, 1, 3, 4, A.SWING_FRAMES - 2):
      window = self._window(2100., *[1400.] * gap, -2200.)
      self.assertEqual(max(A.SWING_FRAMES - gap - 1, A.EPS_HOLD_FRAMES), self._frames_held(A.eps_over, window, then=-1400.), gap)
    self.assertEqual(A.SWING_FRAMES - 1, self._frames_held(A.eps_over, self._window(1500., -1500.)))
    self.assertEqual(A.EPS_HOLD_FRAMES, self._frames_held(A.eps_over, self._window(2100., 2200.), then=1400.))

  def _wind_downs(self, eps_torques, torque_feel=True) -> list[int]:
    """TORQUE_WIND_DOWN per frame for this run of EPS torques, steady steering before it."""
    r = Rig(torque_feel=torque_feel)
    r.follow(60, eps=1000.)
    sent = [r.follow(eps=eps) for eps in eps_torques]
    self.assertTrue(all(o.request for o in sent))
    return [o.wind_down for o in sent]

  def test_eps_torque_shapes(self):
    swing_out = [0] * A.SWING_FRAMES + [100] * 3  # wound down from the first sample until the swing has left the window
    for feel in (False, True):
      # swings from beyond the ceiling on one side to beyond it on the other within six samples, whatever lies between: a
      # pothole with small samples, the torque at 1000, a ramp through zero, a sine, the far side at once. No frame with
      # full force from the first sample at the ceiling on
      for shape in ((2120., 100., 100., 100., 100., -2232.), (1600., 1000., 1000., 1000., 1000., -2232.),
                    (2120., 1400., 700., -700., -1400., -2100.), (1600., 1100., 300., -600., -1300., -1700.),
                    (2120., -800., -800., -800., -800., -2232.), (2120., -2232.), (-1500., 0., 1500.)):
        with self.subTest(torque_feel=feel, shape=shape):
          self.assertEqual(swing_out, self._wind_downs(list(shape) + [100.] * (A.SWING_FRAMES + 3 - len(shape)), feel))
      # a torque that leaves the ceiling 100 per frame and then jumps to the far side: one frame with full force (at 1200,
      # not yet EPS_SWING_DROP under the ceiling), wound down again from 1100, before the far extreme
      sent = self._wind_downs([1500., 1400., 1300., 1200., 1100., -1500.] + [100.] * 12, feel)
      self.assertEqual([0, 0, 0, 100] + [0] * (A.SWING_FRAMES - 4) + [100] * 3, sent)
      # the shape that is NOT covered, and is the accepted refused frame with the panda a sample ahead (the lockstep
      # test): the torque stays within EPS_SWING_DROP of the ceiling for four samples and then jumps to beyond the
      # ceiling on the other side. Two frames with full force before the far extreme
      sent = self._wind_downs([1600., 1300., 1300., 1300., 1300., -2232.] + [100.] * 12, feel)
      self.assertEqual([0, 0, 0, 100, 100] + [0] * (A.SWING_FRAMES - 5) + [100] * 3, sent)
      # a torque sawing between 1410 and the ceiling, as in a long curve at the limit: EPS_HOLD_FRAMES per touch, no more
      saw = [1500., 1470., 1440., 1410., 1440., 1470.] * 5
      self.assertEqual(([0] * A.EPS_HOLD_FRAMES + [100] * (6 - A.EPS_HOLD_FRAMES)) * 5, self._wind_downs(saw, feel))
      # one touch that decays 30 per frame, as the EPS's own wind-down does: its hold, and not again
      decay = [1500. - 30. * i for i in range(14)]
      self.assertEqual([0] * A.EPS_HOLD_FRAMES + [100] * 11, self._wind_downs(decay, feel))
      # one touch that decays 100 per frame, faster than the EPS winds down: wound down again once it is EPS_SWING_DROP
      # under the ceiling, until HOLD_FRAMES after the touch
      decay = [1500. - 100. * i for i in range(14)]
      self.assertEqual([0, 0, 0, 100] + [0] * (A.HOLD_FRAMES - 4) + [100] * 6, self._wind_downs(decay, feel))

  def test_window_helpers(self):
    self.assertFalse(A.swings_over(deque(), 10.))
    self.assertFalse(A.swings_over([11., 12., -10.], 10.))  # beyond, not at
    self.assertTrue(A.swings_over([11., 0., -10.5], 10.))
    self.assertFalse(A.recent_over(deque(), 10., 3))
    window = [11.] + [0.] * (2 * A.OBSERVATIONS)
    self.assertFalse(A.recent_over(window, 10., 2))  # one observation too old for two frames
    self.assertTrue(A.recent_over(window[1:] + [-11.], 10., 2))
    self.assertTrue(A.recent_over([11.] + [0.] * (2 * A.OBSERVATIONS - 1), 10., 2))

  # *** observe: the torques of the control frames between two STEERING_LTA frames ***

  def test_update_alone_fills_the_windows_per_frame(self):
    # a caller that never calls observe: every update stands for OBSERVATIONS control frames, so the windows span the same
    # number of STEERING_LTA frames either way
    r = Rig(engaged=False)
    self.assertEqual(A.SWING_FRAMES * A.OBSERVATIONS, r.rule.driver_samples.maxlen)
    self.assertEqual(A.SWING_FRAMES * A.OBSERVATIONS, r.rule.eps_samples.maxlen)
    r.step(driver=7., eps=-9.)
    self.assertEqual([7.] * A.OBSERVATIONS, list(r.rule.driver_samples))
    self.assertEqual([-9.] * A.OBSERVATIONS, list(r.rule.eps_samples))
    r.step(driver=8., eps=-10.)
    self.assertEqual([7.] * A.OBSERVATIONS + [8.] * A.OBSERVATIONS, list(r.rule.driver_samples))
    self.assertEqual(0, r.rule.observed)

  def test_observe_then_update_appends_once(self):
    # the car controller's pattern: observe on the control frame without a STEERING_LTA, update on the one with it
    r = Rig(engaged=False)
    for i in range(5):
      r.rule.observe(100. + i, 1000. + i)
      self.assertEqual(1, r.rule.observed)
      r.step(driver=200. + i, eps=2000. + i)
      self.assertEqual(0, r.rule.observed)
    self.assertEqual([100., 200., 101., 201., 102., 202., 103., 203., 104., 204.], list(r.rule.driver_samples))
    self.assertEqual([1000., 2000., 1001., 2001., 1002., 2002., 1003., 2003., 1004., 2004.], list(r.rule.eps_samples))
    # more observations than control frames between two updates: update still adds its own, exactly once
    r.rule.observe(1., 1.)
    r.rule.observe(2., 2.)
    r.rule.observe(3., 3.)
    r.step(driver=4., eps=4.)
    self.assertEqual([1., 2., 3., 4.], list(r.rule.driver_samples)[-4:])

  def _spike(self, torque_feel: bool, driver=20., eps=None, via_observe=True, quiet_eps=100.) -> list[A.AngleSteerOut]:
    """Steady steering, then ONE torque sample: either seen only by observe() between two updates (via_observe), or by
    an update. Returns the outputs of the 20 updates from the first one that can know of it."""
    r = Rig(torque_feel=torque_feel)
    quiet = dict(driver=20., eps=quiet_eps)
    eps = quiet_eps if eps is None else eps
    for _ in range(100):
      r.rule.observe(20., quiet_eps)
      r.follow(**quiet)
    out = []
    if via_observe:
      r.rule.observe(driver, eps)
      out.append(r.follow(**quiet))
    else:
      r.rule.observe(20., quiet_eps)
      out.append(r.follow(driver=driver, eps=eps))
    for _ in range(19):
      r.rule.observe(20., quiet_eps)
      out.append(r.follow(**quiet))
    return out

  def test_a_spike_between_two_updates_counts_like_one_an_update_saw(self):
    # a driver or EPS torque sample that lasts one control frame and falls between two STEERING_LTA frames is in the
    # panda's window like any other. Seen through observe() it must act exactly as when an update saw it
    for via_observe in (True, False):
      with self.subTest(via_observe=via_observe):
        # firm hand, comma's rule: the force is wound down for HOLD_FRAMES frames
        sent = self._spike(False, driver=A.DRIVER_FIRM, via_observe=via_observe)
        self.assertEqual([(True, 0)] * A.HOLD_FRAMES + [(True, 100)] * (20 - A.HOLD_FRAMES), [(o.request, o.wind_down) for o in sent])
        # firm hand, torque-like rule: the force stays
        sent = self._spike(True, driver=-A.DRIVER_FIRM, via_observe=via_observe)
        self.assertEqual([(True, 100)] * 20, [(o.request, o.wind_down) for o in sent])
        # under the limit: nothing
        sent = self._spike(False, driver=A.DRIVER_FIRM - 1, via_observe=via_observe)
        self.assertEqual([(True, 100)] * 20, [(o.request, o.wind_down) for o in sent])
        # hard hand: no request for SWING_FRAMES frames, either rule
        for feel in (False, True):
          sent = self._spike(feel, driver=-A.DRIVER_MAX, via_observe=via_observe)
          self.assertEqual([False] * A.SWING_FRAMES + [True] * (20 - A.SWING_FRAMES), [o.request for o in sent])
          self.assertTrue(all(o.wind_down == 0 for o in sent[:A.SWING_FRAMES]))
          # EPS torque at the ceiling: wound down for EPS_HOLD_FRAMES frames with the torque staying near the ceiling, and
          # for HOLD_FRAMES when it is EPS_SWING_DROP or more under it right after
          for quiet_eps, frames in ((-1300., A.EPS_HOLD_FRAMES), (-1100., A.HOLD_FRAMES), (100., A.HOLD_FRAMES)):
            sent = self._spike(feel, eps=-A.LTA_MAX_MEAS_TORQUE, via_observe=via_observe, quiet_eps=quiet_eps)
            self.assertEqual([(True, 0)] * frames + [(True, 100)] * (20 - frames), [(o.request, o.wind_down) for o in sent])

  def test_a_spike_between_two_updates_narrows_the_hard_bound(self):
    # the firm hard bound follows the same windows: with the target 6 deg from the wheel, a firm sample that only observe()
    # saw drops the request at the next update, as one seen by the update does (the panda would refuse the frame)
    for via_observe in (True, False):
      for feel in (False, True):
        r = held_off_the_line(feel, 20.)
        if via_observe:
          r.rule.observe(-A.DRIVER_FIRM, 0.)
          out = r.step()
        else:
          out = r.step(driver=-A.DRIVER_FIRM)
        self.assertEqual((0., False, 0), tuple(out), (via_observe, feel))

  def test_a_swing_seen_half_by_observe(self):
    # +firm seen only between two updates, -firm seen by an update four frames later: a swing, firm for SWING_FRAMES
    r = Rig(torque_feel=False)
    r.follow(60, driver=20.)
    r.rule.observe(A.DRIVER_FIRM, 0.)
    sent = [r.follow()]
    sent += [r.follow() for _ in range(3)]
    sent.append(r.follow(driver=-A.DRIVER_FIRM))
    sent += [r.follow(driver=20.) for _ in range(20)]
    wound_down = [o.wind_down == 0 for o in sent]
    # firm for as long as the +firm observation is in the window: SWING_FRAMES updates from the first that knew of it
    self.assertEqual([True] * A.SWING_FRAMES + [False] * (len(sent) - A.SWING_FRAMES), wound_down)
    self.assertTrue(all(o.request for o in sent))

  # *** a firm hand and the tracking window ***

  def test_firm_in_an_instant_far_from_the_target_releases_at_once(self):
    # the panda may count the driver as firm from one sample at 150 (a swing completes with a sample it has and we do
    # not), and then allows 4 deg. With the target further than TRACK_HARD_FIRM from the wheel the frame does not go out
    for feel in (False, True):
      for v in (5., 20., 33.):
        for driver in (A.DRIVER_FIRM, -160., 499.):
          with self.subTest(torque_feel=feel, v=v, driver=driver):
            r = held_off_the_line(feel, v)
            r.step(A.SWING_FRAMES, driver=20.)  # a light hand first: the samples before the firm one are not zeros
            self.assertAlmostEqual(A.TRACK_ERROR_MAX, r.rule.last_angle)
            out = r.step(driver=driver)
            self.assertEqual((0., False, 0), tuple(out))
            for i in range(A.RELEASE_FRAMES - 1):
              self.assertFalse(r.step(driver=20.).request, i)
            self.assertTrue(r.step().request)
    # one unit under firm: the window is nearly at its narrowest, the target comes in at the allowed rate, the request stays
    r = held_off_the_line(True, 5.)
    for i in range(20):
      out = r.step(driver=A.DRIVER_FIRM - 1)
      self.assertTrue(out.request, i)
    self.assertAlmostEqual(A.track_error_max(A.DRIVER_FIRM - 1), out.angle)

  def test_firm_in_an_instant_near_the_target_keeps_the_request(self):
    # the target within TRACK_HARD_FIRM of the wheel: the request stays. Comma's rule winds the force down for as long as
    # the hand counts as firm, the torque-like rule keeps it
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      r.step(200, v=20., desired=3.2)  # the wheel stays at 0
      self.assertAlmostEqual(3.2, r.rule.last_angle)
      sent = [r.step(driver=A.DRIVER_FIRM)] + [r.step(driver=20.) for _ in range(A.HOLD_FRAMES + 3)]
      self.assertTrue(all(o.request for o in sent))
      self.assertTrue(all(abs(o.angle) <= A.TRACK_HARD_FIRM for o in sent))
      want = [100 if feel else 0] * A.HOLD_FRAMES + [100] * 4
      self.assertEqual(want, [o.wind_down for o in sent])

  def test_hard_bound_is_the_firm_one_for_hold_frames(self):
    # the hard bound is TRACK_HARD_FIRM for exactly HOLD_FRAMES frames, the firm sample's own frame included: a wheel
    # that then moves 1 deg away from the target in a frame at 30 m/s (0.34 deg per frame allowed) leaves the target more
    # than 3.5 deg out: released inside the hold, sent after it (the panda no longer has the firm sample)
    for frames_after, released in ((0, True), (3, True), (A.HOLD_FRAMES - 2, True), (A.HOLD_FRAMES - 1, False),
                                   (A.HOLD_FRAMES + 5, False)):
      with self.subTest(frames_after=frames_after):
        r = Rig(torque_feel=True)
        r.step(200, v=30., desired=3.)  # the wheel stays at 0, the target 3 deg from it
        r.step(driver=A.DRIVER_FIRM)
        out = r.step(frames_after, driver=20.) if frames_after else None
        self.assertTrue(out is None or out.request)
        out = r.step(measured=-1., driver=20.)
        self.assertEqual(not released, out.request)

  def test_firm_hand_narrows_gradually(self):
    # the hand comes on over 0.2 s, as hands do: the taper between pressed and firm brings the target in without a release
    for v in (5., 30.):
      r = held_off_the_line(True, v)
      for i in range(11):
        driver = A.DRIVER_PRESSED + (A.DRIVER_FIRM - A.DRIVER_PRESSED) * i / 10
        out = r.step(driver=driver)
        self.assertTrue(out.request, (v, driver))
        self.assertLessEqual(abs(out.angle - r.measured), A.TRACK_HARD_MAX)
      self.assertLessEqual(abs(out.angle - r.measured), A.TRACK_HARD_FIRM)
      self.assertAlmostEqual(A.TRACK_ERROR_FIRM, r.step(20).angle)

  def test_firm_hand_that_comes_on_fast_at_speed_releases(self):
    # the price of "firm from the first sample", pinned: at 30 m/s the target may come in only 0.34 deg per frame, so it
    # needs 8 frames (160 ms) from the window's edge to inside TRACK_HARD_FIRM. A hand that goes from pressed to firm in
    # 0.1 s with the target at the window's edge is firm before that: the request goes off for 0.5 s
    r = held_off_the_line(True, 30.)
    step = get_max_angle_delta_vm(30., r.rule.VM, r.rule.limits)
    self.assertGreater((A.TRACK_ERROR_MAX - A.TRACK_HARD_FIRM) / step, 5)
    sent = [r.step(driver=A.DRIVER_PRESSED + 10. * i) for i in range(1, 6)]
    self.assertEqual([True] * 4 + [False], [o.request for o in sent])

  def test_window_taper_holds_for_a_second(self):
    # the window is tapered by the largest driver torque of the last TAPER_FRAMES frames: narrow at once, and wide again
    # only after the hand has been lighter for a second (then the target moves out at the allowed rate)
    r = held_off_the_line(True, 5.)
    narrow = A.track_error_max(A.DRIVER_FIRM - 1)
    self.assertAlmostEqual(narrow, r.step(30, driver=A.DRIVER_FIRM - 1).angle)
    for i in range(A.TAPER_FRAMES - 1):
      out = r.step(driver=0.)
      self.assertEqual((True, 100), (out.request, out.wind_down))
      self.assertAlmostEqual(narrow, out.angle, msg=i)
    self.assertAlmostEqual(narrow + A.MAX_ANGLE_RATE, r.step().angle)
    self.assertAlmostEqual(A.TRACK_ERROR_MAX, r.step(5).angle)
    # a new larger torque narrows it in the same frame (the target then moves in at the allowed rate)
    out = r.step(driver=-140.)
    self.assertAlmostEqual(A.TRACK_ERROR_MAX - A.MAX_ANGLE_RATE, out.angle)
    self.assertAlmostEqual(A.track_error_max(140.), r.step(10).angle)
    # a smaller one does not widen it until the larger one is a second old
    self.assertAlmostEqual(A.track_error_max(140.), r.step(A.TAPER_FRAMES - 1, driver=110.).angle)
    self.assertAlmostEqual(A.track_error_max(110.), r.step(3).angle)

  def _noisy_hand(self, torque_feel: bool, v: float, spread: float, seed=1, frames=1500):
    """The review's finding-7 scenario: the wheel held off the line, a hand at 125 with sensor noise of +-spread."""
    rng = random.Random(seed)
    r = held_off_the_line(torque_feel, v)
    r.step(50, driver=-125.)
    return [r.step(driver=-125. + rng.uniform(-spread, spread)) for _ in range(frames)]

  def test_taper_holds_the_target_still_under_a_noisy_hand(self):
    # the review's finding 7: a hand at 125 with +-24 of noise (never firm), the wheel held off the line. On the raw sample
    # the target moved between 3.0 and 5.9 deg from the wheel, 0.3 to 0.7 deg per frame. With the largest torque of the
    # last second the window is the one of the noise's peaks: the target stays within 0.4 deg, the request stays
    for feel in (False, True):
      for v in (5., 30.):
        with self.subTest(torque_feel=feel, v=v):
          sent = self._noisy_hand(feel, v, 24.)
          self.assertTrue(all(o.request and o.wind_down == 100 for o in sent))
          angles = [o.angle for o in sent[A.TAPER_FRAMES:]]  # from when the noise's own peaks fill the last second
          self.assertLess(max(angles) - min(angles), 0.4)
          self.assertLess(max(angles), A.track_error_max(140.))
          steps = [abs(b - a) for a, b in zip(angles, angles[1:], strict=False)]
          self.assertLess(sum(steps) / len(steps), 0.01)

  def test_noisy_hand_that_touches_firm_keeps_the_request(self):
    # the same hand with +-25 or +-30 of noise: now and then a sample is at 150 or more, the hand counts as firm, and the
    # hard bound is TRACK_HARD_FIRM in that frame. The window was already that of the last second's peak, so the target is
    # inside the bound: the request stays for the whole minute, at any speed. (With a decaying peak the target was 3.6 to
    # 4.5 deg out between two peaks, and at 30 m/s, where it comes in only 0.34 deg per frame, the request went off 9
    # times a minute at +-25 and 31 times at +-30.)
    for feel in (False, True):
      for v in (5., 15., 30.):
        for spread in (25., 30.):
          with self.subTest(torque_feel=feel, v=v, spread=spread):
            sent = self._noisy_hand(feel, v, spread, frames=3000)
            self.assertEqual(0, sum(not o.request for o in sent))
            firm_frames = sum(o.wind_down == 0 for o in sent) if not feel else sum(o.angle <= A.TRACK_ERROR_FIRM + 1e-9 for o in sent)
            self.assertGreater(firm_frames, 100)  # it did touch firm

  def _hand_to_firm_and_back(self, torque_feel: bool, v: float, top: float, ease_to: float) -> list[A.AngleSteerOut]:
    """The wheel held off the line; the hand comes on from pressed to `top` over 0.4 s, holds 0.2 s, eases to `ease_to`
    over 0.1 s and stays there for 1.2 s."""
    r = held_off_the_line(torque_feel, v)
    hand = [A.DRIVER_PRESSED + (top - A.DRIVER_PRESSED) * i / 20 for i in range(21)] + [top] * 10
    hand += [top + (ease_to - top) * i / 5 for i in range(1, 6)] + [ease_to] * 60
    return [r.step(driver=d) for d in hand]

  def test_hand_to_firm_and_back_keeps_the_request(self):
    # a hand that comes on gently to firm, just over it or well over it, and eases again, with the wheel held off the
    # line: the request stays. (With a window that widened again inside the 8 frames firm_hand lasts, a hand that reached
    # 150-157 and eased to under 141 lost the request: the rule's own target stepped out past the firm hard bound.)
    for feel in (False, True):
      for v in (5., 30.):
        for top, ease_to in ((150., 130.), (155., 130.), (157., 130.), (150., 141.), (158., 130.), (200., 100.), (160., 20.)):
          with self.subTest(torque_feel=feel, v=v, top=top, ease_to=ease_to):
            sent = self._hand_to_firm_and_back(feel, v, top, ease_to)
            self.assertTrue(all(o.request for o in sent), [i for i, o in enumerate(sent) if not o.request][:1])

  def test_window_is_the_firm_one_while_the_hand_counts_as_firm(self):
    # a firm sample the taper never saw (it came between two STEERING_LTA frames): the window is TRACK_ERROR_FIRM for the
    # HOLD_FRAMES frames the hard bound is the firm one, and the taper's own again from the frame after
    r = Rig(torque_feel=True)
    r.step(200, v=5., desired=3.4)  # the wheel stays at 0, the target 3.4 deg from it: inside the firm hard bound
    self.assertAlmostEqual(3.4, r.rule.last_angle)
    r.rule.observe(A.DRIVER_FIRM, 0.)
    sent = [r.step() for _ in range(A.HOLD_FRAMES + 2)]
    self.assertTrue(all(o.request and o.wind_down == 100 for o in sent))
    self.assertEqual([A.TRACK_ERROR_FIRM] * A.HOLD_FRAMES + [3.4, 3.4], [round(o.angle, 9) for o in sent])
    self.assertEqual(0., max(r.rule.driver_recent))

  # *** a hand rule that winds the force down sends the wheel's own angle ***

  def test_commas_rule_under_a_firm_hand_the_target_is_the_wheel(self):
    # comma's rule, the wheel held 3 deg and more off openpilot's line. The hand comes on to firm over 0.2 s: the force is
    # wound down, and the target walks to the wheel's own angle at the allowed rate and stays there (with no force it
    # changes nothing for the EPS; an angle at the wheel is one the panda accepts whatever it holds as the last angle).
    # The hand eases: 160 ms later the force is back and the target walks out again FROM THE WHEEL, a rate step per frame
    for v in (5., 30.):
      with self.subTest(v=v):
        r = held_off_the_line(False, v)
        step = min(get_max_angle_delta_vm(v, r.rule.VM, r.rule.limits), A.MAX_ANGLE_RATE)
        for i in range(11):
          out = r.step(driver=A.DRIVER_PRESSED + (A.DRIVER_FIRM - A.DRIVER_PRESSED) * i / 10)
          self.assertTrue(out.request, i)
        self.assertEqual((True, 0), (out.request, out.wind_down))
        last = out.angle
        for i in range(40):
          out = r.step(driver=200.)
          self.assertEqual((True, 0), (out.request, out.wind_down), i)
          self.assertAlmostEqual(max(last - step, 0.), out.angle, msg=i)
          last = out.angle
        self.assertEqual(0., last)  # at the wheel
        sent = [r.step(driver=A.DRIVER_PRESSED) for _ in range(A.HOLD_FRAMES + 12)]
        self.assertTrue(all(o.request for o in sent))
        self.assertEqual([0] * (A.HOLD_FRAMES - 1) + [100] * 13, [o.wind_down for o in sent])
        self.assertTrue(all(o.angle == 0. for o in sent[:A.HOLD_FRAMES - 1]))
        for i, out in enumerate(sent[A.HOLD_FRAMES - 1:]):
          self.assertAlmostEqual(min((i + 1) * step, A.TRACK_ERROR_FIRM), out.angle, msg=i)  # no jump: from the wheel

  def test_torque_like_rule_under_a_firm_hand_keeps_the_target(self):
    # the torque-like rule does not wind down for the hand: the target stays at the firm window's edge, with full force
    r = held_off_the_line(True, 5.)
    for i in range(11):
      r.step(driver=A.DRIVER_PRESSED + (A.DRIVER_FIRM - A.DRIVER_PRESSED) * i / 10)
    for i in range(60):
      out = r.step(driver=200.)
      self.assertEqual((A.TRACK_ERROR_FIRM, True, 100), (round(out.angle, 9), out.request, out.wind_down), i)

  def test_eps_ceiling_wind_down_keeps_the_target(self):
    # the wind-down for the EPS torque ceiling is not a hand rule: the target stays where it is (the torque must come back)
    for feel in (False, True):
      r = held_off_the_line(feel, 5.)
      for i in range(30):
        out = r.step(eps=A.LTA_MAX_MEAS_TORQUE)
        self.assertEqual((A.TRACK_ERROR_MAX, True, 0), (out.angle, out.request, out.wind_down), i)

  def test_fallback_wind_down_sends_the_wheel(self):
    # the fallback's own wind-down (a firm hand after the latch, under the torque-like rule too) is a hand rule's: the
    # target walks to the wheel while the force is wound down, before the request goes off
    r = Rig(torque_feel=True)
    self._to_fallback(r)
    r.step(200, v=5., measured=0., desired=20., driver=0.)
    self.assertAlmostEqual(A.TRACK_ERROR_MAX, r.rule.last_angle)
    for i in range(11):
      r.step(driver=A.DRIVER_PRESSED + (A.DRIVER_FIRM - 1 - A.DRIVER_PRESSED) * i / 10, eps=900.)
    last = r.rule.last_angle
    for i in range(6):
      out = r.step(driver=200., eps=900.)
      self.assertEqual((True, 0), (out.request, out.wind_down), i)
      self.assertAlmostEqual(max(last - A.MAX_ANGLE_RATE, 0.), out.angle, msg=i)
      last = out.angle

  # *** swings ***

  def test_driver_torque_that_swings(self):
    for feel in (False, True):
      # far from the target the FIRST sample of the pair already drops the request (firm from the first sample)
      r = held_off_the_line(feel, 20.)
      self.assertFalse(r.step(driver=160.).request)
      # near the wheel the swing costs nothing but, under comma's rule, the wind-down for as long as the pair is in the
      # window: SWING_FRAMES from the first sample
      r = Rig(torque_feel=feel)
      r.follow(100, v=20., desired=1.)
      sent = [r.follow(driver=160.), r.follow(driver=-160.)] + [r.follow(driver=0.) for _ in range(A.SWING_FRAMES)]
      self.assertTrue(all(o.request for o in sent))
      want = [100] * len(sent) if feel else [0] * A.SWING_FRAMES + [100, 100]
      self.assertEqual(want, [o.wind_down for o in sent])

  def test_fallback_under_commas_rule_winds_down_on_a_swing(self):
    # the fallback rule winds down on the newest sample; the panda with comma's rule also on a swing still in its window
    r = Rig(torque_feel=False)
    self._to_fallback(r)
    r.follow(driver=160., eps=500.)
    r.follow(driver=-160.)
    self.assertFalse(r.rule.letgo)  # the EPS torque is not gone yet: the request stays
    out = r.follow(driver=0.)
    self.assertEqual((True, 0), (out.request, out.wind_down))

  def test_eps_torque_that_swings_is_over_the_ceiling(self):
    # a pothole: +2100 then -2200 of EPS torque, back to little. The panda wants the wind-down while both are in its window
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      r.follow(100)
      self.assertEqual(0, r.follow(eps=2100.).wind_down)
      self.assertEqual(0, r.follow(eps=-2200.).wind_down)
      for i in range(A.SWING_FRAMES - 2):
        self.assertEqual((True, 0), tuple(r.follow(eps=100.))[1:], i)
      self.assertEqual((True, 100), tuple(r.follow())[1:])

  def test_eps_torque_ceiling(self):
    r = Rig(torque_feel=True)
    self.assertEqual(100, r.step(20, eps=A.LTA_MAX_MEAS_TORQUE - 1).wind_down)  # just under it, for as long as it likes
    for eps in (A.LTA_MAX_MEAS_TORQUE, 2500., -A.LTA_MAX_MEAS_TORQUE):
      # from the first sample at the ceiling, for as long as it stays there
      for i in range(A.SWING_FRAMES + 2):
        self.assertEqual((True, 0), tuple(r.step(eps=eps))[1:], (eps, i))
      # and for EPS_HOLD_FRAMES frames from the last one: full force again on the frame after
      under = math.copysign(A.LTA_MAX_MEAS_TORQUE - 1, eps)
      sent = [r.step(eps=under).wind_down for _ in range(A.EPS_HOLD_FRAMES + 1)]
      self.assertEqual([0] * (A.EPS_HOLD_FRAMES - 1) + [100, 100], sent, eps)

  # *** the spring ***

  def test_spring(self):
    VM = VehicleModel(build()[1])
    for v in (3., 10., 20., 30.):
      self.assertEqual(0., A.spring_shift_target(A.DRIVER_DEADZONE, v, VM))
      self.assertEqual(0., A.spring_shift_target(-A.DRIVER_DEADZONE, v, VM))
      last = 0.
      for driver in range(A.DRIVER_DEADZONE + 1, 500, 7):
        up, down = A.spring_shift_target(driver, v, VM), A.spring_shift_target(-driver, v, VM)
        self.assertAlmostEqual(up, -down)
        self.assertGreaterEqual(up, last)  # never softer the harder the push
        self.assertLessEqual(up, (driver - A.DRIVER_DEADZONE) * A.SPRING_MAX_DEG_PER_UNIT + 1e-9)
        lat_accel = min((driver - A.DRIVER_DEADZONE) * A.SPRING_LAT_ACCEL_PER_UNIT, A.SPRING_MAX_LAT_ACCEL)
        self.assertLessEqual(up, math.degrees(VM.get_steer_from_curvature(lat_accel / v ** 2, v, 0.)) + 1e-9)
        last = up
    # the same hand force is a smaller angle the faster the car goes
    self.assertGreater(A.spring_shift_target(120, 15., VM) + 1e-9, A.spring_shift_target(120, 30., VM))

  def test_spring_moves_the_target_the_way_the_hand_pushes(self):
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      r.follow(50, desired=0.)
      self.assertAlmostEqual(0., r.measured)
      out = r.follow(200, driver=A.DRIVER_DEADZONE)
      self.assertAlmostEqual(0., out.angle)
      out = r.follow(1, driver=120)
      self.assertLessEqual(out.angle, A.SPRING_RATE * A.DT_LTA + 1e-9)  # it comes in at SPRING_RATE, not at once
      out = r.follow(200)
      want = A.spring_shift_target(120, r.v, r.rule.VM)
      self.assertGreater(want, 0.)
      self.assertAlmostEqual(want, out.angle, places=3)
      self.assertEqual((True, 100), (out.request, out.wind_down))
      out = r.follow(200, driver=-120)
      self.assertAlmostEqual(-want, out.angle, places=3)
      out = r.follow(200, driver=0)
      self.assertAlmostEqual(0., out.angle, places=3)  # and back to openpilot's line when the hand is off

  def test_spring_is_off_while_not_steering(self):
    r = Rig(engaged=False)
    out = r.step(50, lat_active=False, measured=3., desired=3., driver=140)
    self.assertAlmostEqual(3., out.angle)
    self.assertEqual(0., r.rule.shift)

  # *** the hand rules ***

  def test_torque_like_rule_keeps_the_force(self):
    r = Rig(torque_feel=True)
    r.follow(50)
    for driver in (A.DRIVER_FIRM, 300, -499):
      for i in range(100):
        out = r.follow(driver=driver)
        self.assertEqual((True, 100), (out.request, out.wind_down), (driver, i))
        self.assertLessEqual(abs(out.angle - r.measured), A.TRACK_ERROR_FIRM + 1e-9)
    self.assertFalse(r.rule.letgo or r.rule.fallback)

  def test_commas_rule_winds_down_while_firm(self):
    r = Rig(torque_feel=False)
    r.follow(50)
    self.assertEqual(100, r.follow(driver=A.DRIVER_FIRM - 1).wind_down)
    out = r.follow(driver=A.DRIVER_FIRM)
    self.assertEqual((True, 0), (out.request, out.wind_down))  # the request stays, the force goes
    for i in range(300):
      self.assertEqual((True, 0), tuple(r.follow(driver=-400))[1:], i)
    self.assertFalse(r.rule.letgo or r.rule.fallback)

  def test_commas_rule_returns_160_ms_after_the_hand_eases(self):
    # the review's finding 5: before, one firm sample took the force away until the hand had been under 80 for 0.5 s, and a
    # hand that kept resting on the wheel got none for good. Now the force is back HOLD_FRAMES frames (160 ms) after the
    # last sample at 150 or more, whatever the hand does below that, and a hand resting at 90-140 has full force
    self.assertAlmostEqual(0.16, A.HOLD_FRAMES * A.DT_LTA)
    for resting in (149, 140, 120, 90, 0, -140):
      with self.subTest(resting=resting):
        r = Rig(torque_feel=False)
        r.follow(50)
        r.follow(40, driver=200)
        sent = [r.follow(driver=resting).wind_down for _ in range(A.HOLD_FRAMES + 2)]
        self.assertEqual([0] * (A.HOLD_FRAMES - 1) + [100] * 3, sent)
        for i in range(500):
          out = r.follow()
          self.assertEqual((True, 100), (out.request, out.wind_down), i)

  def test_commas_rule_hovering_at_firm_does_not_flicker(self):
    # a hand that hovers around the firm level: every other sample is firm, the force stays wound down throughout
    r = Rig(torque_feel=False)
    r.follow(50)
    r.follow(driver=A.DRIVER_FIRM)
    for driver in [A.DRIVER_FIRM - 5, A.DRIVER_FIRM + 5] * 20:
      self.assertEqual((True, 0), tuple(r.follow(driver=driver))[1:])
    # down to one firm sample every HOLD_FRAMES frames
    for i in range(10 * A.HOLD_FRAMES):
      out = r.follow(driver=A.DRIVER_FIRM if i % A.HOLD_FRAMES == 0 else A.DRIVER_FIRM - 10)
      self.assertEqual((True, 0), (out.request, out.wind_down), i)

  # *** the fallback ***

  def _to_fallback(self, r):
    r.follow(50)
    r.follow(5, driver=A.DRIVER_PRESSED)
    self.assertFalse(r.rule.fallback)
    r.follow(fault=True)
    self.assertTrue(r.rule.fallback)
    r.follow(100, fault=False, driver=0)

  def test_fallback_latch(self):
    for feel in (False, True):
      # a fault with no hand on the wheel is not the hand rule's doing
      r = Rig(torque_feel=feel)
      r.follow(50)
      r.follow(5, fault=True)
      self.assertFalse(r.rule.fallback)
      # nor a fault while the EPS was not steering (it reports fault states while it starts up)
      r = Rig(torque_feel=feel, engaged=False)
      r.step(200, lat_active=False, driver=200)
      r.step(5, fault=True)
      self.assertFalse(r.rule.fallback)
      # nor a hand that came off more than a second before
      r = Rig(torque_feel=feel)
      r.follow(50)
      r.follow(5, driver=200)
      r.follow(A.HAND_RECENT_FRAMES, driver=0)
      r.follow(5, fault=True)
      self.assertFalse(r.rule.fallback)
      # a fault within a second of a pressed hand, while steering: latched, for good
      r = Rig(torque_feel=feel)
      self._to_fallback(r)
      r.follow(3000)
      self.assertTrue(r.rule.fallback)

  def test_fast_wheel_fault_does_not_latch_the_fallback(self):
    # the review's finding 8: this car's logged EPS faults all follow a fast wheel, and a fast wheel has a hand on it. A
    # fault that begins within RELEASE_FRAMES of the last fast frame is the fast wheel's: the hand rule stays as it is
    for feel in (False, True):
      for after, latches in ((1, False), (2, False), (A.RELEASE_FRAMES - 1, False), (A.RELEASE_FRAMES, True)):
        with self.subTest(torque_feel=feel, after=after):
          r = Rig(torque_feel=feel)
          r.follow(50)
          r.follow(5, driver=200)
          self.assertFalse(r.step(A.FAST_WHEEL_FRAMES, rate=120.).request)
          r.step(after - 1, rate=0.)
          r.step(rate=0., fault=True)  # the fault begins `after` frames after the last fast one
          self.assertEqual(latches, r.rule.fallback)
          # a fault that began inside that time and lasts beyond it (the EPS stays in 9 for 2 s) is still the same fault
          r.step(3 * A.RELEASE_FRAMES)
          self.assertEqual(latches, r.rule.fallback)
      # the same hand and the same fault without the fast wheel: latched
      r = Rig(torque_feel=feel)
      r.follow(50)
      r.follow(5, driver=200)
      r.step(A.FAST_WHEEL_FRAMES, rate=A.FAST_WHEEL_RATE - 1.)
      r.step(fault=True)
      self.assertTrue(r.rule.fallback)
      # a single fast frame is not a fast wheel (FAST_WHEEL_FRAMES): latched too
      r = Rig(torque_feel=feel)
      r.follow(50)
      r.follow(5, driver=200)
      r.step(rate=300.)
      r.step(rate=0., fault=True)
      self.assertTrue(r.rule.fallback)

  def test_fallback_lets_go_and_comes_back(self):
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      self._to_fallback(r)
      self.assertEqual((True, 100), tuple(r.follow(driver=A.DRIVER_FIRM - 1))[1:])
      # firm: wound down at once, the request off once the EPS torque is nearly gone
      out = r.follow(driver=A.DRIVER_FIRM, eps=800.)
      self.assertEqual((True, 0), (out.request, out.wind_down))
      out = r.follow(10, eps=300.)
      self.assertEqual((True, 0), (out.request, out.wind_down))
      out = r.follow(eps=A.LETGO_EPS_TORQUE - 1)
      self.assertEqual((False, 0), (out.request, out.wind_down))
      # it stays off while the hand is on, and until the hand has been off for a second
      self.assertFalse(r.follow(300, driver=A.LETGO_RETURN_TORQUE, eps=0.).request)
      for i in range(A.LETGO_RETURN_FRAMES - 1):
        self.assertFalse(r.follow(driver=A.LETGO_RETURN_TORQUE - 1).request, i)
      out = r.follow()
      self.assertEqual((True, 100), (out.request, out.wind_down))

      # an EPS torque that does not go away: off after LETGO_WIND_FRAMES
      for i in range(A.LETGO_WIND_FRAMES - 1):
        out = r.follow(driver=-A.DRIVER_FIRM, eps=900.)
        self.assertEqual((True, 0), (out.request, out.wind_down), i)
      self.assertFalse(r.follow().request)

      # a firm push that ends before the request went off: full force again, at once under the torque-like rule and when
      # comma's own hold is over under comma's
      r.follow(A.LETGO_RETURN_FRAMES + 5, driver=0, eps=0.)
      r.follow(5, driver=A.DRIVER_FIRM, eps=900.)
      sent = [r.follow(driver=A.DRIVER_FIRM - 1) for _ in range(A.HOLD_FRAMES)]
      self.assertTrue(all(o.request for o in sent))
      self.assertEqual([100] * A.HOLD_FRAMES if feel else [0] * (A.HOLD_FRAMES - 1) + [100], [o.wind_down for o in sent])

  # *** the watchdog on the EPS state ***

  def _steering(self, torque_feel=True, active_after=1) -> Rig:
    """Steering with an EPS that reports active `active_after` frames after the request was set (1 = at once)."""
    r = Rig(torque_feel=torque_feel)
    r.eps_state = STANDBY
    r.follow(active_after)
    r.eps_state = ACTIVE
    r.follow(50, desired=2.)
    assert r.rule.seen_active and r.rule.was_active and r.rule.request and r.rule.fruitless == 0
    return r

  def _unanswered_start(self, r: Rig, frames: int) -> list[bool]:
    """openpilot stops and starts steering again, and the EPS stays in standby: the request per frame from the first."""
    r.step(5, lat_active=False)
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True, eps_state=STANDBY)
    return [r.step().request for _ in range(frames)]

  def test_watchdog_first_start_waits_half_a_second(self):
    # armed from the first request of the drive. Before this EPS has been seen going active, standby under a full-force
    # request is given WATCHDOG_START_FRAMES frames (0.5 s), then the request goes off for RELEASE_FRAMES with the
    # wheel's angle and starts again from the wheel
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      sent = [r.step(desired=2., eps_state=STANDBY) for _ in range(A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES + 2)]
      want = [True] * A.WATCHDOG_START_FRAMES + [False] * A.RELEASE_FRAMES + [True] * 2
      self.assertEqual(want, [o.request for o in sent])
      self.assertTrue(all(o.angle == 0. and o.wind_down == 0 for o in sent[A.WATCHDOG_START_FRAMES:-2]))
      self.assertEqual((1, False, False), (r.rule.fruitless, r.rule.seen_active, r.rule.watchdog_off))
      # the EPS answers the second start: armed for the rest of the drive, and the count of fruitless tries is forgotten
      self.assertTrue(r.follow(30, eps_state=ACTIVE).request)
      self.assertEqual((0, True, False), (r.rule.fruitless, r.rule.seen_active, r.rule.watchdog_off))
      for _ in range(10):  # from now on it never stands down, however often the EPS goes to standby
        sent = [r.step(eps_state=STANDBY).request for _ in range(A.WATCHDOG_FRAMES + A.RELEASE_FRAMES)]
        self.assertEqual([True] * (A.WATCHDOG_FRAMES - 1) + [False] * A.RELEASE_FRAMES + [True], sent)
        r.step(20, eps_state=ACTIVE)
      self.assertFalse(r.rule.watchdog_off)

  def test_watchdog_stands_down_for_an_eps_that_never_reports_active(self):
    # what the first drive shows if this EPS does not report LTA_STATE 5 under a request but stays at 1: exactly
    # WATCHDOG_TRIES releases of 0.5 s, each after 0.5 s of request, in the first 3 s of the first steering of the drive.
    # Then the watchdog stands down for the drive and the request stays set whatever the EPS reports
    for feel in (False, True):
      r = Rig(torque_feel=feel)
      sent = [r.follow(desired=2., eps_state=STANDBY).request for _ in range(4000)]
      cycle = [True] * A.WATCHDOG_START_FRAMES + [False] * A.RELEASE_FRAMES
      self.assertEqual(cycle * A.WATCHDOG_TRIES, sent[:len(cycle) * A.WATCHDOG_TRIES])
      self.assertTrue(all(sent[len(cycle) * A.WATCHDOG_TRIES:]))
      self.assertEqual((True, False, A.WATCHDOG_TRIES), (r.rule.watchdog_off, r.rule.seen_active, r.rule.fruitless))
      # stood down is for the drive: a later "active" does not arm it again, and standby after it is not judged
      r.follow(50, eps_state=ACTIVE)
      self.assertTrue(all(r.follow(eps_state=STANDBY).request for _ in range(500)))
      self.assertTrue(r.rule.watchdog_off)
      # openpilot off and on does not start the count again either
      r.step(20, lat_active=False)
      r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
      self.assertTrue(all(r.follow().request for _ in range(500)))

  def test_watchdog_tries_are_counted_within_one_stretch_of_steering(self):
    # the releases that never saw the EPS active are counted within one stretch of openpilot steering: when openpilot
    # stops steering the count starts again. Three attempts of 1 s each in which the EPS never answers (every request
    # frame refused by the panda, say: openpilot's own guards end such a stretch after a second or two) cost one release
    # each and do NOT stand the watchdog down; the normal start after them is watched, and the EPS is seen active.
    # (Counted over the drive, three such attempts left the rest of the drive without the watchdog.)
    for attempts in (3, 10):
      r = Rig()
      for attempt in range(attempts):
        sent = [r.step(eps_state=STANDBY).request for _ in range(50)]
        self.assertEqual([True] * A.WATCHDOG_START_FRAMES + [False] * A.RELEASE_FRAMES, sent, attempt)
        self.assertEqual((1, False), (r.rule.fruitless, r.rule.watchdog_off))
        r.step(100, lat_active=False)
        self.assertEqual(0, r.rule.fruitless)
        r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
      self.assertTrue(r.follow(60, desired=2., eps_state=ACTIVE).request)
      self.assertEqual((True, False, 0), (r.rule.seen_active, r.rule.watchdog_off, r.rule.fruitless))
      sent = [r.step(eps_state=STANDBY).request for _ in range(A.WATCHDOG_FRAMES)]
      self.assertEqual([True] * (A.WATCHDOG_FRAMES - 1) + [False], sent)  # armed
    # one frame without openpilot steering is enough to start the count again (and is a new start: the idle frames)
    r = Rig()
    r.step(2 * (A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES), eps_state=STANDBY)
    self.assertEqual(2, r.rule.fruitless)
    r.step(lat_active=False)
    self.assertEqual(0, r.rule.fruitless)
    # within one stretch three in a row stand it down, however long the stretch: 2.5 s at the least
    r = Rig()
    sent = [r.step(eps_state=STANDBY).request for _ in range(A.WATCHDOG_TRIES * (A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES))]
    self.assertTrue(r.rule.watchdog_off)
    self.assertEqual(125, len(sent) - A.RELEASE_FRAMES)  # the frame of the third release: 2.5 s after the first request

  def test_watchdog_other_states_from_the_start_cost_nothing(self):
    # an EPS that reports neither active nor standby under a request (a state of its own in angle mode, or a fault state):
    # never released, and the watchdog does not stand down either
    for state in (0, 2, 3, 9, 25, 31):
      r = Rig()
      self.assertTrue(all(r.follow(desired=2., eps_state=state).request for _ in range(1500)), state)
      self.assertEqual((False, 0, False), (r.rule.watchdog_off, r.rule.fruitless, r.rule.seen_active))

  def test_watchdog_active_without_a_request_teaches_nothing(self):
    # "active" counts only under our own request
    r = Rig(engaged=False)
    r.step(200, lat_active=False, eps_state=ACTIVE)
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True)
    self.assertTrue(r.step().request)
    self.assertFalse(r.rule.seen_active or r.rule.was_active)
    sent = [r.step(eps_state=STANDBY).request for _ in range(A.WATCHDOG_START_FRAMES + 1)]
    self.assertEqual([True] * (A.WATCHDOG_START_FRAMES - 1) + [False, False], sent)  # judged as a first start

  def test_watchdog_standby_after_active(self):
    # the EPS was steering by our request and reports standby: after WATCHDOG_FRAMES frames the request goes off for
    # RELEASE_FRAMES with the wheel's angle, then starts again one step from the wheel
    for feel in (False, True):
      with self.subTest(torque_feel=feel):
        r = self._steering(feel)
        r.desired = r.measured + 4.  # openpilot wants to turn on: the target is away from the wheel
        r.step(100, v=30.)           # and the wheel does not follow (the frames are not arriving)
        self.assertGreater(r.rule.last_angle - r.measured, 3.9)
        r.eps_state = STANDBY
        for i in range(A.WATCHDOG_FRAMES - 1):
          self.assertEqual((True, 100), tuple(r.step())[1:], i)
        out = r.step()
        self.assertEqual((r.measured, False, 0), tuple(out))
        wheel = r.measured
        for i in range(A.RELEASE_FRAMES - 1):
          wheel -= 0.1  # the wheel drifts while released
          out = r.step(measured=wheel, desired=wheel + 4.)
          self.assertEqual((False, 0), (out.request, out.wind_down), i)
          self.assertAlmostEqual(wheel, out.angle)
        out = r.step()
        self.assertEqual((True, 100), (out.request, out.wind_down))
        self.assertAlmostEqual(wheel + get_max_angle_delta_vm(30., r.rule.VM, r.rule.limits), out.angle)  # from the wheel
        # the frames arrive again: active, no further release, and the wheel gets where openpilot wants it
        r.eps_state = ACTIVE
        for i in range(300):
          self.assertTrue(r.follow(desired=wheel + 4.).request, i)
        self.assertAlmostEqual(wheel + 4., r.measured)

  def test_watchdog_start_limit(self):
    # a start the EPS does not answer is given WATCHDOG_START_FRAMES, whatever its earlier starts took: nothing is learned
    for earlier in (1, 5, 12, 20, A.WATCHDOG_START_FRAMES - 1):
      with self.subTest(earlier=earlier):
        r = self._steering(active_after=earlier)
        sent = self._unanswered_start(r, A.WATCHDOG_START_FRAMES + 2)
        self.assertEqual([True] * A.WATCHDOG_START_FRAMES + [False, False], sent)
    # also after a start under a firm hand with comma's rule (3 s with the force wound down, the EPS in standby)
    r = self._steering(torque_feel=False)
    r.step(5, lat_active=False)
    r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True, eps_state=STANDBY)
    for i in range(150):
      self.assertEqual((True, 0), tuple(r.follow(driver=200))[1:], i)
    r.follow(A.HOLD_FRAMES + 20, driver=0)
    self.assertTrue(r.rule.request)
    r.follow(50, eps_state=ACTIVE)
    sent = self._unanswered_start(r, A.WATCHDOG_START_FRAMES + 1)
    self.assertEqual([True] * A.WATCHDOG_START_FRAMES + [False], sent)

  def test_watchdog_never_cuts_off_a_start_inside_half_a_second(self):
    # standby for a few frames after the request is set, on an EPS that takes anything up to just under
    # WATCHDOG_START_FRAMES frames to go active, the same every time or different from start to start: never released,
    # on the first start of the drive or any later one. (With a limit learned from the fastest start seen, a start of
    # 5 frames made a later one of 12 or 20 be cut off at 10, again at every retry.)
    for starts in ((1,) * 6, (5,) * 6, (12,) * 6, (20,) * 6, (24,) * 6, (5, 12), (5, 20), (12, 20), (20, 5, 12), (3, 12, 12, 12),
                   (24, 1, 24, 2, 23)):
      with self.subTest(starts=starts):
        r = Rig()
        for answered_after in starts:
          r.step(5, lat_active=False)
          r.step(A.ENGAGE_IDLE_FRAMES, lat_active=True, eps_state=STANDBY)
          sent = [r.step().request for _ in range(answered_after)]
          self.assertTrue(all(sent), answered_after)
          self.assertTrue(r.step(30, eps_state=ACTIVE).request)
        self.assertEqual((0, False), (r.rule.fruitless, r.rule.watchdog_off))

  def test_watchdog_with_a_start_slower_than_half_a_second(self):
    # NOT known of this EPS, and to be read off the first drive's log (frames from the first request to LTA_STATE 5): an
    # EPS that needs more than WATCHDOG_START_FRAMES full-force frames to report active. Pinned, so the limit is a known
    # one: every such start is given up at 0.5 s and tried again 0.5 s later. If the EPS has never been seen active in
    # this drive, three in a row stand the watchdog down and the car then steers; if it HAS been seen active (a start
    # that was quicker), it goes on for as long as the EPS is that slow: the request set half of the time, never answered
    slow = A.WATCHDOG_START_FRAMES + 5

    def answers(sent):  # active once the request has been set for `slow` frames in a row
      return ACTIVE if len(sent) >= slow and all(sent[-slow:]) else STANDBY

    r = Rig()
    sent: list[bool] = []
    for _ in range(400):
      sent.append(r.step(eps_state=answers(sent)).request)
    self.assertTrue(r.rule.watchdog_off)
    self.assertEqual(A.WATCHDOG_TRIES * A.RELEASE_FRAMES, sum(not on for on in sent))
    r = self._steering()
    sent = []
    for _ in range(1000):
      sent.append(r.step(eps_state=answers(sent)).request)
    self.assertFalse(r.rule.watchdog_off)
    self.assertFalse(any(all(sent[k:k + slow]) for k in range(len(sent) - slow)))
    self.assertTrue(0.45 < sum(sent) / len(sent) < 0.55)

  def test_watchdog_does_not_judge_wound_down_frames(self):
    # what this EPS reports while its force is wound down is not known: standby there is not counted, under comma's rule
    # with a firm hand and under either rule with the EPS torque at its ceiling
    r = self._steering(torque_feel=False)
    for i in range(300):
      out = r.follow(driver=200, eps_state=STANDBY)
      self.assertEqual((True, 0), (out.request, out.wind_down), i)
    self.assertEqual(0, r.rule.standby_frames)
    for feel in (False, True):
      r = self._steering(torque_feel=feel)
      for i in range(300):
        out = r.follow(eps=A.LTA_MAX_MEAS_TORQUE, eps_state=STANDBY)
        self.assertEqual((True, 0), (out.request, out.wind_down), i)
    # with the force back the count starts from nothing: WATCHDOG_FRAMES full-force frames in standby
    self.assertEqual(0, r.rule.standby_frames)
    sent = [r.follow(eps=A.LTA_MAX_MEAS_TORQUE - 1) for _ in range(A.EPS_HOLD_FRAMES - 1 + A.WATCHDOG_FRAMES + 1)]
    self.assertEqual([0] * (A.EPS_HOLD_FRAMES - 1) + [100] * A.WATCHDOG_FRAMES + [0], [o.wind_down for o in sent])
    self.assertEqual([True] * (len(sent) - 1) + [False], [o.request for o in sent])

  def test_watchdog_a_wound_down_frame_clears_the_count(self):
    # standby is counted over full-force frames IN A ROW: eight of them (the ninth is answered on the first frame of the
    # hand), a firm hand for a second (comma's rule, wound down), and it takes WATCHDOG_FRAMES again
    r = self._steering(torque_feel=False)
    self.assertTrue(r.follow(A.WATCHDOG_FRAMES - 2, eps_state=STANDBY).request)
    self.assertEqual(A.WATCHDOG_FRAMES - 2, r.rule.standby_frames)
    for i in range(50):
      out = r.follow(driver=200)
      self.assertEqual((True, 0), (out.request, out.wind_down), i)
    self.assertEqual(0, r.rule.standby_frames)
    sent = [r.follow(driver=0) for _ in range(A.HOLD_FRAMES - 1 + A.WATCHDOG_FRAMES + 1)]
    self.assertEqual([0] * (A.HOLD_FRAMES - 1) + [100] * A.WATCHDOG_FRAMES + [0], [o.wind_down for o in sent])
    self.assertEqual([True] * (len(sent) - 1) + [False], [o.request for o in sent])

  def test_watchdog_a_torque_sawing_at_the_ceiling_never_collects_a_count(self):
    # a long curve at the torque ceiling: three frames wound down, three with full force, again and again. Whatever this
    # EPS reports around its wind-downs (here: standby throughout, the worst it could do), the full-force frames in
    # standby never add up across the wound-down ones, and the request stays. (When wound-down frames did not clear the
    # count, this lost the request for 0.5 s after 0.36 s of such a curve, and again and again.)
    saw = (1500., 1470., 1440., 1410., 1440., 1470.)
    for feel in (False, True):
      r = self._steering(torque_feel=feel)
      for i in range(1200):
        out = r.follow(eps=saw[i % 6], eps_state=STANDBY)
        self.assertTrue(out.request, i)
        self.assertLessEqual(r.rule.standby_frames, 6 - A.EPS_HOLD_FRAMES)

  def test_watchdog_not_on_fault_states(self):
    # anything that is neither active nor standby (the EPS's fault and start-up states) is the fault handling's business
    for state in (0, 3, 9, 11, 17, 21, 25, 2, 31):
      r = self._steering()
      for i in range(200):
        self.assertTrue(r.step(eps_state=state).request, (state, i))
      # and it interrupts a standby count
      r.step(A.WATCHDOG_FRAMES - 1, eps_state=STANDBY)
      r.step(eps_state=state)
      sent = [r.step(eps_state=STANDBY).request for _ in range(A.WATCHDOG_FRAMES)]
      self.assertEqual([True] * (A.WATCHDOG_FRAMES - 1) + [False], sent, state)

  def test_watchdog_off_without_the_eps_state(self):
    r = self._steering()
    for i in range(500):
      self.assertTrue(r.step(eps_state=None).request, i)
    # a caller that leaves the argument out is the same
    r = Rig()
    for _ in range(500):
      out = r.rule.update(True, 0., 0., 0., 20., 0., 0., False)
      self.assertTrue(out.request)
    self.assertFalse(r.rule.watchdog_off)

  def test_watchdog_active_again_ends_the_count(self):
    r = self._steering()
    for _ in range(20):
      r.step(A.WATCHDOG_FRAMES - 1, eps_state=STANDBY)
      self.assertTrue(r.step(eps_state=ACTIVE).request)
    self.assertTrue(r.rule.request)

  def test_watchdog_with_an_eps_that_goes_to_standby_for_good(self):
    # an EPS that has reported active in this drive and then reports standby under the request for good (while it is in
    # fact steering, or for a reason of its own): off after WATCHDOG_FRAMES, and from then on the request is set for
    # WATCHDOG_START_FRAMES and off for RELEASE_FRAMES, half of the time, for as long as that lasts. The watchdog does
    # not give up once it has seen active, and each release is a line in the log
    r = self._steering()
    sent = [r.step(eps_state=STANDBY).request for _ in range(50 * 20)]
    first_off = sent.index(False)
    self.assertEqual(A.WATCHDOG_FRAMES - 1, first_off)
    period = A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES
    cycle = [False] * A.RELEASE_FRAMES + [True] * A.WATCHDOG_START_FRAMES
    for k in range(first_off, len(sent) - period, period):
      self.assertEqual(cycle, sent[k:k + period], k)
    self.assertFalse(r.rule.watchdog_off)

  # *** values that are not numbers ***

  def test_not_a_number_in_each_input(self):
    # any of the six numbers not finite, on a rule that was steering and had seen nothing wrong before (each case on a
    # rule of its own: one case's release must not carry the next): no request in that frame, a finite angle (the wheel's,
    # or the last one sent when the wheel's angle is the bad value), nothing of it kept, and the request back after
    # exactly RELEASE_FRAMES frames of good values
    for feel in (False, True):
      for name in NUMBER_INPUTS:
        for bad in NOT_NUMBERS:
          with self.subTest(torque_feel=feel, name=name, bad=bad):
            r = Rig(torque_feel=feel)
            r.follow(60, v=20., desired=2., driver=30., eps=200.)
            self.assertEqual((2., True, 100), tuple(r.step()))
            good = getattr(r, name)
            out = r.step(**{name: bad})
            self.assertEqual((2., False, 0), tuple(out))
            self.assertTrue(r.state_is_finite())
            setattr(r, name, good)
            for i in range(A.RELEASE_FRAMES - 1):
              out = r.step()
              self.assertEqual((2., False, 0), tuple(out), i)
            for i in range(50):
              self.assertEqual((2., True, 100), tuple(r.step()), i)
            self.assertTrue(r.state_is_finite())
            self.assertAlmostEqual(30., r.rule.driver_filter.x, delta=0.5 if name != "driver" else 6.)

  def test_not_a_number_on_the_first_frame_and_for_long(self):
    for name in NUMBER_INPUTS:
      for bad in NOT_NUMBERS:
        with self.subTest(name=name, bad=bad):
          r = Rig(engaged=False)
          setattr(r, name, bad)
          for i in range(200):
            out = r.step()
            self.assertEqual((0., False, 0), tuple(out), i)  # the wheel at 0, or the last angle sent, which is 0
          self.assertTrue(r.state_is_finite())
          setattr(r, name, 0. if name != "v" else 20.)
          sent = [r.step().request for _ in range(A.RELEASE_FRAMES + 1)]
          self.assertEqual([False] * (A.RELEASE_FRAMES - 1) + [True, True], sent)

  def test_not_a_number_is_not_a_hand(self):
    # a driver torque that is not a number is not kept as a torque: it does not count as a firm or a hard hand afterwards
    # (comma's rule would hold the force off for 160 ms more, the hard hand the request for 0.3 s), and the taper and the
    # spring have nothing of it
    for bad in NOT_NUMBERS:
      r = Rig(torque_feel=False)
      r.follow(60, desired=2.)
      r.step(driver=bad)
      self.assertFalse(A.firm_hand(r.rule.driver_samples) or A.hard_hand(r.rule.driver_samples))
      self.assertEqual((0., 0.), (max(r.rule.driver_recent), r.rule.driver_filter.x))
      r.step(A.RELEASE_FRAMES - 1, driver=0.)
      self.assertEqual((2., True, 100), tuple(r.step()))
      # the same for the EPS torque and the ceiling
      r.step(eps=bad)
      self.assertFalse(A.eps_over(r.rule.eps_samples))

  def test_not_a_number_through_observe(self):
    # a control frame between two STEERING_LTA frames shows a torque that is not a number: the same release at the next
    # update, once, and nothing kept
    for feel in (False, True):
      for bad in NOT_NUMBERS:
        for args in ((bad, 0.), (0., bad), (bad, bad)):
          with self.subTest(torque_feel=feel, args=args):
            r = Rig(torque_feel=feel)
            r.follow(60, desired=2.)
            r.rule.observe(*args)
            self.assertFalse(r.rule.numbers_ok)
            out = r.step()
            self.assertEqual((2., False, 0), tuple(out))
            self.assertTrue(r.rule.numbers_ok)
            self.assertTrue(r.state_is_finite())
            self.assertFalse(A.firm_hand(r.rule.driver_samples) or A.eps_over(r.rule.eps_samples))
            sent = [r.step().request for _ in range(A.RELEASE_FRAMES + 1)]
            self.assertEqual([False] * (A.RELEASE_FRAMES - 1) + [True, True], sent)

  def test_not_a_number_does_not_arm_or_trip_the_watchdog(self):
    r = self._steering()
    r.step(A.WATCHDOG_FRAMES - 2, eps_state=STANDBY)
    out = r.step(desired=float("nan"))
    self.assertFalse(out.request)
    r.desired = r.measured
    sent = [r.step().request for _ in range(A.RELEASE_FRAMES + A.WATCHDOG_START_FRAMES)]
    # released for the bad value, then a fresh count from the new start, which is given WATCHDOG_START_FRAMES
    self.assertEqual([False] * (A.RELEASE_FRAMES - 1) + [True] * A.WATCHDOG_START_FRAMES + [False], sent)

  def test_very_large_numbers(self):
    # finite but absurd values are numbers: a huge desired angle is a far target (as for comma's own limiter), a huge
    # wheel angle is outside the window, a huge rate is a fast wheel, a huge torque a hard hand or the ceiling
    r = Rig()
    r.follow(60, desired=2.)
    out = r.step(desired=1e308)
    self.assertTrue(out.request)
    self.assertAlmostEqual(2. + get_max_angle_delta_vm(20., r.rule.VM, r.rule.limits), out.angle)
    self.assertEqual((A.STEER_ANGLE_MAX, False, 0), tuple(r.step(measured=1e308)))
    self.assertEqual((-A.STEER_ANGLE_MAX, False, 0), tuple(r.step(measured=-1e308)))
    for kw in (dict(driver=1e308), dict(driver=0., eps=1e308), dict(eps=0., rate=-1e308)):
      out = r.step(measured=2., desired=2., **kw)
      self.assertFalse(out.request and out.wind_down == 100, kw)
      self.assertEqual(2., out.angle)


class Car:
  """A real Highlander CarInterface with its CAN inputs as attributes."""

  def __init__(self, settings=None):
    CarInterface, CP, CP_SP = build(settings=settings)
    self.CI = CarInterface(CP, CP_SP)
    self.packer = CANPacker(DBC)
    self.t = 1_000_000_000  # ns
    self.angle = 0.
    self.rate = 0.
    self.driver = 0
    self.eps_raw = 0
    self.v = 20.
    self.lta_state = ACTIVE  # EPS_STATUS.LTA_STATE (a test sets another); LKA_STATE stays at standby
    for _ in range(4):  # the first frames only fill the parser
      self.step(lat_active=False)
    self.frame = 0

  def step(self, lat_active=True, desired=0., torque=0.):
    self.t += int(DT_CTRL * 1e9)
    car = [
      self.packer.make_can_msg("STEER_ANGLE_SENSOR", 0, {"STEER_ANGLE": self.angle, "STEER_RATE": self.rate}),
      self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": self.angle, "STEER_TORQUE_EPS": self.eps_raw,
                                                          "STEER_TORQUE_DRIVER": self.driver}),
      self.packer.make_can_msg("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.v * 3.6 for w in ("FL", "FR", "RL", "RR")}),
      self.packer.make_can_msg("EPS_STATUS", 0, {"LKA_STATE": STANDBY, "LTA_STATE": self.lta_state}),
    ]
    self.CI.update([(self.t, car)])
    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = float(desired)
    CC.actuators.torque = float(torque)
    out, msgs = self.CI.apply(CC.as_reader(), structs.CarControlSP(), self.t)
    self.frame = getattr(self, "frame", 0) + 1
    lka = [(bool(d[0] & 1), int.from_bytes(d[1:3], "big", signed=True)) for a, d, _ in msgs if a == STEERING_LKA]
    lta = [(bool(d[0] & 1), bool(d[3] & 2), int.from_bytes(d[1:3], "big", signed=True) * ANGLE_UNIT, d[5], d[3] >> 4 & 3)
           for a, d, _ in msgs if a == STEERING_LTA]  # SETME_X3 is 29|2: byte 3, bits 5-4
    return lka, lta, out

  def lta_frames(self, n, **kw):
    """The next n STEERING_LTA frames (two control frames each)."""
    sent = []
    while len(sent) < n:
      sent += self.step(**kw)[1]
    return sent


class TestCarController(unittest.TestCase):
  def test_switch_off_is_the_torque_car(self):
    car = Car()
    self.assertIsNone(car.CI.CC.angle_steer)
    seen = []
    for _ in range(40):
      lka, lta, _ = car.step(torque=0.5, desired=30.)
      self.assertEqual(1, len(lka))
      seen += lta
    self.assertTrue(lka[0][0])
    self.assertGreater(lka[0][1], 0)
    self.assertEqual(20, len(seen))
    for req, req2, angle, wind_down, setme_x3 in seen:
      self.assertEqual((False, False, 0., 0, 3), (req, req2, angle, wind_down, setme_x3))  # today's idle frame

  def test_frames(self):
    for settings in (ON, FEEL):
      car = Car(settings)
      self.assertEqual(settings is FEEL, car.CI.CC.angle_steer.torque_feel)
      lta_all = []
      for i in range(100):
        lka, lta, out = car.step(torque=0.7, desired=3.)
        self.assertEqual([(False, 0)], lka, i)  # never any LKA actuation
        self.assertEqual(1 if i % 2 == 0 else 0, len(lta), i)  # 50 Hz
        if lta:
          car.angle = round(lta[0][2], 1)  # the wheel follows
          lta_all += lta
      # the first frames after openpilot starts steering are idle frames with the wheel's angle
      self.assertEqual([False] * A.ENGAGE_IDLE_FRAMES + [True], [f[0] for f in lta_all[:A.ENGAGE_IDLE_FRAMES + 1]])
      self.assertTrue(all(f[2] == 0. and f[3] == 0 for f in lta_all[:A.ENGAGE_IDLE_FRAMES]))
      req, req2, angle, wind_down, setme_x3 = lta_all[-1]
      self.assertEqual((True, True, 100, 1), (req, req2, wind_down, setme_x3))
      self.assertAlmostEqual(3., angle, delta=ANGLE_UNIT)
      self.assertAlmostEqual(angle, out.steeringAngleDeg, delta=ANGLE_UNIT)
      # request and request 2 always agree, the wind-down is 0 or 100 and 0 without a request
      for req, req2, _, wind_down, _ in lta_all:
        self.assertEqual(req, req2)
        self.assertIn(wind_down, (0, 100))
        self.assertTrue(req or wind_down == 0)

      # openpilot stops steering: request off in the same frame, the angle is the wheel's
      car.angle = 2.5
      lta = []
      while not lta:
        _, lta, _ = car.step(lat_active=False, desired=40.)
      self.assertEqual((False, False, 0), (lta[0][0], lta[0][1], lta[0][3]))
      self.assertAlmostEqual(2.5, lta[0][2], delta=ANGLE_UNIT)

  def test_driver_at_500_is_a_release(self):
    for settings in (ON, FEEL):
      car = Car(settings)
      self.assertTrue(car.lta_frames(20)[-1][0])
      # one sensor sample at 500, seen on the control frame of a STEERING_LTA: no request for SWING_FRAMES frames (0.3 s)
      car.driver = MAX_USER_TORQUE
      sent = car.lta_frames(1)
      car.driver = 0
      sent += car.lta_frames(A.SWING_FRAMES + 2)
      self.assertEqual([False] * A.SWING_FRAMES + [True] * 3, [f[0] for f in sent])
      self.assertTrue(all(f[3] == 0 for f in sent[:A.SWING_FRAMES]))
      # 499 is not
      car.driver = MAX_USER_TORQUE - 1
      self.assertTrue(all(f[0] for f in car.lta_frames(20)))

  def test_reads_the_eps_angle(self):
    # the rules compare with the EPS's own angle (STEER_TORQUE_SENSOR), whatever the other sensor says
    car = Car(ON)
    car.angle = 7.
    car.step(lat_active=False)
    self.assertAlmostEqual(7., car.CI.CS.torque_sensor_angle_deg, delta=ANGLE_UNIT)

  def test_shows_the_rules_every_control_frame(self):
    # observe() on the control frames without a STEERING_LTA, update() on the others: the windows get one entry per
    # control frame, and a torque sample that lasts one control frame between two STEERING_LTA frames is in them
    car = Car(ON)
    rule = car.CI.CC.angle_steer
    car.lta_frames(30)
    self.assertEqual(A.SWING_FRAMES * A.OBSERVATIONS, len(rule.driver_samples))
    for i in range(40):
      car.driver = 10 + i
      car.eps_raw = 100 + i
      car.step()
    self.assertEqual([10. + i for i in range(40)][-len(rule.driver_samples):], list(rule.driver_samples))
    scale = car.CI.CS.eps_torque_scale
    for want, got in zip([(100 + i) * scale for i in range(40)][-len(rule.eps_samples):], rule.eps_samples, strict=True):
      self.assertAlmostEqual(want, got, places=3)

    for settings, wound_down in ((ON, True), (FEEL, False)):
      car = Car(settings)
      self.assertEqual((True, 100), car.lta_frames(30)[-1][::3])  # the last control frame carried a STEERING_LTA
      car.driver = 200
      self.assertEqual([], car.step()[1])  # the next carries none: the firm sample exists on this control frame only
      car.driver = 0
      sent = car.lta_frames(A.HOLD_FRAMES + 2)
      self.assertTrue(all(f[0] for f in sent))
      self.assertEqual([0 if wound_down else 100] * A.HOLD_FRAMES + [100] * 2, [f[3] for f in sent])

  def test_hands_the_eps_state_to_the_watchdog(self):
    for settings in (ON, FEEL):
      car = Car(settings)
      rule = car.CI.CC.angle_steer
      self.assertTrue(all(f[0] for f in car.lta_frames(60)[A.ENGAGE_IDLE_FRAMES:]))
      self.assertEqual(ACTIVE, car.CI.CS.eps_lta_state)
      self.assertTrue(rule.seen_active)
      # standby: off after WATCHDOG_FRAMES frames, back after RELEASE_FRAMES
      car.lta_state = STANDBY
      sent = [f[0] for f in car.lta_frames(A.WATCHDOG_FRAMES + A.RELEASE_FRAMES + 1)]
      self.assertEqual([True] * (A.WATCHDOG_FRAMES - 1) + [False] * A.RELEASE_FRAMES + [True, True], sent)
      self.assertEqual(STANDBY, car.CI.CS.eps_lta_state)
      # an EPS fault state on LTA_STATE is a steering fault for openpilot, and not the watchdog's
      car.lta_state = 25
      car.step()
      self.assertTrue(car.CI.CS.out.steerFaultTemporary)

      # a car whose EPS never reports active: three tries in the first 3 s of steering, then the watchdog stands down
      car = Car(settings)
      car.lta_state = STANDBY
      sent = [f[0] for f in car.lta_frames(400)][A.ENGAGE_IDLE_FRAMES:]
      self.assertEqual(A.WATCHDOG_TRIES * A.RELEASE_FRAMES, sum(not on for on in sent))
      self.assertTrue(all(sent[A.WATCHDOG_TRIES * (A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES):]))
      self.assertTrue(car.CI.CC.angle_steer.watchdog_off)

  def test_switch_off_does_not_read_the_eps_lta_state(self):
    # the torque car (switch off) does not read EPS_STATUS.LTA_STATE: the value stays where it started
    car = Car()
    car.lta_state = ACTIVE
    for _ in range(10):
      car.step()
    self.assertEqual(0, car.CI.CS.eps_lta_state)


if __name__ == "__main__":
  unittest.main()
