#!/usr/bin/env python3
from opendbc.testing import parameterized_class
import numpy as np
import random
import unittest
import itertools

from opendbc.car.toyota.values import ToyotaSafetyFlags
from opendbc.sunnypilot.car.toyota.brake_hold import RES_PCM_FRAMES
from opendbc.sunnypilot.car.toyota.torque_cap import torque_cap_from_safety_param  # HL-FEAT(torque-cap)
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.common as common
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.gas_interceptor_common import GasInterceptorSafetyTest

TOYOTA_COMMON_TX_MSGS = [[0x2E4, 0], [0x191, 0], [0x412, 0], [0x343, 0], [0x1D2, 0]]  # LKAS + LTA + ACC & PCM cancel cmds
TOYOTA_SECOC_TX_MSGS = [[0x131, 0], [0x183, 0]] + TOYOTA_COMMON_TX_MSGS
TOYOTA_COMMON_LONG_TX_MSGS = [[0x283, 0], [0x2E6, 0], [0x2E7, 0], [0x33E, 0], [0x344, 0], [0x365, 0], [0x366, 0], [0x4CB, 0],  # DSU bus 0
                              [0x128, 1], [0x141, 1], [0x160, 1], [0x161, 1], [0x470, 1],  # DSU bus 1
                              [0x411, 0],  # PCS_HUD
                              [0x750, 0]]  # radar diagnostic address
GAS_INTERCEPTOR_TX_MSGS = [[0x200, 0]]

UNSUPPORTED_DSU = [
  {"SAFETY_PARAM_SP": ToyotaSafetyFlagsSP.DEFAULT},
  {"SAFETY_PARAM_SP": ToyotaSafetyFlagsSP.UNSUPPORTED_DSU},
]
class TestToyotaSafetyBase(common.CarSafetyTest, common.LongitudinalAccelSafetyTest):

  DBC = "toyota_nodsu_pt_generated"
  SAFETY_MODEL = CarParams.SafetyModel.toyota

  TX_MSGS = TOYOTA_COMMON_TX_MSGS + TOYOTA_COMMON_LONG_TX_MSGS
  RELAY_MALFUNCTION_ADDRS = {0: (0x2E4, 0x191, 0x412, 0x343)}
  FWD_BLACKLISTED_ADDRS = {2: [0x2E4, 0x412, 0x191, 0x343]}
  EPS_SCALE = 73
  ECU_DISABLED = True  # radar is knocked out with tester present for openpilot longitudinal

  RX_QUALITY_FLAGS = {
    "WHEEL_SPEEDS": {f"WHEEL_SPEED_{wheel}_FAULT": (0,) for wheel in ("FR", "FL", "RR", "RL")},
    "STEER_TORQUE_SENSOR": {"STEER_ANGLE_INITIALIZING": (0,)},
  }

  SAFETY_PARAM_SP: int = 0

  def setUp(self):
    self._safety_param_sp = self.SAFETY_PARAM_SP
    libsafety_py.libsafety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
    super().setUp()

  packer: CANPackerSafety
  safety: libsafety_py.LibSafety

  def _torque_meas_msg(self, torque: int, driver_torque: int | None = None):
    values = {"STEER_TORQUE_EPS": (torque / self.EPS_SCALE) * 100.}
    if driver_torque is not None:
      values["STEER_TORQUE_DRIVER"] = driver_torque
    return self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, values)

  # Both torque and angle safety modes test with each other's steering commands
  def _torque_cmd_msg(self, torque, steer_req=1):
    values = {"STEER_TORQUE_CMD": torque, "STEER_REQUEST": steer_req}
    return self.packer.make_can_msg_safety("STEERING_LKA", 0, values)

  def _angle_meas_msg(self, angle: float, steer_angle_initializing: bool = False):
    # This creates a steering torque angle message. Not set on all platforms,
    # relative to init angle on some older TSS2 platforms. Only to be used with LTA
    values = {"STEER_ANGLE": angle, "STEER_ANGLE_INITIALIZING": int(steer_angle_initializing)}
    return self.packer.make_can_msg_safety("STEER_TORQUE_SENSOR", 0, values)

  def _angle_cmd_msg(self, angle: float, enabled: bool):
    return self._lta_msg(int(enabled), int(enabled), angle, torque_wind_down=100 if enabled else 0)

  def _lta_msg(self, req, req2, angle_cmd, torque_wind_down=100):
    values = {"STEER_REQUEST": req, "STEER_REQUEST_2": req2, "STEER_ANGLE_CMD": angle_cmd, "TORQUE_WIND_DOWN": torque_wind_down}
    return self.packer.make_can_msg_safety("STEERING_LTA", 0, values)

  def _accel_msg_343(self, accel, cancel_req=0):
    values = {"ACCEL_CMD": accel, "CANCEL_REQ": cancel_req}
    return self.packer.make_can_msg_safety("ACC_CONTROL", 0, values)

  def _accel_msg(self, accel, cancel_req=0):
    return self._accel_msg_343(accel, cancel_req)

  def _speed_msg(self, speed):
    values = {("WHEEL_SPEED_%s" % n): speed * 3.6 for n in ["FR", "FL", "RR", "RL"]}
    return self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, values)

  def _user_brake_msg(self, brake):
    values = {"BRAKE_PRESSED": brake}
    return self.packer.make_can_msg_safety("BRAKE_MODULE", 0, values)

  def _user_gas_msg(self, gas):
    cruise_active = self.safety.get_controls_allowed()
    values = {"GAS_RELEASED": not gas, "CRUISE_ACTIVE": cruise_active}
    return self.packer.make_can_msg_safety("PCM_CRUISE", 0, values)

  def _pcm_status_msg(self, enable):
    values = {"CRUISE_ACTIVE": enable}
    return self.packer.make_can_msg_safety("PCM_CRUISE", 0, values)

  def _acc_state_msg(self, enabled):
    msg = "DSU_CRUISE" if self.SAFETY_PARAM_SP & ToyotaSafetyFlagsSP.UNSUPPORTED_DSU else "PCM_CRUISE_2"
    values = {"MAIN_ON": enabled}
    return self.packer.make_can_msg_safety(msg, 0, values)

  def _ignore_frequency_check_msgs(self):
    # HL-FIX(lda-button): this fork also exempts the camera's LKAS_HUD (0x412, bus 2) from the
    # frequency check (event-ish message: the LDA button edges ride on it), so upstream's #536
    # count test must see it alongside the stock UNSUPPORTED_DSU entry
    msgs = [self._lkas_hud_msg(0, 0)]
    if self.SAFETY_PARAM_SP & ToyotaSafetyFlagsSP.UNSUPPORTED_DSU:
      msgs.append(self._acc_state_msg(False))
    return msgs

  def _lkas_hud_msg(self, status, pulse, lines=None, unavailable=0):
    # the camera draws lane lines (2 = outline) in every look but its off look: lines defaults to that
    lines = (2 if status else 0) if lines is None else lines
    left, right = lines if isinstance(lines, tuple) else (lines, lines)
    values = {"LKAS_STATUS": status, "LDA_ON_MESSAGE": pulse, "LEFT_LINE": left, "RIGHT_LINE": right,
              "LDA_UNAVAILABLE": unavailable}
    return self.packer.make_can_msg_safety("LKAS_HUD", 2, values)

  def _lkas_hud_frame(self, data):
    # a camera frame as logged on the car (hex)
    return libsafety_py.make_CANPacket(0x412, 2, bytes.fromhex(data))

  def _lkas_button_msg(self, enabled):
    # The LDA/LKAS button is wired to the camera: every physical press switches the camera's own lane tracing on
    # or off. enabled=True sends a genuine new press (the next look: standby with the LDA_ON_MESSAGE pulse, or the
    # off look); enabled=False re-sends the current look, which registers the button release (NOT_PRESSED) without
    # being a press.
    status = getattr(self, "_lkas_status", 0)
    if enabled:
      status = 0 if status else 1
      self._lkas_status = status
    return self._lkas_hud_msg(status, 1 if status else 0)

  def _prep_lda_button_grant_path(self):
    """Baseline the LDA change tracker and consume the acc_main rising-edge grant so that
    any subsequent grant is attributable to the button under test. (The button itself
    grants regardless of ACC main — see test_lda_button_grants_without_acc_main — but the
    common MADS tests run with main on, so its rising-edge grant must be consumed here.)"""
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))  # consume the acc_main rising edge (may grant)
    self._rx(self._lkas_button_msg(False))  # baseline the LDA change tracker
    self.safety.set_controls_allowed_lateral(False)
    self.safety.set_controls_requested_lateral(False)

  # the common MADS button tests use this hook for the same preparation
  _prep_mads_button_grant_path = _prep_lda_button_grant_path

  def test_lkas_hud_never_seen_is_harmless(self):
    """A LKAS_HUD (0x412) that is NEVER received must not lag out controls at safety_tick.
    Covers the never_seen exemption in safety_tick: without it, the very first tick more
    than 10s after init would block all controls before the camera's first message."""
    # no 0x412 is ever received in this test; keep every other checked message fresh
    self.safety.set_timer(int(12 * 1e6))
    fresh = [self._speed_msg(0), self._torque_meas_msg(0), self._pcm_status_msg(False),
             self._user_gas_msg(False), self._user_brake_msg(False), self._acc_state_msg(False)]
    if isinstance(self, GasInterceptorSafetyTest):
      fresh.append(self._interceptor_user_gas(0))
    for msg in fresh:
      self._rx(msg)

    self.safety.set_controls_allowed(True)
    self.safety.set_controls_allowed_lateral(True)
    self.safety.safety_tick()
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    # note: safety_config_valid() is not asserted here — the test-harness helper requires
    # msg_seen on every entry by design; the firmware effect under test is controls survival

  def _lda_reset_grant(self):
    self.safety.set_controls_allowed_lateral(False)
    self.safety.set_controls_requested_lateral(False)

  def _lda_press(self, msg, pressed, text=""):
    """One camera frame; whether it counted as a press, and (when it did) that it granted lateral. Then the bus's next
    message, which ends the one-message pulse, and the grant taken back for the next frame under test."""
    self._rx(msg)
    self.assertEqual(1 if pressed else 0, self.safety.get_mads_button_press(), text)
    self.assertEqual(pressed, self.safety.get_controls_allowed_lateral(), text)
    self._rx(self._speed_msg(0))
    self.assertEqual(0, self.safety.get_mads_button_press(), text)
    self._lda_reset_grant()

  def test_lda_button_on_and_off_presses(self):
    """HL-FIX(lkas-button): a press switches the camera's lane tracing: out of its off look (LKAS_STATUS 0, no lane
    lines) to a nonzero LKAS_STATUS with the pulse (on), or from any other look into the off look (off). The
    off-press is NOT visible on LDA_ON_MESSAGE when it comes more than 6 s after the on-press."""
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()

    self._rx(self._lkas_hud_msg(1, 1))                 # on-press: grants lateral
    self.assertEqual(1, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self._rx(self._lkas_hud_msg(1, 1))                 # repeat: nothing new, no press
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.safety.set_timer(int(6.5 * 1e6))
    self._rx(self._lkas_hud_msg(1, 0))                 # the pulse timing out 6 s later: not a press
    self.assertEqual(0, self.safety.get_mads_button_press())

    self._rx(self._speed_msg(0))                       # an ordinary message between HUD frames, as on the bus
    self._lda_reset_grant()
    self.safety.set_timer(int(20 * 1e6))
    self._rx(self._lkas_hud_msg(0, 0))                 # off-press 20 s after the on-press, no pulse: IS a press
    self.assertEqual(1, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self._rx(self._speed_msg(0))
    self._lda_reset_grant()
    self._rx(self._lkas_hud_msg(1, 1))                 # and on again
    self.assertEqual(1, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    self._rx(self._speed_msg(0))
    self._lda_reset_grant()
    # any status with any pulse value is the on-press, and a status makes a look "on" with or without lane lines
    for status, pulse, lines in itertools.product((1, 2, 3), (1, 2, 3), (2, 0)):
      self._lda_press(self._lkas_hud_msg(0, 0), True, (status, pulse, lines))
      self._lda_press(self._lkas_hud_msg(status, pulse, lines=lines), True, (status, pulse, lines))
      self._lda_press(self._lkas_hud_msg(0, 0), True, (status, pulse, lines))
      self._lda_press(self._lkas_hud_msg(status, 0, lines=lines), False, (status, pulse, lines))  # no pulse: no press

  def test_lda_camera_own_moves_are_not_presses(self):
    """About 4 s after an on-press with cruise engaged the camera goes 1 -> 2 (active) by itself and about 2 s later
    gives up: LKAS_STATUS 0 with the lane lines kept and LDA_UNAVAILABLE, held until the next press. None of it is a
    press; counting any of it toggled steering without the driver (route ec)."""
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()
    self._rx(self._lkas_hud_msg(1, 1))                 # on-press
    self.assertEqual(1, self.safety.get_mads_button_press())
    self._rx(self._speed_msg(0))
    self._rx(self._lkas_hud_msg(2, 1, lines=1))        # camera active: not a press
    self.assertEqual(0, self.safety.get_mads_button_press())
    self._rx(self._lkas_hud_msg(1, 1))                 # back to standby
    self.assertEqual(0, self.safety.get_mads_button_press())
    self._rx(self._lkas_hud_msg(2, 1, lines=1))        # active again
    self.assertEqual(0, self.safety.get_mads_button_press())
    self._rx(self._lkas_hud_msg(2, 0, lines=1))
    self.assertEqual(0, self.safety.get_mads_button_press())
    self._rx(self._lkas_hud_msg(0, 0, lines=2, unavailable=1))    # it gives up: the fault look, not a press
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())   # the earlier grant stands
    self._rx(self._lkas_hud_msg(0, 0, lines=2, unavailable=1))
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self._rx(self._speed_msg(0))
    self._lda_reset_grant()
    self._lda_press(self._lkas_hud_msg(3, 0, lines=(1, 3)), False, "departure warning")
    self._lda_press(self._lkas_hud_msg(0, 0, lines=2, unavailable=1), False, "the cancel out of the warning")

  def test_lda_press_out_of_the_fault_look(self):
    """HL-FIX(lkas-button): in the fault look (LKAS_STATUS 0, lane lines 2 / 2, LDA_UNAVAILABLE) a press only clears
    it: the frame is the off look, LKAS_STATUS stays 0. It is a press; the next one is the camera's on-press."""
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()
    self._lda_press(self._lkas_hud_msg(2, 1, lines=1), True, "on-press, straight to active")
    self._lda_press(self._lkas_hud_msg(0, 0, lines=2, unavailable=1), False, "the camera gives up")
    self._lda_press(self._lkas_hud_msg(0, 0, lines=2, unavailable=1), False, "and stays so")
    self._lda_press(self._lkas_hud_msg(0, 0), True, "the press that clears it")
    self._lda_press(self._lkas_hud_msg(0, 0), False, "repeat")
    self._lda_press(self._lkas_hud_msg(1, 1), True, "the next press: on")
    # the flag is not part of the rule: lane lines without it are still on, the off look with it is still off
    self._lda_press(self._lkas_hud_msg(0, 0, lines=2, unavailable=0), False, "lines kept, no flag")
    self._lda_press(self._lkas_hud_msg(0, 0, lines=0, unavailable=1), True, "no lines, flag set")
    self._lda_press(self._lkas_hud_msg(0, 0, lines=0, unavailable=0), False, "the flag going by itself")

  def test_lda_press_out_of_the_active_state(self):
    """HL-FIX(lkas-button): an off-press while the camera is in its own active state: LKAS_STATUS 2 -> the off look,
    without LDA_UNAVAILABLE. The camera's own way out of active keeps the lane lines."""
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()
    self._lda_press(self._lkas_hud_msg(1, 1), True, "on")
    self._lda_press(self._lkas_hud_msg(2, 0, lines=1), False, "active")
    self._lda_press(self._lkas_hud_msg(0, 0), True, "off out of active")
    self._lda_press(self._lkas_hud_msg(2, 1, lines=1), True, "on, straight to active")
    self._lda_press(self._lkas_hud_msg(0, 0), True, "off inside the pulse")

  def test_lda_looks_that_keep_a_lane_line_are_on(self):
    """HL-FIX(lkas-button): LKAS_STATUS 0 with either lane line drawn is not the off look (the camera's blip inside
    its active state, a malfunction). Reaching it is no press, its return is no press even with the pulse still set,
    and leaving it for the off look is the driver's off-press."""
    self.safety.set_mads_params(True, False, False)
    for lines in ((2, 2), (1, 1), (2, 0), (0, 2), (1, 0), (0, 1), (3, 0), (0, 3), (1, 2)):
      self._reset_safety_hooks()
      self.safety.init_tests()
      self.safety.set_mads_params(True, False, False)
      self._prep_lda_button_grant_path()
      self._lda_press(self._lkas_hud_msg(2, 1, lines=1), True, lines)
      self._lda_press(self._lkas_hud_msg(0, 1, lines=lines), False, lines)   # the blip: status 0, lines kept
      self._lda_press(self._lkas_hud_msg(2, 1, lines=1), False, lines)       # its return with the pulse still set
      self._lda_press(self._lkas_hud_msg(0, 0, lines=lines), False, lines)
      self._lda_press(self._lkas_hud_msg(1, 1), False, lines)                # and to standby
      self._lda_press(self._lkas_hud_msg(0, 0, lines=lines), False, lines)
      self._lda_press(self._lkas_hud_msg(0, 0), True, lines)                 # the off-press out of it
      self._lda_press(self._lkas_hud_msg(0, 1, lines=lines), False, lines)   # out of the off look, status still 0
      self._lda_press(self._lkas_hud_msg(0, 0), True, lines)

  def test_lda_logged_frames(self):
    """HL-FIX(lkas-button): the car's own frames. Route 000001e2 (2026-12-25, cruise engaged): on-press, the camera
    gives up, the press that clears the fault look, on-press. Route 000001e3: the blip inside the active state with
    the pulse still set, then the camera gives up and the driver presses off and on. Route 0000001b: a malfunction."""
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()
    for data, pressed in (("00040c0f102c0010", False), ("95040c4f102c0010", True), ("28140d0d102c0010", False),
                          ("28040d07102c0010", False), ("00040c05102c0010", True), ("68040c4d102c0010", True),
                          ("95040c4d102c0010", False), ("a9040c4d102c0010", False), ("68040c4f102c0010", False),
                          ("95040c47102c0010", False), ("95040c07102c0010", False), ("28140d07102c0010", False),
                          ("28040d07102c0010", False), ("00040c0f102c0010", True), ("68040c4f102c0010", True),
                          # 000001e3 from 419.84 s
                          ("95040c43102c0010", False), ("a9140c43102c0010", False), ("95140c43102c0010", False),
                          ("15140c43102c0010", False), ("15040c43102c0010", False), ("95040c43102c0010", False),
                          ("95040c03102c0010", False), ("28140d03102c0010", False), ("28040d03102c0010", False),
                          ("00040c00102c0010", True), ("68040c47102c0010", True),
                          # 0000001b: malfunction out of standby, and the press out of it
                          ("68040c0f102c0010", False), ("28840c0d102c0010", False), ("28840c03102c0010", False),
                          ("00040c01102c0010", True), ("68040c41102c0010", True)):
      self._lda_press(self._lkas_hud_frame(data), pressed, data)

  def test_lda_button_first_sample_is_baseline_only(self):
    """The first LKAS_HUD after (re)init only sets the baseline, whatever it shows: a camera that remembers lane
    tracing on (status 1) must not grant, nor one seen first inside its pulse or in its fault look. Out of the off
    look without the pulse is the camera becoming ready, not a press. The next real press counts."""
    self.safety.set_mads_params(True, False, False)
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))  # consume the acc_main rising edge grant
    self._lda_reset_grant()

    self._rx(self._lkas_hud_msg(1, 0))                 # remembered on: baseline only
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._lkas_hud_msg(0, 0))                 # the driver presses it off: a press
    self.assertEqual(1, self.safety.get_mads_button_press())

    self._reset_safety_hooks()                         # re-init (runs toyota_init): baseline again, from 0 this time
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)
    self._lda_reset_grant()
    self._rx(self._lkas_hud_msg(0, 0))
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.assertFalse(self.safety.get_controls_allowed_lateral())
    self._rx(self._speed_msg(0))
    self._rx(self._lkas_hud_msg(1, 0))                 # camera becomes ready with LTA on, no pulse: not a press
    self.assertEqual(0, self.safety.get_mads_button_press())
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    for first, nxt in ((self._lkas_hud_msg(1, 1), self._lkas_hud_msg(0, 0)),
                       (self._lkas_hud_msg(2, 1, lines=1), self._lkas_hud_msg(0, 0)),
                       (self._lkas_hud_msg(0, 0, lines=2, unavailable=1), self._lkas_hud_msg(0, 0)),
                       (self._lkas_hud_msg(0, 0), self._lkas_hud_msg(1, 1))):
      self._reset_safety_hooks()
      self.safety.init_tests()
      self.safety.set_mads_params(True, False, False)
      self._lda_reset_grant()
      self._lda_press(first, False, "the first sample")
      self._lda_press(first, False, "its repeat")
      self._lda_press(nxt, True, "the next press")

  def test_lda_button_grants_without_acc_main(self):
    """A physical LDA press must grant lateral even with ACC main off (stock-LTA parity:
    the drive's first press must not depend on main being armed), while the acc_main
    falling edge still revokes lateral — main stays a master off switch"""
    self.safety.set_mads_params(True, False, False)
    self._rx(self._lkas_button_msg(False))  # baseline after init, main never on
    self._rx(self._lkas_button_msg(True))   # press with main off
    self.assertEqual(1, self.safety.get_mads_button_press())
    self.assertTrue(self.safety.get_controls_allowed_lateral())

    # a repeat of the same camera state is not a new press (no edge)
    self._rx(self._lkas_button_msg(False))
    self.assertEqual(0, self.safety.get_mads_button_press())

    # acc_main on -> off falling edge revokes the lateral grant (master off preserved)
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

  def test_main_cruise_keep_lateral_survives_acc_main_off(self):
    """With MADS_MAIN_CRUISE_KEEP_LATERAL, turning ACC main off must NOT revoke lateral
    (main cruise controls longitudinal only); the default (flag off) still revokes."""
    # default: acc_main falling revokes (the coupled baseline)
    self.safety.set_mads_params(True, False, False)
    self._prep_lda_button_grant_path()
    self._rx(self._lkas_button_msg(True))  # button grants lateral
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_controls_allowed_lateral())

    # flag on: acc_main falling leaves lateral engaged
    self.safety.set_mads_params(True, False, False)
    self.safety.set_mads_main_cruise_keep_lateral(True)
    self._prep_lda_button_grant_path()
    self._rx(self._lkas_button_msg(True))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.set_acc_main_on(True)
    self._rx(self._speed_msg(0))
    self.safety.set_acc_main_on(False)
    self._rx(self._speed_msg(0))
    self.assertTrue(self.safety.get_controls_allowed_lateral())
    self.safety.set_mads_main_cruise_keep_lateral(False)

  def test_lda_button_message_staleness_is_harmless(self):
    """A silent camera LKAS_HUD must never invalidate RX state or block controls"""
    self.safety.set_mads_params(True, False, False)
    self._rx(self._lkas_button_msg(False))

    for t in (int(1e6), int(12e6)):  # beyond the 10s lag threshold on the second pass
      self.safety.set_timer(t)
      # keep every other checked message fresh; 0x412 stays silent
      fresh_msgs = [self._speed_msg(0), self._torque_meas_msg(0), self._pcm_status_msg(False),
                    self._user_brake_msg(False), self._user_gas_msg(False), self._acc_state_msg(False)]
      if isinstance(self, GasInterceptorSafetyTest):
        fresh_msgs.append(self._interceptor_user_gas(0))
      for msg in fresh_msgs:
        self._rx(msg)
      self.safety.set_controls_allowed(True)
      self.safety.set_controls_allowed_lateral(True)
      self.safety.safety_tick()
      self.assertTrue(self.safety.get_controls_allowed())
      self.assertTrue(self.safety.get_controls_allowed_lateral())
      self.assertTrue(self.safety.safety_config_valid())

  def test_diagnostics(self):
    for should_tx, msg in ((False, b"\x6D\x02\x3E\x00\x00\x00\x00\x00"),  # fwdCamera tester present
                           (False, b"\x0F\x03\xAA\xAA\x00\x00\x00\x00"),  # non-tester present
                           (True, b"\x0F\x02\x3E\x00\x00\x00\x00\x00")):
      tester_present = libsafety_py.make_CANPacket(0x750, 0, msg)
      self.assertEqual(should_tx and self.ECU_DISABLED and self.LONGITUDINAL, self._tx(tester_present))

  def test_enhanced_bsm(self):
    addr_allowed = not self.SAFETY_PARAM & (ToyotaSafetyFlags.STOCK_LONGITUDINAL | ToyotaSafetyFlags.SECOC)
    stock_long_bsm = bool(self.SAFETY_PARAM & ToyotaSafetyFlags.STOCK_LONGITUDINAL) and not self.SAFETY_PARAM & ToyotaSafetyFlags.SECOC
    base_param_sp = self._safety_param_sp & ~ToyotaSafetyFlagsSP.ENHANCED_BSM

    valid_msgs = [
      b"\x41\x02\x10\x60\x00\x00\x00\x00",  # enable left
      b"\x41\x02\x10\x01\x00\x00\x00\x00",  # disable left
      b"\x41\x02\x21\x69\x00\x00\x00\x00",  # poll left
      b"\x42\x02\x10\x60\x00\x00\x00\x00",  # enable right
      b"\x42\x02\x10\x01\x00\x00\x00\x00",  # disable right
      b"\x42\x02\x21\x69\x00\x00\x00\x00",  # poll right
    ]
    invalid_msgs = [
      b"\x41\x02\x10\x61\x00\x00\x00\x00",  # wrong subfunction
      b"\x43\x02\x10\x60\x00\x00\x00\x00",  # wrong sub-address (not left/right)
      b"\x41\x02\x10\x60\x01\x00\x00\x00",  # non-zero trailing bytes
    ]

    try:
      for feature_on in (False, True):
        self.safety.set_current_safety_param_sp(base_param_sp | (ToyotaSafetyFlagsSP.ENHANCED_BSM if feature_on else 0))
        self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
        self.safety.init_tests()

        allowed = feature_on and (addr_allowed or stock_long_bsm)
        for msg in valid_msgs:
          pkt = libsafety_py.make_CANPacket(0x750, 0, msg)
          self.assertEqual(allowed, self._tx(pkt), f"{msg.hex()} feature_on={feature_on}")

        tester_present = libsafety_py.make_CANPacket(0x750, 0, b"\x0F\x02\x3E\x00\x00\x00\x00\x00")
        self.assertEqual(addr_allowed, self._tx(tester_present), f"tester present feature_on={feature_on}")

        if not allowed:
          continue

        for msg in invalid_msgs:
          pkt = libsafety_py.make_CANPacket(0x750, 0, msg)
          self.assertFalse(self._tx(pkt), msg.hex())
    finally:
      self.safety.set_current_safety_param_sp(self._safety_param_sp)
      self.safety.set_safety_hooks(self.SAFETY_MODEL, self.SAFETY_PARAM)
      self.safety.init_tests()

  def test_block_aeb(self):
    for controls_allowed in (True, False):
      for bad in (True, False):
        for _ in range(10):
          self.safety.set_controls_allowed(controls_allowed)
          dat = [random.randint(1, 255) for _ in range(7)]
          if not bad:
            dat = [0]*6 + dat[-1:]
          msg = libsafety_py.make_CANPacket(0x283, 0, bytes(dat))
          self.assertEqual(not bad and self.LONGITUDINAL, self._tx(msg))

  # Only allow LTA msgs with no actuation
  def test_lta_steer_cmd(self):
    for engaged, req, req2, torque_wind_down, angle in itertools.product([True, False],
                                                                  [0, 1], [0, 1],
                                                                  [0, 50, 100],
                                                                  np.linspace(-20, 20, 5)):
      self.safety.set_controls_allowed(engaged)

      should_tx = not req and not req2 and angle == 0 and torque_wind_down == 0
      self.assertEqual(should_tx, self._tx(self._lta_msg(req, req2, angle, torque_wind_down)),
                       f"{req=} {req2=} {angle=} {torque_wind_down=}")

  def test_vehicle_moving_any_wheel(self):
    # one wheel turning either way is moving, even when the wheel speeds sum to zero
    for wheel_speeds in ({"FL": 0.01}, {"RR": -0.01}, {"FR": 0.01, "RL": -0.01}):
      self._rx(self._speed_msg(0))
      self.assertFalse(self.safety.get_vehicle_moving())
      values = {f"WHEEL_SPEED_{wheel}": wheel_speeds.get(wheel, 0) for wheel in ("FR", "FL", "RR", "RL")}
      self.assertTrue(self._rx(self.packer.make_can_msg_safety("WHEEL_SPEEDS", 0, values)))
      self.assertTrue(self.safety.get_vehicle_moving(), wheel_speeds)

  def test_vehicle_speed_measurements(self):
    # OVERRIDDEN: 72.22_ is the max speed in m/s
    self._common_measurement_test(self._speed_msg, 0, 259 / 3.6, 1,
                                  self.safety.get_vehicle_speed_min, self.safety.get_vehicle_speed_max)
class TestToyotaSafetyGasInterceptorBase(GasInterceptorSafetyTest, TestToyotaSafetyBase):

  TX_MSGS = TOYOTA_COMMON_TX_MSGS + TOYOTA_COMMON_LONG_TX_MSGS + GAS_INTERCEPTOR_TX_MSGS
  INTERCEPTOR_THRESHOLD = 805
  GAS_PRESSED_THRESHOLD = 805

  def setUp(self):
    super().setUp()
    self.safety = libsafety_py.libsafety
    self._safety_param_sp = self.SAFETY_PARAM_SP | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR
    self.safety.set_current_safety_param_sp(self._safety_param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, self.safety.get_current_safety_param())
    self.safety.init_tests()

  def test_stock_longitudinal(self):
    # If stock longitudinal is set, the gas interceptor safety param should not be respected
    self.safety = libsafety_py.libsafety
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, self.safety.get_current_safety_param() | ToyotaSafetyFlags.STOCK_LONGITUDINAL)
    self.safety.init_tests()

    # Spot check a few gas interceptor tests: (1) reading interceptor,
    # (2) behavior around interceptor, and (3) txing interceptor msgs
    for test in (self.test_prev_gas_interceptor, self.test_no_disengage_on_gas_interceptor,
                 self.test_gas_interceptor_safety_check):
      with self.subTest(test=test.__name__):
        with self.assertRaises(AssertionError):
          test()
@parameterized_class(UNSUPPORTED_DSU)
class TestToyotaSafetyTorque(TestToyotaSafetyBase, common.MotorTorqueSteeringSafetyTest, common.SteerRequestCutSafetyTest):

  MAX_RATE_UP = 15
  MAX_RATE_DOWN = 25
  MAX_TORQUE_LOOKUP = [0], [1500]
  MAX_RT_DELTA = 450
  MAX_TORQUE_ERROR = 350
  TORQUE_MEAS_TOLERANCE = 1  # toyota safety adds one to be conservative for rounding

  # Safety around steering req bit
  MIN_VALID_STEERING_FRAMES = 17
  MAX_INVALID_STEERING_FRAMES = 1

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestToyotaSafetyTorque":
      raise unittest.SkipTest

  def test_steer_angle_initializing_ignored(self):
    # TSS-P cars don't set STEER_ANGLE_INITIALIZING, so torque control doesn't check it
    for steer_angle_initializing in (True, False):
      self.assertTrue(self._rx(self._angle_meas_msg(0, steer_angle_initializing)))

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
@parameterized_class(UNSUPPORTED_DSU)
class TestToyotaSafetyTorqueGasInterceptor(TestToyotaSafetyGasInterceptorBase, TestToyotaSafetyTorque):

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestToyotaSafetyTorqueGasInterceptor":
      raise unittest.SkipTest
class TestToyotaSafetyAngle(TestToyotaSafetyBase, common.AngleSteeringSafetyTest):

  # Angle control limits
  STEER_ANGLE_MAX = 94.9461  # deg
  DEG_TO_CAN = 17.452007  # 1 / 0.0573 deg to can

  ANGLE_RATE_BP = [5., 25., 25.]
  ANGLE_RATE_UP = [0.3, 0.15, 0.15]  # windup limit
  ANGLE_RATE_DOWN = [0.36, 0.26, 0.26]  # unwind limit

  MAX_MEAS_TORQUE = 1500  # max allowed measured EPS torque before wind down
  MAX_LTA_DRIVER_TORQUE = 150  # max allowed driver torque before wind down

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.LTA

  # Only allow LKA msgs with no actuation
  def test_lka_steer_cmd(self):
    for engaged, steer_req, torque in itertools.product([True, False],
                                                        [0, 1],
                                                        np.linspace(-1500, 1500, 7)):
      self.safety.set_controls_allowed(engaged)
      torque = int(torque)
      self.safety.set_rt_torque_last(torque)
      self.safety.set_torque_meas(torque, torque)
      self.safety.set_desired_torque_last(torque)

      should_tx = not steer_req and torque == 0
      self.assertEqual(should_tx, self._tx(self._torque_cmd_msg(torque, steer_req)))

  def test_lta_steer_cmd(self):
    """
    Tests the LTA steering command message
    controls_allowed:
    * STEER_REQUEST and STEER_REQUEST_2 do not mismatch
    * TORQUE_WIND_DOWN is only set to 0 or 100 when STEER_REQUEST and STEER_REQUEST_2 are both 1
    * Full torque messages are blocked if either EPS torque or driver torque is above the threshold

    not controls_allowed:
    * STEER_REQUEST, STEER_REQUEST_2, and TORQUE_WIND_DOWN are all 0
    """
    for controls_allowed in (True, False):
      for angle in np.arange(-90, 90, 1):
        self.safety.set_controls_allowed(controls_allowed)
        self._reset_angle_measurement(angle)
        self._set_prev_desired_angle(angle)

        self.assertTrue(self._tx(self._lta_msg(0, 0, angle, 0)))
        if controls_allowed:
          # Test the two steer request bits and TORQUE_WIND_DOWN torque wind down signal
          for req, req2, torque_wind_down in itertools.product([0, 1], [0, 1], [0, 50, 100]):
            mismatch = not (req or req2) and torque_wind_down != 0
            should_tx = req == req2 and (torque_wind_down in (0, 100)) and not mismatch
            self.assertEqual(should_tx, self._tx(self._lta_msg(req, req2, angle, torque_wind_down)))

        else:
          # Controls not allowed
          for req, req2, torque_wind_down in itertools.product([0, 1], [0, 1], [0, 50, 100]):
            should_tx = not (req or req2) and torque_wind_down == 0
            self.assertEqual(should_tx, self._tx(self._lta_msg(req, req2, angle, torque_wind_down)))

    # Test max EPS torque and driver override thresholds (independent of angle, test a few representative angles)
    for angle in (-89, 0, 89):
      self.safety.set_controls_allowed(True)
      self._reset_angle_measurement(angle)
      self._set_prev_desired_angle(angle)

      cases = itertools.product(
        (0, self.MAX_MEAS_TORQUE - 1, self.MAX_MEAS_TORQUE, self.MAX_MEAS_TORQUE + 1, self.MAX_MEAS_TORQUE * 2),
        (0, self.MAX_LTA_DRIVER_TORQUE - 1, self.MAX_LTA_DRIVER_TORQUE, self.MAX_LTA_DRIVER_TORQUE + 1, self.MAX_LTA_DRIVER_TORQUE * 2)
      )

      for eps_torque, driver_torque in cases:
        for sign in (-1, 1):
          for _ in range(6):
            self._rx(self._torque_meas_msg(sign * eps_torque, sign * driver_torque))

          # Toyota adds 1 to EPS torque since it is rounded after EPS factor
          should_tx = (eps_torque - 1) <= self.MAX_MEAS_TORQUE and driver_torque <= self.MAX_LTA_DRIVER_TORQUE
          self.assertEqual(should_tx, self._tx(self._lta_msg(1, 1, angle, 100)))
          self.assertTrue(self._tx(self._lta_msg(1, 1, angle, 0)))  # should tx if we wind down torque

      # only the smaller of |min| and |max| over the window is checked
      self._rx(self._torque_meas_msg(0, 0))
      self.assertTrue(self._tx(self._lta_msg(1, 1, angle, 100)))

  def test_angle_measurements(self):
    """
    * Tests angle meas quality flag dictates whether angle measurement is parsed, and if rx is valid
    * Tests rx hook correctly tracks the angle measurement min/max, since it is to be compared to LTA cmd when inactive
    """
    for steer_angle_initializing in (True, False):
      for angle in np.arange(0, self.STEER_ANGLE_MAX * 2, 1):
        # If init flag is set, do not rx or parse any angle measurements
        for a in (angle, -angle, 0, 0, 0, 0):
          self.assertEqual(not steer_angle_initializing,
                           self._rx(self._angle_meas_msg(a, steer_angle_initializing)))

        final_angle = 0 if steer_angle_initializing else round(angle * self.DEG_TO_CAN)
        self.assertEqual(self.safety.get_angle_meas_min(), -final_angle)
        self.assertEqual(self.safety.get_angle_meas_max(), final_angle)

        self._rx(self._angle_meas_msg(0))
        self.assertEqual(self.safety.get_angle_meas_min(), -final_angle)
        self.assertEqual(self.safety.get_angle_meas_max(), 0)

        self._rx(self._angle_meas_msg(0))
        self.assertEqual(self.safety.get_angle_meas_min(), 0)
        self.assertEqual(self.safety.get_angle_meas_max(), 0)
class TestToyotaSafetyAngleGasInterceptor(TestToyotaSafetyGasInterceptorBase, TestToyotaSafetyAngle):
  pass
@parameterized_class(UNSUPPORTED_DSU)
class TestToyotaAltBrakeSafety(TestToyotaSafetyTorque):

  DBC = "toyota_new_mc_pt_generated"

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.ALT_BRAKE

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestToyotaAltBrakeSafety":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)

  def test_lta_steer_cmd(self):
    self.skipTest("new_mc DBC has no STEERING_LTA")


@parameterized_class(UNSUPPORTED_DSU)
class TestToyotaAltBrakeSafetyGasInterceptor(TestToyotaSafetyGasInterceptorBase, TestToyotaAltBrakeSafety):

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestToyotaAltBrakeSafetyGasInterceptor":
      raise unittest.SkipTest

  # No LTA message in the DBC
  def test_lta_steer_cmd(self):
    pass
class TestToyotaStockLongitudinalBase(TestToyotaSafetyBase):

  TX_MSGS = TOYOTA_COMMON_TX_MSGS
  # Base addresses minus ACC_CONTROL (0x343)
  RELAY_MALFUNCTION_ADDRS = {0: (0x2E4, 0x191, 0x412)}
  FWD_BLACKLISTED_ADDRS = {2: [0x2E4, 0x412, 0x191]}

  LONGITUDINAL = False

  def test_acc_cancel(self):
    """
      Regardless of controls allowed, never allow ACC_CONTROL if cancel bit isn't set
    """
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for accel in np.arange(self.MIN_ACCEL - 1, self.MAX_ACCEL + 1, 0.1):
        self.assertFalse(self._tx(self._accel_msg_343(accel)))
        should_tx = np.isclose(accel, self.INACTIVE_ACCEL, atol=0.0001)
        self.assertEqual(should_tx, self._tx(self._accel_msg_343(accel, cancel_req=1)))
@parameterized_class(UNSUPPORTED_DSU)
class TestToyotaStockLongitudinalTorque(TestToyotaStockLongitudinalBase, TestToyotaSafetyTorque):

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.STOCK_LONGITUDINAL

  @classmethod
  def setUpClass(cls):
    if cls.__name__ == "TestToyotaStockLongitudinalTorque":
      raise unittest.SkipTest

  def setUp(self):
    super().setUp()
    self.safety.set_current_safety_param_sp(self.SAFETY_PARAM_SP)
class TestToyotaStockLongitudinalTorqueEnhancedBsm(TestToyotaStockLongitudinalTorque):

  TX_MSGS = TOYOTA_COMMON_TX_MSGS + [[0x750, 0]]
  SAFETY_PARAM_SP = ToyotaSafetyFlagsSP.ENHANCED_BSM
class TestToyotaStockLongitudinalAngle(TestToyotaStockLongitudinalBase, TestToyotaSafetyAngle):

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.STOCK_LONGITUDINAL | ToyotaSafetyFlags.LTA
class TestToyotaSecOcSafetyBase(TestToyotaSafetyBase):

  DBC = "toyota_secoc_pt_generated"

  TX_MSGS = TOYOTA_SECOC_TX_MSGS
  RELAY_MALFUNCTION_ADDRS = {0: (0x2E4, 0x191, 0x412, 0x131)}
  FWD_BLACKLISTED_ADDRS = {2: [0x2E4, 0x191, 0x412, 0x131]}
  ECU_DISABLED = False

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.SECOC

  def test_angle_meas_initializing(self):
    # SecOC doesn't check the STEER_TORQUE_SENSOR quality flag, so the rx hook drops initializing angles itself
    self.assertTrue(self._rx(self._angle_meas_msg(10, steer_angle_initializing=True)))
    self.assertEqual(0, self.safety.get_angle_meas_max())

  # This platform also has alternate brake and PCM messages, but same naming in the DBC, so same packers work

  def _user_gas_msg(self, gas):
    values = {"GAS_PEDAL_USER": gas}
    return self.packer.make_can_msg_safety("GAS_PEDAL", 0, values)

  # This platform sends both STEERING_LTA (same as other Toyota) and STEERING_LTA_2 (SecOC signed)
  # STEERING_LTA is checked for no-actuation by the base class, STEERING_LTA_2 is checked for no-actuation below

  def _lta_2_msg(self, req, req2, angle_cmd):
    values = {"STEER_REQUEST": req, "STEER_REQUEST_2": req2, "STEER_ANGLE_CMD": angle_cmd}
    return self.packer.make_can_msg_safety("STEERING_LTA_2", 0, values)

  def test_lta_2_steer_cmd(self):
    for engaged, req, req2, angle in itertools.product([True, False], [0, 1], [0, 1], np.linspace(-20, 20, 5)):
      self.safety.set_controls_allowed(engaged)

      should_tx = not req and not req2 and angle == 0
      self.assertEqual(should_tx, self._tx(self._lta_2_msg(req, req2, angle)), f"{req=} {req2=} {angle=}")

  def _accel_msg_183(self, accel):
    values = {"ACCEL_CMD": accel}
    return self.packer.make_can_msg_safety("ACC_CONTROL_2", 0, values)

  def _accel_msg(self, accel):
    return self._accel_msg_183(accel)
class TestToyotaSecOcSafetyStockLongitudinal(TestToyotaSecOcSafetyBase, TestToyotaStockLongitudinalBase):

  @property
  def SAFETY_PARAM(self):
    return self.EPS_SCALE | ToyotaSafetyFlags.STOCK_LONGITUDINAL | ToyotaSafetyFlags.SECOC
class TestToyotaSecOcSafety(TestToyotaSecOcSafetyBase):

  RELAY_MALFUNCTION_ADDRS = {0: (0x2E4, 0x191, 0x412, 0x131, 0x343, 0x183)}
  FWD_BLACKLISTED_ADDRS = {2: [0x2E4, 0x191, 0x412, 0x131, 0x343, 0x183]}

  @unittest.skip("test not applicable for cars without a DSU")
  def test_block_aeb(self):
    pass

  def test_343_actuation_blocked(self):
    """
    For SecOC cars, longitudinal acceleration must be sent in ACC_CONTROL_2, but all other ACC
    data remains in ACC_CONTROL. Verify no actuation is sent via ACC_CONTROL.
    """
    for controls_allowed in [True, False]:
      self.safety.set_controls_allowed(controls_allowed)
      for accel in np.arange(self.MIN_ACCEL - 1, self.MAX_ACCEL + 1, 0.1):
        should_tx = np.isclose(accel, self.INACTIVE_ACCEL, atol=0.0001)
        self.assertEqual(should_tx, self._tx(self._accel_msg_343(accel)))
        self.assertEqual(should_tx, self._tx(self._accel_msg_343(accel, cancel_req=1)))
# HL-FEAT(brake-hold): hand-back from the PCM's standstill hold, see opendbc/sunnypilot/car/toyota/brake_hold.py
BRAKE_HOLD = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD
BRAKE_HOLD_RES = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES


class ToyotaBrakeHoldTestBase(TestToyotaSafetyBase):
  """Rule tests. Each condition of the grant has a test that differs from a granting sequence in that condition alone
  (mutation.py has no &&/|| mutator, so these negative tests are what shows each condition is needed)."""

  RES_PATH = True

  def _pcm_cruise_msg(self, active: bool, state: int, gas: bool = False):
    return self.packer.make_can_msg_safety("PCM_CRUISE", 0, {"CRUISE_ACTIVE": active, "CRUISE_STATE": state, "GAS_RELEASED": not gas})

  def _res_msg(self, res: bool):
    return self.packer.make_can_msg_safety("CLUTCH", 0, {"RES_BTN": res})

  def _state(self):
    return self.safety.safety_a.state

  def _enter_hold(self, release_brake=True):
    """openpilot engaged at an openpilot-held stop (PCM 8), the driver brakes: openpilot off, PCM 8 -> 11 -> 7."""
    self._rx(self._speed_msg(0))
    self._rx(self._res_msg(False))  # 0x361 baseline
    self._rx(self._pcm_cruise_msg(True, 8))
    self.assertTrue(self.safety.get_controls_allowed())  # cruise rising edge
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())  # the brake always revokes
    self._rx(self._pcm_cruise_msg(True, 11))
    self._rx(self._pcm_cruise_msg(True, 7))
    for _ in range(3):
      self._rx(self._pcm_cruise_msg(True, 7))
      self._rx(self._res_msg(False))
    if release_brake:
      self._rx(self._user_brake_msg(False))
      self._rx(self._pcm_cruise_msg(True, 7))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_grant_on_accelerator_exit(self):
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_grant_exit_straight_to_8(self):
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 8, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())

  def test_no_grant_without_driver_input(self):
    # a PCM that leaves its hold by itself (never logged) never grants, on the exit frame or after it
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11))
    self.assertFalse(self.safety.get_controls_allowed())
    for _ in range(4):
      self._rx(self._res_msg(False))
      self._rx(self._pcm_cruise_msg(True, 8))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_with_brake_held(self):
    self._enter_hold(release_brake=False)
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_on_brake_release_alone(self):
    self._enter_hold(release_brake=False)
    self._rx(self._user_brake_msg(False))
    self._rx(self._pcm_cruise_msg(True, 7))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_on_hold_entry(self):
    # 8 -> 11 -> 7 with the accelerator bit set at every step: entering the hold is never an exit
    self._rx(self._pcm_cruise_msg(True, 8))
    self.safety.set_controls_allowed(False)
    for state in (11, 7, 7):
      self._rx(self._pcm_cruise_msg(True, state, gas=True))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_on_cruise_off_exit(self):
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(False, 0, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(self._pcm_cruise_msg(False, 8, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_on_hold_frame(self):
    # the accelerator bit inside the hold (never logged: 0 of 7,600 hold frames) is not an exit
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 7, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_no_grant_after_braked_exit_frame(self):
    # 7 -> 11 with the brake down, then 11 -> 8 with it up: only the exit frame itself can grant
    self._enter_hold(release_brake=False)
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._pcm_cruise_msg(True, 8, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_first_frame_after_init_is_not_an_exit(self):
    self._enter_hold()
    self._reset_safety_hooks()
    self.safety.set_cruise_engaged_prev(True)  # no generic cruise rising edge either
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_one_grant_per_exit(self):
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(False)
    for state in (11, 8, 8):
      self._rx(self._pcm_cruise_msg(True, state, gas=True))
      self.assertFalse(self.safety.get_controls_allowed())

  def test_brake_after_grant_revokes(self):
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_accel_inactive_while_accelerator_pressed(self):
    # the hand-back happens with the foot on the pedal: only inactive accel passes until it is released ('overriding')
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertTrue(self._tx(self._accel_msg(0)))
    self.assertFalse(self._tx(self._accel_msg(0.5)))
    self.assertFalse(self._tx(self._accel_msg(-0.5)))
    self._rx(self._pcm_cruise_msg(True, 8, gas=False))
    self.assertTrue(self._tx(self._accel_msg(-0.5)))

  def test_reinit_clears_hold(self):
    self._enter_hold()
    self._reset_safety_hooks()
    self.safety.set_cruise_engaged_prev(True)
    self._rx(self._pcm_cruise_msg(True, 7))  # first frame after the init: a hold, but only from here on
    self._rx(self._pcm_cruise_msg(True, 11, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self._reset_safety_hooks()
    self.assertFalse(self._state().toyota_pcm_hold_prev)
    self.assertTrue(self._state().toyota_res_prev)
    self.assertEqual(255, self._state().toyota_res_edge_age)
    self.assertEqual(255, self._state().toyota_res_edge_pcm_age)
    self.assertEqual(0, self._state().toyota_hold_exit_pending)
    self.assertEqual(0, self._state().toyota_hold_exit_pcm_left)

  # *** RES path ***

  def _res_exit(self, pre: int | None, post: int | None, brake_between=False):
    """Hold, then a RES rising edge `pre` samples before the exit frame or `post` samples after it."""
    self._enter_hold()
    if pre is not None:
      self._rx(self._res_msg(True))
      for _ in range(pre):
        self._rx(self._res_msg(False))
    self._rx(self._pcm_cruise_msg(True, 11))
    if post is not None:
      for _ in range(post):
        self._rx(self._res_msg(False))
      if brake_between:
        self._rx(self._user_brake_msg(True))
        self._rx(self._user_brake_msg(False))
      self._rx(self._res_msg(True))
    return self.safety.get_controls_allowed()

  def test_res_window_before_exit(self):
    for pre in range(4):
      with self.subTest(pre=pre):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(False)
        expected = self.RES_PATH and pre < 2
        self.assertEqual(expected, self._res_exit(pre, None))

  def test_res_window_after_exit(self):
    for post in range(4):
      with self.subTest(post=post):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(False)
        expected = self.RES_PATH and post < 2
        self.assertEqual(expected, self._res_exit(None, post))

  def test_res_pending_canceled_by_brake(self):
    self.assertFalse(self._res_exit(None, 0, brake_between=True))

  def test_res_pending_canceled_by_hold_or_cruise_off(self):
    for active, state in ((True, 7), (False, 0)):
      with self.subTest(active=active, state=state):
        self._reset_safety_hooks()
        self._enter_hold()
        self._rx(self._pcm_cruise_msg(True, 11))
        self._rx(self._pcm_cruise_msg(active, state))
        self.assertEqual(0, self._state().toyota_hold_exit_pending)
        self._rx(self._res_msg(True))
        self.assertFalse(self.safety.get_controls_allowed())

  def test_res_pending_survives_exit_frames(self):
    # 7 -> 11 -> 8: the frames after the exit keep the pending exit until RES lands
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11))
    self._rx(self._pcm_cruise_msg(True, 8))
    self._rx(self._res_msg(True))
    self.assertEqual(self.RES_PATH, self.safety.get_controls_allowed())

  def test_res_with_brake_held_never_grants(self):
    # the RES edge comes with the brake down (ignored by the PCM, 11 of 11 logged): it can never count, even if the
    # brake is released and the PCM leaves its hold right after
    self._enter_hold(release_brake=False)
    self._rx(self._res_msg(True))
    self._rx(self._user_brake_msg(False))
    self._rx(self._pcm_cruise_msg(True, 11))
    self._rx(self._res_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_res_level_is_not_an_edge(self):
    # RES held from before the hold, then an exit: no fresh press, no grant (a stuck RES bit cannot grant)
    self._rx(self._res_msg(True))
    self._rx(self._res_msg(True))
    self._rx(self._pcm_cruise_msg(True, 8))
    self._rx(self._user_brake_msg(True))
    self._rx(self._pcm_cruise_msg(True, 7))
    self._rx(self._user_brake_msg(False))
    for _ in range(5):
      self._rx(self._res_msg(True))
    self._rx(self._pcm_cruise_msg(True, 11))
    self._rx(self._res_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_res_first_sample_is_baseline(self):
    self._reset_safety_hooks()
    self._rx(self._res_msg(True))
    self.assertEqual(255, self._state().toyota_res_edge_age)

  def test_res_without_exit_never_grants(self):
    self._enter_hold()
    for _ in range(3):
      self._rx(self._res_msg(True))
      self._rx(self._res_msg(False))
      self._rx(self._pcm_cruise_msg(True, 7))
    self.assertFalse(self.safety.get_controls_allowed())

  def test_res_edge_age_saturates(self):
    self._rx(self._res_msg(False))
    self._rx(self._res_msg(True))
    for _ in range(300):
      self._rx(self._res_msg(False))
    self.assertEqual(255, self._state().toyota_res_edge_age)

  # the RES windows by time (REVIEW FIXES item 5): 0x361 is liveness-exempt, so its sample count alone can freeze

  def test_res_edge_pcm_age_saturates(self):
    self._rx(self._res_msg(False))
    self._rx(self._res_msg(True))
    for _ in range(300):
      self._rx(self._pcm_cruise_msg(True, 8))
    self.assertEqual(255, self._state().toyota_res_edge_pcm_age)

  def test_res_pre_window_expires_by_pcm_frames(self):
    # a brake-free RES edge the PCM ignored, then no 0x361 sample at all: the edge counts for RES_PCM_FRAMES frames only
    for frames in range(RES_PCM_FRAMES + 3):
      with self.subTest(frames=frames):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(False)
        self._enter_hold()
        self._rx(self._res_msg(True))
        for _ in range(frames):
          self._rx(self._pcm_cruise_msg(True, 7))
          self._rx(self._user_brake_msg(False))
        self._rx(self._pcm_cruise_msg(True, 11))
        self.assertEqual(self.RES_PATH and frames < RES_PCM_FRAMES, self.safety.get_controls_allowed())

  def test_res_pending_expires_by_pcm_frames(self):
    # an exit with neither the accelerator nor RES, then no 0x361 sample: the pending exit lasts RES_PCM_FRAMES frames
    for frames in range(RES_PCM_FRAMES + 3):
      with self.subTest(frames=frames):
        self._reset_safety_hooks()
        self.safety.set_controls_allowed(False)
        self._enter_hold()
        self._rx(self._pcm_cruise_msg(True, 11))
        for _ in range(frames):
          self._rx(self._pcm_cruise_msg(True, 8))
        self.assertEqual(self.RES_PATH and frames < RES_PCM_FRAMES, self._state().toyota_hold_exit_pending > 0)
        self._rx(self._res_msg(True))
        self.assertEqual(self.RES_PATH and frames < RES_PCM_FRAMES, self.safety.get_controls_allowed())

  def test_res_stall_cannot_hold_the_windows_open(self):
    # the review's stale_res.py: 30 s without 0x361 after an ignored RES edge, and after a pending exit
    self._enter_hold()
    self._rx(self._res_msg(True))
    for _ in range(1000):
      self._rx(self._pcm_cruise_msg(True, 7))
      self._rx(self._user_brake_msg(False))
    self._rx(self._pcm_cruise_msg(True, 11))
    self.assertFalse(self.safety.get_controls_allowed())

    self._reset_safety_hooks()
    self.safety.set_controls_allowed(False)
    self._enter_hold()
    for _ in range(3):
      self._rx(self._res_msg(False))
    self._rx(self._pcm_cruise_msg(True, 11))
    for _ in range(1000):
      self._rx(self._pcm_cruise_msg(True, 8))
      self._rx(self._user_brake_msg(False))
    self.assertEqual(0, self._state().toyota_hold_exit_pending)
    self._rx(self._res_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())


class TestToyotaBrakeHoldSafety(ToyotaBrakeHoldTestBase, TestToyotaSafetyTorque):
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = BRAKE_HOLD | BRAKE_HOLD_RES

  def test_res_rx_check_is_liveness_exempt(self):
    # a missing 0x361 only costs the RES hand-back: never seen, or seen and then silent, it must not exit controls
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = [cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())]
    self.assertTrue(0x361 in addrs)
    m = cfg.rx_checks[addrs.index(0x361)].msg[0]
    self.assertTrue(m.ignore_lag_check and m.ignore_checksum and m.ignore_counter and m.ignore_quality_flag)
    self.assertFalse(m.ignore_frequency_check)

    for seen in (False, True):
      with self.subTest(seen=seen):
        self._reset_safety_hooks()
        if seen:
          self._rx(self._res_msg(False))
        for t in (int(1e6), int(12e6)):
          self.safety.set_timer(t)
          for msg in (self._speed_msg(0), self._torque_meas_msg(0), self._pcm_status_msg(True), self._user_brake_msg(False),
                      self._acc_state_msg(True), self._lkas_hud_msg(0, 0)):
            self._rx(msg)
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          self.assertTrue(self.safety.get_controls_allowed())

  def test_lda_button_message_staleness_is_harmless(self):
    # safety_config_valid() wants every check seen once: 0x361 is liveness-exempt like 0x412, so it may then go silent
    self._rx(self._res_msg(False))
    super().test_lda_button_message_staleness_is_harmless()


class TestToyotaBrakeHoldAcceleratorOnlySafety(ToyotaBrakeHoldTestBase, TestToyotaSafetyTorque):
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = BRAKE_HOLD
  RES_PATH = False

  def test_no_res_rx_check(self):
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = [cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())]
    self.assertNotIn(0x361, addrs)


class TestToyotaBrakeHoldConfigs(unittest.TestCase):
  """Where the flags must be inert: no grant on an accelerator exit (or a RES exit) at all."""

  def _grants(self, param, param_sp, dbc="toyota_nodsu_pt_generated", brake_msg="BRAKE_MODULE"):
    safety = libsafety_py.libsafety
    packer = CANPackerSafety(dbc)
    safety.init_tests()
    pcm = "PCM_CRUISE_ALT" if param & ToyotaSafetyFlags.SECOC else "PCM_CRUISE"
    rx = safety.safety_rx_hook
    grants = []
    for res_path in (False, True):
      safety.set_current_safety_param_sp(param_sp)
      safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
      safety.set_cruise_engaged_prev(True)
      if pcm == "PCM_CRUISE":
        rx(packer.make_can_msg_safety(pcm, 0, {"CRUISE_ACTIVE": 1, "CRUISE_STATE": 7, "GAS_RELEASED": 1}))
      rx(packer.make_can_msg_safety(brake_msg, 0, {"BRAKE_PRESSED": 0}))
      safety.set_controls_allowed(False)
      if res_path:
        rx(packer.make_can_msg_safety("CLUTCH", 0, {"RES_BTN": 0}))
        rx(packer.make_can_msg_safety("CLUTCH", 0, {"RES_BTN": 1}))
      if pcm == "PCM_CRUISE":
        rx(packer.make_can_msg_safety(pcm, 0, {"CRUISE_ACTIVE": 1, "CRUISE_STATE": 11, "GAS_RELEASED": int(res_path)}))
      grants.append(bool(safety.get_controls_allowed()))
    safety.set_current_safety_param_sp(0)
    return grants

  def _setup_flags(self, param, param_sp):
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    flags = (bool(safety.safety_a.setup.toyota_brake_hold), bool(safety.safety_a.setup.toyota_brake_hold_res))
    safety.set_current_safety_param_sp(0)
    return flags

  def test_setup_flags(self):
    both = BRAKE_HOLD | BRAKE_HOLD_RES
    self.assertEqual((True, True), self._setup_flags(73, both))
    self.assertEqual((True, False), self._setup_flags(73, BRAKE_HOLD))
    self.assertEqual((False, False), self._setup_flags(73, BRAKE_HOLD_RES))
    self.assertEqual((False, False), self._setup_flags(73, 0))
    self.assertEqual((False, False), self._setup_flags(73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL, both))
    self.assertEqual((False, False), self._setup_flags(73 | ToyotaSafetyFlags.SECOC, both))
    self.assertEqual((False, False), self._setup_flags(73, both | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR))
    self.assertEqual((True, False), self._setup_flags(73 | ToyotaSafetyFlags.LTA, both))
    self.assertEqual((True, False), self._setup_flags(73 | ToyotaSafetyFlags.ALT_BRAKE, both))
    self.assertEqual((True, False), self._setup_flags(73, both | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU))

  def test_flags_live(self):
    self.assertEqual([True, True], self._grants(73, BRAKE_HOLD | BRAKE_HOLD_RES))
    self.assertEqual([True, False], self._grants(73, BRAKE_HOLD))

  def test_flags_off(self):
    self.assertEqual([False, False], self._grants(73, 0))
    self.assertEqual([False, False], self._grants(73, BRAKE_HOLD_RES))  # RES alone does nothing

  def test_inert_with_stock_longitudinal(self):
    self.assertEqual([False, False], self._grants(73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL, BRAKE_HOLD | BRAKE_HOLD_RES))

  def test_inert_with_gas_interceptor(self):
    self.assertEqual([False, False], self._grants(73, BRAKE_HOLD | BRAKE_HOLD_RES | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR))

  def test_inert_with_secoc(self):
    self.assertEqual([False, False], self._grants(73 | ToyotaSafetyFlags.SECOC, BRAKE_HOLD | BRAKE_HOLD_RES,
                                                  dbc="toyota_secoc_pt_generated"))

  def test_res_path_only_with_the_plain_torque_rx_set(self):
    # the accelerator path works everywhere openpilot longitudinal does; RES only where 0x361 is RX-checked
    self.assertEqual([True, False], self._grants(73 | ToyotaSafetyFlags.LTA, BRAKE_HOLD | BRAKE_HOLD_RES))
    self.assertEqual([True, False], self._grants(73 | ToyotaSafetyFlags.ALT_BRAKE, BRAKE_HOLD | BRAKE_HOLD_RES,
                                                 dbc="toyota_new_mc_pt_generated"))
    self.assertEqual([True, False], self._grants(73, BRAKE_HOLD | BRAKE_HOLD_RES | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU))


# HL-FEAT(torque-cap): the steering torque limit setting, see opendbc/sunnypilot/car/toyota/torque_cap.py. toyota_init
# latches the LKA torque limit from a code in safetyParam SP bits 7-12: 1500 + 50 * code for codes 1-46, else 1500
TORQUE_CAP_2100 = 12 << 7  # code 12: 0x0600
TORQUE_CAP_3800 = 46 << 7  # code 46, the highest valid one: 0x1700
TORQUE_CAP_CODE_63 = 63 << 7  # all six bits set, an invalid code: 0x1F80


class TestToyotaTorqueCap2100(TestToyotaSafetyTorque):
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = TORQUE_CAP_2100  # the template sets no other SP bit
  MAX_TORQUE_LOOKUP = [0], [2100]


class TestToyotaTorqueCap3800(TestToyotaSafetyTorque):
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = TORQUE_CAP_3800  # the template sets no other SP bit
  MAX_TORQUE_LOOKUP = [0], [3800]


class TestToyotaTorqueCapConfigs(unittest.TestCase):
  """The limit toyota_init latches from each code, and what a code leaves alone. Like TestToyotaBrakeHoldConfigs, there is
  no setUp: each test sets the safety mode itself."""

  _grants = TestToyotaBrakeHoldConfigs._grants
  _setup_flags = TestToyotaBrakeHoldConfigs._setup_flags

  def _init(self, param_sp, param=73):
    # in SafetyTestBase.setUp's order: the SP, the mode, then the test resets, which clear the SP while the limit stays latched
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    safety.init_tests()
    return safety

  def _lka_tx(self, safety, packer, torque):
    # the last command, the real time reference and the motor all at this torque: only the absolute limit can block it
    safety.set_desired_torque_last(torque)
    safety.set_rt_torque_last(torque)
    safety.set_torque_meas(torque, torque)
    return safety.safety_tx_hook(packer.make_can_msg_safety("STEERING_LKA", 0, {"STEER_TORQUE_CMD": torque, "STEER_REQUEST": 1}))

  def _assert_limit(self, safety, limit, msg=None):
    packer = CANPackerSafety("toyota_nodsu_pt_generated")
    safety.set_controls_allowed(True)
    for sign in (1, -1):
      self.assertTrue(self._lka_tx(safety, packer, sign * limit), msg)
      self.assertFalse(self._lka_tx(safety, packer, sign * (limit + 1)), msg)
    self.assertFalse(safety.safety_redundancy_fault, msg)

  def _snapshot(self, param, param_sp):
    # all of copy A as toyota_init left it: the test resets come first, and the copy is read before any later one, because
    # init_tests() clears fields such as alternative_experience, the SP and the MADS state, so a write that depends on the code
    # would be gone before the compare. The latched limit and the SP itself differ by construction and are blanked out; copy B
    # must be the same
    ffi = libsafety_py.ffi
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    copy_a = bytearray(common.state_buffer("safety_a")[:])
    self.assertEqual(bytes(copy_a), common.state_buffer("safety_b")[:])
    for field, size in (("toyota_steer_max", ffi.sizeof("int")), ("current_safety_param_sp", ffi.sizeof("uint16_t"))):
      at = ffi.offsetof("SafetyCopy", "setup") + ffi.offsetof("SafetySetup", field)
      copy_a[at:at + size] = bytes(size)
    return bytes(copy_a)

  def test_every_code(self):
    # all 64 codes: the limit in both redundant copies, the same L as the Python decode, and L passes while L + 1 is blocked
    for code in range(64):
      limit = 1500 + 50 * code if 1 <= code <= 46 else 1500
      self.assertEqual(limit, torque_cap_from_safety_param(code << 7), code)
      safety = self._init(code << 7)
      self.assertEqual(limit, safety.safety_a.setup.toyota_steer_max, code)
      self.assertEqual(limit, safety.safety_b.setup.toyota_steer_max, code)
      self._assert_limit(safety, limit, code)

  def test_codes_0_and_47_to_63_hold_1500(self):
    for code in (0, *range(47, 64)):
      for other_sp in (0, BRAKE_HOLD | BRAKE_HOLD_RES):
        self._assert_limit(self._init(other_sp | (code << 7)), 1500, (code, other_sp))

  def test_limit_is_the_same_at_every_speed(self):
    # no speed lookup (dynamic_max_torque stays false): L passes and L + 1 is blocked from standstill to highway speed
    packer = CANPackerSafety("toyota_nodsu_pt_generated")
    for code_sp, limit in ((0, 1500), (TORQUE_CAP_2100, 2100), (TORQUE_CAP_3800, 3800)):
      safety = self._init(code_sp)
      for speed in (0., 1., 5., 10., 20., 30., 40.):  # m/s
        for _ in range(common.MAX_SAMPLE_VALS):
          speed_msg = packer.make_can_msg_safety("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": speed * 3.6 for w in ("FR", "FL", "RR", "RL")})
          self.assertTrue(safety.safety_rx_hook(speed_msg))
        self.assertAlmostEqual(speed, safety.get_vehicle_speed_min(), delta=0.1)
        self._assert_limit(safety, limit, (limit, speed))

  def test_reinit_never_keeps_a_stale_limit(self):
    # every init latches its own code, lower, higher, invalid or none
    for code_sp, limit in ((TORQUE_CAP_3800, 3800), (0, 1500), (TORQUE_CAP_2100, 2100), (TORQUE_CAP_CODE_63, 1500),
                           (TORQUE_CAP_3800, 3800), (TORQUE_CAP_2100, 2100)):
      self._assert_limit(self._init(code_sp), limit, code_sp)

    # through another safety mode and back to Toyota without a code
    safety = self._init(TORQUE_CAP_3800)
    safety.set_current_safety_param_sp(0)
    safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    self._assert_limit(self._init(0), 1500)

  def test_code_changes_nothing_else(self):
    # with a code set, init leaves all of the state and setup as without one, except the latched limit (and the SP carrying it)
    both = BRAKE_HOLD | BRAKE_HOLD_RES
    configs = [
      (73, 0), (73, both), (73, BRAKE_HOLD), (73, BRAKE_HOLD_RES),
      (73, both | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU), (73, both | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR),
      (73 | ToyotaSafetyFlags.LTA, both), (73 | ToyotaSafetyFlags.ALT_BRAKE, both), (73 | ToyotaSafetyFlags.SECOC, both),
      (73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL, both | ToyotaSafetyFlagsSP.ENHANCED_BSM),
    ]
    for param, param_sp in configs:
      without_code = self._snapshot(param, param_sp)
      for code_sp in (TORQUE_CAP_2100, TORQUE_CAP_3800, TORQUE_CAP_CODE_63):
        self.assertEqual(without_code, self._snapshot(param, param_sp | code_sp), (param, param_sp, code_sp))

  def test_brake_hold_with_a_code(self):
    # the car's own SP plus a code: the brake-hold flags and both hand-backs as before, and the code's limit
    both = BRAKE_HOLD | BRAKE_HOLD_RES
    for code_sp, limit in ((TORQUE_CAP_2100, 2100), (TORQUE_CAP_3800, 3800), (TORQUE_CAP_CODE_63, 1500)):
      self.assertEqual((True, True), self._setup_flags(73, both | code_sp))
      self.assertEqual((True, False), self._setup_flags(73, BRAKE_HOLD | code_sp))
      self.assertEqual((False, False), self._setup_flags(73, code_sp))
      self.assertEqual([True, True], self._grants(73, both | code_sp))
      self.assertEqual([True, False], self._grants(73, BRAKE_HOLD | code_sp))
      self.assertEqual([False, False], self._grants(73, code_sp))
      self._assert_limit(self._init(both | code_sp), limit, code_sp)


# HL-FEAT(low-set-speed): the comma's number on the dash, see opendbc/sunnypilot/car/toyota/low_set_speed.py (THE DASH
# NUMBER). The panda keeps the car's latest 0x399 frame and allows that frame back with only byte3 (the number the cluster
# shows) lowered, at most 30 times per frame of the car's
DASH_SPEED = ToyotaSafetyFlagsSP.DASH_SPEED
DASH_SENDS = 30
DASH_FRAME = (0x10, 0x66, 0x00, 25, 0x00, 0x00, 0x00, 0x00)  # main on, active, three lines, the car's 25


def dash_msg(frame=DASH_FRAME, bus=0, length=8, number=None):
  """0x399 PCM_CRUISE_SM as the car sends it, or with byte3 replaced by number."""
  dat = bytearray(frame)
  if number is not None:
    dat[3] = number
  return libsafety_py.make_CANPacket(0x399, bus, bytes(dat)[:length])


class ToyotaDashSpeedTestBase(TestToyotaSafetyBase):
  """Rule tests. Each condition of the allowance has a test that differs from an allowed send in that condition alone
  (mutation.py has no &&/|| mutator, so these negative tests are what shows each condition is needed)."""

  TX_MSGS = TOYOTA_COMMON_TX_MSGS + TOYOTA_COMMON_LONG_TX_MSGS + [[0x399, 0]]

  def _pcm_cruise_msg(self, active: bool, state: int = 8, gas: bool = False):
    return self.packer.make_can_msg_safety("PCM_CRUISE", 0, {"CRUISE_ACTIVE": active, "CRUISE_STATE": state, "GAS_RELEASED": not gas})

  def _state(self):
    return self.safety.safety_a.state

  def _ignore_frequency_check_msgs(self):
    # 0x399 comes at ~1 Hz, under the 10 Hz minimum: exempt from the frequency check (and from liveness)
    return super()._ignore_frequency_check_msgs() + [dash_msg(DASH_FRAME)]

  def _sends_left(self):
    self.assertEqual(self.safety.safety_a.state.toyota_dash_sends_left, self.safety.safety_b.state.toyota_dash_sends_left)
    return self.safety.safety_a.state.toyota_dash_sends_left

  def _ready(self, frame=DASH_FRAME):
    """openpilot engaged: moving, the cruise active, accelerator and brake up, the car's frame in."""
    self._rx(self._speed_msg(5))
    self._rx(self._user_brake_msg(False))
    self._rx(self._pcm_cruise_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())  # cruise rising edge
    self.assertTrue(self._rx(dash_msg(frame)))

  def _show(self, number=14, frame=DASH_FRAME, bus=0, length=8):
    return self._tx(dash_msg(frame, bus, length, number))

  def _other_traffic(self):
    """What else goes by between two frames of the car's: its other checked messages in, and the comma's own accel, steer,
    LTA and HUD sends out."""
    for msg in (self._speed_msg(5), self._torque_meas_msg(0), self._pcm_cruise_msg(True), self._user_brake_msg(False),
                self._acc_state_msg(True), self._lkas_hud_msg(0, 0)):
      self.assertTrue(self._rx(msg))
    for msg in (self._accel_msg(0.5), self._torque_cmd_msg(0), self._lta_msg(0, 0, 0, 0),
                self.packer.make_can_msg_safety("LKAS_HUD", 0, {})):
      self.assertTrue(self._tx(msg))

  def _other_state(self):
    """Copy A without the kept frame, its send count and the RX status."""
    ffi = libsafety_py.ffi
    buf = bytearray(common.state_buffer("safety_a")[:])
    base = ffi.offsetof("SafetyCopy", "state")
    for field, size in (("toyota_dash_frame", 8), ("toyota_dash_sends_left", 1),
                        ("rx_status", ffi.sizeof(self.safety.safety_a.state.rx_status))):
      at = base + ffi.offsetof("SafetyState", field)
      buf[at:at + size] = bytes(size)
    return bytes(buf)

  def test_setup(self):
    self.assertTrue(self.safety.safety_a.setup.toyota_dash_speed)
    self.assertTrue(self.safety.safety_b.setup.toyota_dash_speed)
    self.assertEqual(0, self._sends_left())
    self.assertEqual(bytes(8), bytes(self._state().toyota_dash_frame))

  def test_dash_rx_check_is_liveness_exempt(self):
    # a missing 0x399 only costs the comma's number: never seen, or seen and then silent, it must not exit controls
    cfg = self.safety.safety_a.setup.current_safety_config
    addrs = [cfg.rx_checks[i].msg[0].addr for i in range(self.safety.get_rx_checks_len())]
    self.assertEqual(1, addrs.count(0x399))
    m = cfg.rx_checks[addrs.index(0x399)].msg[0]
    self.assertEqual((0, 8, 1), (m.bus, m.len, m.frequency))
    self.assertTrue(m.ignore_lag_check and m.ignore_frequency_check and m.ignore_checksum and m.ignore_counter and m.ignore_quality_flag)

    for seen in (False, True):
      with self.subTest(seen=seen):
        self._reset_safety_hooks()
        if seen:
          self._rx(dash_msg())
        for t in (int(1e6), int(12e6), int(100e6)):
          self.safety.set_timer(t)
          for msg in (self._speed_msg(0), self._torque_meas_msg(0), self._pcm_status_msg(True), self._user_brake_msg(False),
                      self._acc_state_msg(True), self._lkas_hud_msg(0, 0)):
            self._rx(msg)
          self.safety.set_controls_allowed(True)
          self.safety.safety_tick()
          self.assertTrue(self.safety.get_controls_allowed())

  def test_lda_button_message_staleness_is_harmless(self):
    # safety_config_valid() wants every check seen once: 0x399 is liveness-exempt like 0x412, so it may then go silent
    self._rx(dash_msg())
    super().test_lda_button_message_staleness_is_harmless()

  def test_rx_reads_only_signal_bits(self):
    # 0x399 is kept whole (the comma may only send back what the car sent), so every bit of it is read. The generic test
    # runs on the other RX checked msgs; for 0x399, the kept frame is all that a frame's bits may change
    builders = self._rx_check_builders
    self._rx_check_builders = lambda: [b for b in builders() if b[1].addr != 0x399]
    super().test_rx_reads_only_signal_bits()
    del self._rx_check_builders
    self.assertEqual(1, len([b for b in self._rx_check_builders() if b[1].addr == 0x399]))

    states, frames = [], []
    for frame in (bytes(8), b"\xFF" * 8):
      self._reset_safety_hooks()
      self.assertTrue(self._rx(dash_msg(frame)))
      states.append(self._other_state())
      frames.append(bytes(self._state().toyota_dash_frame))
    self.assertEqual(states[0], states[1])
    self.assertEqual([bytes(8), b"\xFF" * 8], frames)

  def test_a_lower_number_is_allowed(self):
    self._ready()
    self.assertTrue(self._show(14))

  def test_thirty_sends_for_each_frame_of_the_car(self):
    self._ready()
    self.assertEqual(DASH_SENDS, self._sends_left())
    self.assertEqual([True] * DASH_SENDS + [False, False], [self._show() for _ in range(DASH_SENDS + 2)])
    self.assertEqual(0, self._sends_left())
    self._rx(dash_msg())
    self.assertEqual([True] * DASH_SENDS + [False], [self._show() for _ in range(DASH_SENDS + 1)])

  def test_only_the_cars_own_frame_refills_the_sends(self):
    # thirty for each 0x399 frame whatever else goes by in between, with sends left or with none: no other message of the
    # car's and no send of the comma's own buys another one
    self._ready()
    for n in range(DASH_SENDS + 3):
      self._other_traffic()
      self.assertEqual(n < DASH_SENDS, self._show())
      self._other_traffic()
      self.assertEqual(max(DASH_SENDS - n - 1, 0), self._sends_left())
    self._rx(dash_msg())
    self.assertEqual(DASH_SENDS, self._sends_left())
    self.assertTrue(self._show())

  def test_sends_do_not_add_up(self):
    self._ready()
    for _ in range(10):
      self._rx(dash_msg())
    self.assertEqual(DASH_SENDS, self._sends_left())
    self.assertEqual([True] * DASH_SENDS + [False], [self._show() for _ in range(DASH_SENDS + 1)])

  def test_a_refused_send_uses_nothing_up(self):
    self._ready()
    self.assertTrue(self._show())
    for _ in range(5):
      self.assertFalse(self._show(26))
      self.assertFalse(self._show(0))
      self.assertFalse(self._show(frame=(0x10, 0x62, 0x00, 25, 0, 0, 0, 0)))
    self.assertEqual(DASH_SENDS - 1, self._sends_left())

  def test_nothing_before_the_cars_first_frame(self):
    self._rx(self._speed_msg(5))
    self._rx(self._pcm_cruise_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    for number in (0, 1, 14, 25):
      self.assertFalse(self._show(number), number)
      self.assertFalse(self._show(number, frame=bytes(8)), number)  # nor anything built on the empty frame

  def test_not_without_controls_allowed(self):
    self._ready()
    self.safety.set_controls_allowed(False)
    self.assertFalse(self._show())
    self.assertEqual(DASH_SENDS, self._sends_left())
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._show())

  def test_not_with_the_cruise_off(self):
    self._ready()
    self._rx(self._pcm_cruise_msg(False, 0))
    self.assertFalse(self.safety.get_controls_allowed())
    self.safety.set_controls_allowed(True)  # the falling edge's own exit aside
    self.assertFalse(self.safety.get_cruise_engaged_prev())
    self.assertFalse(self._show())
    self._rx(self._pcm_cruise_msg(True))
    self.assertTrue(self._show())

  def test_not_after_a_brake(self):
    # the brake ends controls (and on the car the cruise): the number goes with them
    self._ready()
    self._rx(self._user_brake_msg(True))
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self._show())

  def test_the_accelerator_does_not_stop_it(self):
    # controls stay allowed with the accelerator down (only longitudinal stops): the cruise and its number stay
    self._ready()
    self._rx(self._pcm_cruise_msg(True, gas=True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_longitudinal_allowed())
    self.assertTrue(self._show())

  def test_standing_too(self):
    self._ready()
    self._rx(self._speed_msg(0))
    self.assertFalse(self.safety.get_vehicle_moving())
    self.assertTrue(self._show())

  def test_not_with_a_relay_malfunction(self):
    self._ready()
    self.safety.set_relay_malfunction(True)
    self.assertFalse(self._show())

  def test_byte3_from_1_up_to_the_cars_own(self):
    for car in (0, 1, 18, 25, 130, 255):
      self._reset_safety_hooks()
      frame = (0x10, 0x66, 0x00, car, 0, 0, 0, 0)
      self._ready(frame)
      allowed = []
      for n in range(256):
        self._rx(dash_msg(frame))  # a new frame of the car's for each try: the count is not what this tests
        allowed += [n] if self._show(n, frame) else []
      self.assertEqual(list(range(1, car + 1)), allowed, car)

  def test_the_other_bytes_are_the_cars(self):
    self._ready()
    rng = random.Random(0x399)
    for _ in range(25):
      frame = tuple(rng.randrange(256) if i != 3 else rng.randrange(2, 256) for i in range(8))
      self._rx(dash_msg(frame))
      for byte in (0, 1, 2, 4, 5, 6, 7):
        for bit in range(8):
          changed = list(frame)
          changed[byte] ^= 1 << bit
          self.assertFalse(self._show(1, tuple(changed)), (frame, byte, bit))
      self.assertEqual(DASH_SENDS, self._sends_left())
      self.assertTrue(self._show(1, frame), frame)
      self.assertTrue(self._show(frame[3], frame), frame)

  def test_a_new_frame_replaces_the_one_before(self):
    self._ready()
    newer = (0x10, 0x46, 0x00, 26, 0, 0, 0, 0)  # two lines now, and 26
    self._rx(dash_msg(newer))
    self.assertFalse(self._show(14))  # built on the frame before
    self.assertTrue(self._show(14, newer))

  def test_the_cars_armed_frame_stops_it(self):
    # after a brake or cancel the car's own frame says armed (2): a copy still saying active no longer matches
    self._ready()
    self.assertTrue(self._show())
    for frame in ((0x10, 0x62, 0x00, 25, 0, 0, 0, 0), (0x00, 0x60, 0x00, 25, 0, 0, 0, 0), (0x10, 0xE6, 0x00, 25, 0, 0, 0, 0)):
      self._rx(dash_msg(frame))  # armed, main off, the ACC fault bit
      self.assertFalse(self._show(), frame)
    self._rx(dash_msg())
    self.assertTrue(self._show())

  def test_the_cars_frame_is_kept_only_from_bus_0_with_8_bytes(self):
    self._rx(self._speed_msg(5))
    self._rx(self._pcm_cruise_msg(True))
    for msg in (dash_msg(bus=1), dash_msg(bus=2), dash_msg(length=7)):
      self._rx(msg)
      self.assertEqual(0, self._sends_left())
      self.assertEqual(bytes(8), bytes(self._state().toyota_dash_frame))
      self.assertFalse(self._show())
    self._rx(dash_msg())
    self.assertEqual(bytes(DASH_FRAME), bytes(self._state().toyota_dash_frame))
    self.assertEqual(bytes(DASH_FRAME), bytes(self.safety.safety_b.state.toyota_dash_frame))

  def test_sent_only_to_bus_0_with_8_bytes(self):
    self._ready()
    self.assertFalse(self._show(bus=1))
    self.assertFalse(self._show(bus=2))
    self.assertFalse(self._show(length=7))
    self.assertEqual(DASH_SENDS, self._sends_left())
    self.assertTrue(self._show())

  def test_an_init_forgets_the_cars_frame(self):
    self._ready()
    self._reset_safety_hooks()
    self.assertEqual(0, self._sends_left())
    self.assertEqual(bytes(8), bytes(self._state().toyota_dash_frame))
    self._rx(self._speed_msg(5))
    self._rx(self._pcm_cruise_msg(True))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertFalse(self._show())  # the frame from before the init is not enough
    self._rx(dash_msg())
    self.assertTrue(self._show())

  def test_the_lever_is_never_sent(self):
    # the r90 "-" press on 0x361 is gone: not in the TX list, whatever the car's lever frame was
    self._ready()
    for byte0 in (0x86, 0x96, 0xA6):
      self._rx(libsafety_py.make_CANPacket(0x361, 0, bytes((byte0, 0x2A, 0, 0, 0x56, 28, 27, 0x64))))
      self.assertFalse(self._tx(libsafety_py.make_CANPacket(0x361, 0, bytes((0x96, 0x2A, 0, 0, 0x56, 28, 27, 0x64)))))

  def test_the_cars_frames_change_nothing_else(self):
    # no frame of the car's, and no send of the comma's, touches controls, the cruise edge, MADS or anything else
    self._ready()
    before = self._other_state()
    rng = random.Random(1)
    for _ in range(200):
      self._rx(dash_msg(tuple(rng.randrange(256) for _ in range(8))))
      kept = bytes(self._state().toyota_dash_frame)
      self._show(max(kept[3], 1), kept)
    self.assertEqual(before, self._other_state())
    self.assertFalse(self.safety.get_relay_malfunction())

  def test_the_cars_frames_are_forwarded_and_no_relay_malfunction(self):
    self._ready()
    for _ in range(50):
      self._rx(dash_msg())
      self._rx(dash_msg(number=14))
    self.assertFalse(self.safety.get_relay_malfunction())
    self.assertEqual(2, self.safety.safety_fwd_hook(0, 0x399))
    self.assertEqual(0, self.safety.safety_fwd_hook(2, 0x399))


class TestToyotaDashSpeedSafety(ToyotaDashSpeedTestBase, TestToyotaSafetyTorque):
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = DASH_SPEED


class TestToyotaDashSpeedBrakeHoldSafety(ToyotaDashSpeedTestBase, ToyotaBrakeHoldTestBase, TestToyotaSafetyTorque):
  """Both features on, as on the Highlander: each one's rule tests with the other's flag set (0x361 and 0x399 checked)."""
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = DASH_SPEED | BRAKE_HOLD | BRAKE_HOLD_RES

  def test_lda_button_message_staleness_is_harmless(self):
    # both liveness-exempt checks seen once
    self._rx(libsafety_py.make_CANPacket(0x361, 0, bytes((0x86, 0x2A, 0, 0, 0x56, 28, 27, 0x64))))
    super().test_lda_button_message_staleness_is_harmless()

  def test_rx_reads_only_signal_bits(self):
    # the brake-hold base reads 0x361 bit by bit as usual; 0x399 is kept whole (ToyotaDashSpeedTestBase)
    ToyotaDashSpeedTestBase.test_rx_reads_only_signal_bits(self)

  def test_res_hand_back_with_the_dash_on(self):
    # 0x361 and 0x399 in the same RX set: a RES exit from the hold is still granted, and the kept 0x399 frame untouched
    self._rx(dash_msg())
    self._enter_hold()
    self._rx(self._pcm_cruise_msg(True, 11))
    self.assertFalse(self.safety.get_controls_allowed())
    self._rx(libsafety_py.make_CANPacket(0x361, 0, bytes((0xA6, 0x2A, 0, 0, 0x56, 28, 27, 0x64))))
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(bytes(DASH_FRAME), bytes(self._state().toyota_dash_frame))
    self.assertTrue(self._show())


class TestToyotaDashSpeedAcceleratorHoldSafety(ToyotaDashSpeedTestBase, TestToyotaSafetyTorque):
  """The dash with the accelerator-only hand-back (no RES path): the 0x399 set without 0x361."""
  __test__ = True  # TestToyotaSafetyTorque is a parameterized_class template (__test__ = False)
  SAFETY_PARAM_SP = DASH_SPEED | BRAKE_HOLD


class TestToyotaDashSpeedConfigs(unittest.TestCase):
  """Where the flag must be inert, and what it changes where it is live. Like TestToyotaBrakeHoldConfigs, there is no
  setUp: each test sets the safety mode itself."""

  _grants = TestToyotaBrakeHoldConfigs._grants
  _setup_flags = TestToyotaBrakeHoldConfigs._setup_flags
  _init = TestToyotaTorqueCapConfigs._init
  _lka_tx = TestToyotaTorqueCapConfigs._lka_tx
  _assert_limit = TestToyotaTorqueCapConfigs._assert_limit

  BOTH_HOLD = BRAKE_HOLD | BRAKE_HOLD_RES
  LIVE = [(73, DASH_SPEED), (73, DASH_SPEED | BRAKE_HOLD | BRAKE_HOLD_RES), (73, DASH_SPEED | BRAKE_HOLD),
          (73, DASH_SPEED | BRAKE_HOLD_RES), (73, DASH_SPEED | TORQUE_CAP_2100), (73, DASH_SPEED | TORQUE_CAP_CODE_63),
          (88, DASH_SPEED)]
  INERT = [(73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL, DASH_SPEED), (73 | ToyotaSafetyFlags.SECOC, DASH_SPEED),
           (73 | ToyotaSafetyFlags.LTA, DASH_SPEED), (73 | ToyotaSafetyFlags.ALT_BRAKE, DASH_SPEED),
           (73, DASH_SPEED | ToyotaSafetyFlagsSP.UNSUPPORTED_DSU), (73, DASH_SPEED | ToyotaSafetyFlagsSP.GAS_INTERCEPTOR),
           (73 | ToyotaSafetyFlags.STOCK_LONGITUDINAL, DASH_SPEED | ToyotaSafetyFlagsSP.ENHANCED_BSM),
           (73 | ToyotaSafetyFlags.LTA, DASH_SPEED | BRAKE_HOLD | BRAKE_HOLD_RES),
           (73 | ToyotaSafetyFlags.SECOC | ToyotaSafetyFlags.STOCK_LONGITUDINAL, DASH_SPEED)]

  def _setup(self, param, param_sp):
    """After an init: (the setup flag, the TX list, the RX checked addresses)."""
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    self.assertEqual(safety.safety_a.setup.toyota_dash_speed, safety.safety_b.setup.toyota_dash_speed)
    cfg = safety.safety_a.setup.current_safety_config
    tx = [(m.addr, m.bus, m.len, bool(m.check_relay), bool(m.disable_static_blocking)) for m in (cfg.tx_msgs[i] for i in range(cfg.tx_msgs_len))]
    rx = [tuple(m.addr for m in cfg.rx_checks[i].msg) for i in range(cfg.rx_checks_len)]
    flag = bool(safety.safety_a.setup.toyota_dash_speed)
    safety.set_current_safety_param_sp(0)
    return flag, tx, rx

  def _sends(self, param, param_sp, n=DASH_SENDS + 1):
    """Whether the lowered frame goes out with everything the rule asks for in place: the car's frame in, controls
    allowed, the cruise engaged. The last two are set directly, as these configs read them from different msgs."""
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    safety.safety_rx_hook(dash_msg())
    safety.set_controls_allowed(True)
    safety.set_cruise_engaged_prev(True)
    kept = safety.safety_a.state.toyota_dash_sends_left
    self.assertEqual(DASH_SENDS if safety.safety_a.setup.toyota_dash_speed else 0, kept, (param, param_sp))  # no frame without the flag
    sent = [bool(safety.safety_tx_hook(dash_msg(number=14))) for _ in range(n)]
    self.assertFalse(safety.safety_redundancy_fault, (param, param_sp))
    safety.set_current_safety_param_sp(0)
    return sent

  def _snapshot(self, param, param_sp, blank):
    """All of copy A as toyota_init left it (see TestToyotaTorqueCapConfigs._snapshot), with these setup fields blanked."""
    ffi = libsafety_py.ffi
    safety = libsafety_py.libsafety
    safety.init_tests()
    safety.set_current_safety_param_sp(param_sp)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    copy_a = bytearray(common.state_buffer("safety_a")[:])
    self.assertEqual(bytes(copy_a), common.state_buffer("safety_b")[:])
    sizes = {"current_safety_param_sp": ffi.sizeof("uint16_t"), "toyota_dash_speed": ffi.sizeof("bool"),
             "current_safety_config": ffi.sizeof("safety_config")}
    for field in blank:
      at = ffi.offsetof("SafetyCopy", "setup") + ffi.offsetof("SafetySetup", field)
      copy_a[at:at + sizes[field]] = bytes(sizes[field])
    safety.set_current_safety_param_sp(0)
    return bytes(copy_a)

  def test_flag_bit(self):
    self.assertEqual(0x40, DASH_SPEED)
    self.assertEqual(1500, torque_cap_from_safety_param(DASH_SPEED))  # outside the torque limit's code
    for other in (ToyotaSafetyFlagsSP.UNSUPPORTED_DSU, ToyotaSafetyFlagsSP.GAS_INTERCEPTOR, ToyotaSafetyFlagsSP.ENHANCED_BSM,
                  BRAKE_HOLD, BRAKE_HOLD_RES, TORQUE_CAP_CODE_63):
      self.assertEqual(0, DASH_SPEED & other, other)
    self.assertFalse(hasattr(ToyotaSafetyFlagsSP, "LEVER_MINUS"))  # the r90 "-" press's name for the bit is gone

  def test_live(self):
    for param, param_sp in self.LIVE:
      flag, tx, rx = self._setup(param, param_sp)
      self.assertTrue(flag, (param, param_sp))
      self.assertEqual([(0x399, 0, 8, False, False)], [m for m in tx if m[0] == 0x399], (param, param_sp))
      self.assertEqual([], [m for m in tx if m[0] == 0x361], (param, param_sp))
      self.assertEqual(1, len([r for r in rx if 0x399 in r]), (param, param_sp))
      self.assertEqual([True] * DASH_SENDS + [False], self._sends(param, param_sp), (param, param_sp))

  def test_off_without_the_flag(self):
    for param, param_sp in self.LIVE:
      param_sp &= ~DASH_SPEED
      flag, tx, rx = self._setup(param, param_sp)
      self.assertFalse(flag, (param, param_sp))
      self.assertEqual([], [m for m in tx if m[0] in (0x399, 0x361)], (param, param_sp))
      self.assertEqual([], [r for r in rx if 0x399 in r], (param, param_sp))
      res_path = (param_sp & self.BOTH_HOLD) == self.BOTH_HOLD  # the RES hand-back has its own use for 0x361
      self.assertEqual(int(res_path), len([r for r in rx if 0x361 in r]), (param, param_sp))
      self.assertEqual([False] * 3, self._sends(param, param_sp, 3), (param, param_sp))

  def test_inert(self):
    # stock longitudinal, SecOC, the gas interceptor, LTA, the alt brake msg and a DSU-less car: the flag does nothing
    for param, param_sp in self.INERT:
      flag, tx, rx = self._setup(param, param_sp)
      self.assertFalse(flag, (param, param_sp))
      self.assertEqual([], [m for m in tx if m[0] in (0x399, 0x361)], (param, param_sp))
      self.assertEqual([], [r for r in rx if 0x399 in r], (param, param_sp))
      self.assertEqual([False] * 3, self._sends(param, param_sp, 3), (param, param_sp))

  def test_inert_flag_changes_nothing_at_all(self):
    for param, param_sp in self.INERT:
      without = self._snapshot(param, param_sp & ~DASH_SPEED, ("current_safety_param_sp",))
      self.assertEqual(without, self._snapshot(param, param_sp, ("current_safety_param_sp",)), (param, param_sp))
      self.assertEqual(self._setup(param, param_sp & ~DASH_SPEED), self._setup(param, param_sp), (param, param_sp))

  def test_live_flag_changes_only_its_own_setup(self):
    # the flag, and the TX list and RX checks it selects. Everything else init leaves as without it
    blank = ("current_safety_param_sp", "toyota_dash_speed", "current_safety_config")
    for param, param_sp in self.LIVE:
      without = self._snapshot(param, param_sp & ~DASH_SPEED, blank)
      self.assertEqual(without, self._snapshot(param, param_sp, blank), (param, param_sp))

  def test_tx_list_is_the_longitudinal_one_plus_0x399(self):
    for param, param_sp in self.LIVE:
      _, tx, _ = self._setup(param, param_sp)
      _, tx_without, _ = self._setup(param, param_sp & ~DASH_SPEED)
      self.assertEqual(tx_without + [(0x399, 0, 8, False, False)], tx, (param, param_sp))

  def test_rx_checks_are_the_plain_or_res_sets_plus_0x399(self):
    _, _, plain = self._setup(73, 0)
    _, _, res = self._setup(73, self.BOTH_HOLD)
    self.assertEqual(plain + [(0x361, 0, 0)], res)
    for param, param_sp in self.LIVE:
      if param == 73:
        base = res if (param_sp & self.BOTH_HOLD) == self.BOTH_HOLD else plain
        self.assertEqual(base + [(0x399, 0, 0)], self._setup(param, param_sp)[2], (param, param_sp))

  def test_the_other_features_with_the_flag(self):
    both = self.BOTH_HOLD
    self.assertEqual((True, True), self._setup_flags(73, both | DASH_SPEED))
    self.assertEqual((True, False), self._setup_flags(73, BRAKE_HOLD | DASH_SPEED))
    self.assertEqual((False, False), self._setup_flags(73, DASH_SPEED))
    self.assertEqual([True, True], self._grants(73, both | DASH_SPEED))
    self.assertEqual([True, False], self._grants(73, BRAKE_HOLD | DASH_SPEED))
    self.assertEqual([False, False], self._grants(73, DASH_SPEED))
    for code_sp, limit in ((0, 1500), (TORQUE_CAP_2100, 2100), (TORQUE_CAP_3800, 3800), (TORQUE_CAP_CODE_63, 1500)):
      self._assert_limit(self._init(DASH_SPEED | code_sp), limit, code_sp)
      self._assert_limit(self._init(DASH_SPEED | both | code_sp), limit, code_sp)

  def test_no_frame_is_kept_without_the_flag(self):
    # with only the brake hold on (0x361 checked, 0x399 not), nothing is kept and nothing may be sent
    safety = libsafety_py.libsafety
    for param_sp in (self.BOTH_HOLD, self.BOTH_HOLD | TORQUE_CAP_2100, 0):
      safety.init_tests()
      safety.set_current_safety_param_sp(param_sp)
      safety.set_safety_hooks(CarParams.SafetyModel.toyota, 73)
      for frame in (DASH_FRAME, (0x10, 0x62, 0, 40, 0, 0, 0, 0)):
        safety.safety_rx_hook(dash_msg(frame))
        self.assertEqual(0, safety.safety_a.state.toyota_dash_sends_left, param_sp)
        self.assertEqual(0, safety.safety_b.state.toyota_dash_sends_left, param_sp)
        self.assertEqual(bytes(8), bytes(safety.safety_a.state.toyota_dash_frame), param_sp)
      safety.set_current_safety_param_sp(0)

  def test_reinit_never_keeps_the_flag(self):
    for param_sp, live in ((DASH_SPEED, True), (0, False), (DASH_SPEED | self.BOTH_HOLD, True), (self.BOTH_HOLD, False),
                           (DASH_SPEED, True)):
      self.assertEqual(live, self._setup(73, param_sp)[0], param_sp)
      self.assertEqual([True] * DASH_SENDS + [False] if live else [False] * (DASH_SENDS + 1), self._sends(73, param_sp), param_sp)

    # through another safety mode and back to Toyota without the flag
    safety = libsafety_py.libsafety
    safety.set_current_safety_param_sp(DASH_SPEED)
    safety.set_safety_hooks(CarParams.SafetyModel.toyota, 73)
    safety.set_current_safety_param_sp(0)
    safety.set_safety_hooks(CarParams.SafetyModel.noOutput, 0)
    self.assertEqual([False] * 3, self._sends(73, 0, 3))


if __name__ == "__main__":
  unittest.main()
