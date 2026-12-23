"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.car.carlog import carlog
from opendbc.can.parser import CANParser
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.values import CAR, ToyotaFlags
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_PUBLISH_FRAMES, BrakeHoldExitRule
from opendbc.sunnypilot.car.toyota.enhanced_bsm import EnhancedBsmCarState
from opendbc.sunnypilot.car.toyota.low_set_speed import LowSetSpeed, floor_from_flags  # HL-FEAT(low-set-speed)
from opendbc.sunnypilot.car.toyota.outside_temp import MESSAGE as OUTSIDE_TEMP_MESSAGE  # HL-FEAT(weather-caution)
from opendbc.sunnypilot.car.toyota.outside_temp import OutsideTemp, outside_temp_supported
from opendbc.sunnypilot.car.toyota.road_sign import RoadSign  # HL-FEAT(stop-sign)
from opendbc.sunnypilot.car.toyota.slip_pause import SlipPause, slip_pause_supported  # HL-FEAT(slip-pause)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

TRAFFIC_SIGNAL_MAP = {
  1: "kph",
  36: "mph",
  65: "No overtake",
  66: "No overtake"
}

ZSS_DIFF_THRESHOLD = 4
ZSS_MAX_THRESHOLD = 10


class CarStateExt:
  def __init__(self, CP, CP_SP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.enhanced_bsm = EnhancedBsmCarState()

    self.acc_type = 1
    self.zss_compute = False
    self.zss_cruise_active_last = False
    self.zss_angle_offset = 0.
    self.zss_threshold_count = 0

    # HL-FEAT(brake-hold): the hand-back rule, fed with the raw frames of each update in arrival order (brake_hold_feed)
    self.brake_hold = bool(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD)
    self.brake_hold_res = self.brake_hold and bool(CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES)
    self.brake_hold_rule = BrakeHoldExitRule(self.brake_hold_res)
    self.brake_hold_frames_grant = False
    self.brake_hold_grant = False
    self.brake_hold_grant_publish = 0

    # HL-FEAT(low-set-speed): the comma's own cruise ceiling below the car's lowest set speed. One rule per drive, only
    # with the setting latched at car start; fed with each update's raw frames like the brake-hold rule (low_set_speed_feed)
    self.low_set_speed: LowSetSpeed | None = None
    if CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED:
      self.low_set_speed = LowSetSpeed(floor_from_flags(CP_SP.flags), bool(CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED_DASH))

    # HL-FEAT(stop-sign): the camera's own stop-sign report (0x36D, raw frames), on the measured car only; read-only
    self.road_sign: RoadSign | None = RoadSign() if CP.carFingerprint == CAR.TOYOTA_HIGHLANDER_TSS2 else None

    # HL-FEAT(slip-pause): the slip indicator rule, one per drive, on the measured car only. Not latched at car start: its
    # setting may change while driving, so card writes it to the rule's `enabled` (off until card does)
    self.slip_pause: SlipPause | None = SlipPause() if slip_pause_supported(CP) else None

    # HL-FEAT(weather-caution): the car's own outside temperature, on the measured car only; read-only
    self.outside_temp: OutsideTemp | None = OutsideTemp() if outside_temp_supported(CP) else None

    """Initialize traffic signal variables"""
    self._tsgn1 = None
    self._spdval1 = None
    self._splsgn1 = None
    self._tsgn2 = None
    self._splsgn2 = None
    self._tsgn3 = None
    self._splsgn3 = None
    self._tsgn4 = None
    self._splsgn4 = None

  @staticmethod
  def get_parser(CP, CP_SP, pt_messages) -> None:
    if CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM:
      pt_messages.append(("DEBUG", float('nan')))
    # HL-FEAT(weather-caution): registered here with no alive check, so that this comfort reading can never make the
    # bus read invalid: a message first met through cp.vl[...] would get the check and a 10 period timeout
    if outside_temp_supported(CP):
      pt_messages.append((OUTSIDE_TEMP_MESSAGE, float('nan')))

  @staticmethod
  def traffic_signal_description(tsgn):
    """Get description for traffic signal code"""
    desc = TRAFFIC_SIGNAL_MAP.get(int(tsgn))
    return f'{tsgn}: {desc}' if desc is not None else f'{tsgn}'

  def update_traffic_signals(self, cp_cam):
    """Update traffic signals with error handling"""
    try:
      # Add error handling for missing RSA messages
      tsgn1 = cp_cam.vl.get("RSA1", {}).get('TSGN1', 0)
      spdval1 = cp_cam.vl.get("RSA1", {}).get('SPDVAL1', 0)
      splsgn1 = cp_cam.vl.get("RSA1", {}).get('SPLSGN1', 0)
      tsgn2 = cp_cam.vl.get("RSA1", {}).get('TSGN2', 0)
      splsgn2 = cp_cam.vl.get("RSA1", {}).get('SPLSGN2', 0)
      tsgn3 = cp_cam.vl.get("RSA2", {}).get('TSGN3', 0)
      splsgn3 = cp_cam.vl.get("RSA2", {}).get('SPLSGN3', 0)
      tsgn4 = cp_cam.vl.get("RSA2", {}).get('TSGN4', 0)
      splsgn4 = cp_cam.vl.get("RSA2", {}).get('SPLSGN4', 0)
    except (KeyError, AttributeError) as e:
      # Handle case where RSA messages are not available
      carlog.debug(f"RSA messages not available: {e}")
      return

    has_changed = tsgn1 != self._tsgn1 \
                  or spdval1 != self._spdval1 \
                  or splsgn1 != self._splsgn1 \
                  or tsgn2 != self._tsgn2 \
                  or splsgn2 != self._splsgn2 \
                  or tsgn3 != self._tsgn3 \
                  or splsgn3 != self._splsgn3 \
                  or tsgn4 != self._tsgn4 \
                  or splsgn4 != self._splsgn4

    self._tsgn1 = tsgn1
    self._spdval1 = spdval1
    self._splsgn1 = splsgn1
    self._tsgn2 = tsgn2
    self._splsgn2 = splsgn2
    self._tsgn3 = tsgn3
    self._splsgn3 = splsgn3
    self._tsgn4 = tsgn4
    self._splsgn4 = splsgn4

    if not has_changed:
      return

    carlog.debug('---- TRAFFIC SIGNAL UPDATE -----')
    if tsgn1 is not None and tsgn1 != 0:
      carlog.debug(f'TSGN1: {self.traffic_signal_description(tsgn1)}')
    if spdval1 is not None and spdval1 != 0:
      carlog.debug(f'SPDVAL1: {spdval1}')
    if splsgn1 is not None and splsgn1 != 0:
      carlog.debug(f'SPLSGN1: {splsgn1}')
    if tsgn2 is not None and tsgn2 != 0:
      carlog.debug(f'TSGN2: {self.traffic_signal_description(tsgn2)}')
    if splsgn2 is not None and splsgn2 != 0:
      carlog.debug(f'SPLSGN2: {splsgn2}')
    if tsgn3 is not None and tsgn3 != 0:
      carlog.debug(f'TSGN3: {self.traffic_signal_description(tsgn3)}')
    if splsgn3 is not None and splsgn3 != 0:
      carlog.debug(f'SPLSGN3: {splsgn3}')
    if tsgn4 is not None and tsgn4 != 0:
      carlog.debug(f'TSGN4: {self.traffic_signal_description(tsgn4)}')
    if splsgn4 is not None and splsgn4 != 0:
      carlog.debug(f'SPLSGN4: {splsgn4}')
    carlog.debug('------------------------')

  def calculate_speed_limit(self):
    """Calculate speed limit from traffic signals with validation"""
    # Check all traffic sign slots for speed limits, not just tsgn1
    for tsgn, spdval in [(self._tsgn1, self._spdval1),
                         (self._tsgn2, None),
                         (self._tsgn3, None),
                         (self._tsgn4, None)]:

      if tsgn == 1 and spdval is not None and 0 < spdval <= 200:  # Reasonable speed range
        return spdval * CV.KPH_TO_MS

      if tsgn == 36 and spdval is not None and 0 < spdval <= 120:  # Reasonable MPH range
        return spdval * CV.MPH_TO_MS

    return 0

  def brake_hold_feed(self, can_packets) -> None:
    """HL-FEAT(brake-hold): the raw frames of this update, before parsing (called from the Toyota CarInterface.update). The
    CANParser keeps each message's samples in order but not the order across messages inside one 10 ms update; the panda
    sees arrival order, so the rule reads the raw frames in that order (review fix, panda F1)."""
    self.brake_hold_frames_grant = self.brake_hold_rule.feed_frames(can_packets) or self.brake_hold_frames_grant

  def update_brake_hold(self, ret_sp: structs.CarStateSP) -> None:
    """HL-FEAT(brake-hold): this update's grant (from brake_hold_feed), raw for the car controller and published for
    selfdrived."""
    grant = self.brake_hold_frames_grant
    self.brake_hold_frames_grant = False
    self.brake_hold_grant = grant
    # published for BRAKE_HOLD_GRANT_PUBLISH_FRAMES updates: selfdrived reads carStateSP through a conflating SubMaster,
    # which can drop a one-update pulse. Any brake press withdraws it at once.
    if grant:
      self.brake_hold_grant_publish = BRAKE_HOLD_GRANT_PUBLISH_FRAMES
    elif self.brake_hold_rule.brake_pressed:
      self.brake_hold_grant_publish = 0
    ret_sp.brakeHoldExitGrant = self.brake_hold_grant_publish > 0
    self.brake_hold_grant_publish = max(self.brake_hold_grant_publish - 1, 0)

  def road_sign_feed(self, can_packets) -> None:
    """HL-FEAT(stop-sign): the raw frames of this update, before parsing (called from the Toyota CarInterface.update)."""
    self.road_sign.feed_frames(can_packets)

  def low_set_speed_feed(self, can_packets) -> None:
    """HL-FEAT(low-set-speed): the raw frames of this update, before parsing (called from the Toyota CarInterface.update):
    the rule reads every 0x361 sample in arrival order and keeps the car's latest 0x399 frame for the dash number."""
    self.low_set_speed.feed_frames(can_packets)

  def update_low_set_speed(self, ret: structs.CarState, ret_sp: structs.CarStateSP, cp: CANParser) -> None:
    """HL-FEAT(low-set-speed): one update of the rule on the car's own reports; what it holds is published for card (the
    ceiling), the UI (the red MAX box) and the drive logs. The car controller sends the rule's dash_frame, which carries
    exactly the published cruiseLowDash."""
    rule = self.low_set_speed
    miles = cp.vl["BODY_CONTROL_STATE_2"]["UNITS"] in (3, 4)  # 1 and 2 are km; 0 is no reading yet: no number to trust either
    rule.update(main_on=ret.cruiseState.available, cruise_active=ret.cruiseState.enabled, pcm_state=self.pcm_acc_status,
                dash_mph=int(cp.vl["PCM_CRUISE_SM"]["UI_SET_SPEED"]) if miles else None, v_ego=ret.vEgo,
                standstill=ret.standstill, gas_pressed=ret.gasPressed)
    ret_sp.cruiseLeverMinus, ret_sp.cruiseLeverPlus = rule.minus, rule.plus
    ret_sp.cruiseLowSpeed, ret_sp.cruiseLowSpeedCluster = rule.low_speed, rule.low_speed_cluster
    ret_sp.cruiseLowDash = rule.dash_show

  def update_slip_pause(self, ret: structs.CarState, ret_sp: structs.CarStateSP, cp: CANParser) -> None:
    """HL-FEAT(slip-pause): one update of the rule. vl_all holds the samples of this update only (none on most: 0x3B7 comes
    at about 3.3 Hz), which is how the rule tells a held value from a fresh one. The raw values are published whatever the
    setting; slipPause and slipCancel are False with it off."""
    rule = self.slip_pause
    rule.update(cp.vl_all["ESP_CONTROL"]["SLIP_LAMP"], cp.vl["BRAKE_MODULE"]["VSC_ACTIVE"] != 0,
                cp.vl["BRAKE_MODULE"]["ABS_ACTIVE"] != 0, ret.vEgo, ret.gasPressed)
    ret_sp.slipLamp, ret_sp.slipVscBit, ret_sp.slipAbsBit = rule.lamp_raw, rule.vsc_bit, rule.abs_bit
    ret_sp.slipPause, ret_sp.slipCancel = rule.pause, rule.cancel

  def update_outside_temp(self, ret_sp: structs.CarStateSP, cp: CANParser) -> None:
    """HL-FEAT(weather-caution): one update of the reading. vl_all holds the samples of this update only (none on most:
    0x3B0 comes once a second), which is how a held value is told from a fresh one."""
    reading = self.outside_temp
    samples = cp.vl_all[OUTSIDE_TEMP_MESSAGE]
    reading.update(samples["OUTSIDE_TEMP_RAW"], samples["OUTSIDE_TEMP_HALF"])
    ret_sp.outsideTempC, ret_sp.outsideTempValid = reading.temp_c, reading.valid

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser]) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    if self.brake_hold:
      self.update_brake_hold(ret_sp)

    if self.low_set_speed is not None:  # HL-FEAT(low-set-speed)
      self.update_low_set_speed(ret, ret_sp, cp)

    if self.road_sign is not None:  # HL-FEAT(stop-sign)
      self.road_sign.update()
      ret_sp.stopSignCam, ret_sp.roadSignCode = self.road_sign.stop_sign, self.road_sign.code

    if self.slip_pause is not None:  # HL-FEAT(slip-pause)
      self.update_slip_pause(ret, ret_sp, cp)

    if self.outside_temp is not None:  # HL-FEAT(weather-caution)
      self.update_outside_temp(ret_sp, cp)

    if self.CP_SP.flags & ToyotaFlagsSP.SMART_DSU:
      self.acc_type = 1

    if self.CP_SP.enableGasInterceptor:
      gas = (cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS"] + cp.vl["GAS_SENSOR"]["INTERCEPTOR_GAS2"]) // 2
      ret.gasPressed = gas > 805

    # ZSS support thanks to zorrobyte, ErichMoraga, and dragonpilot
    if self.CP_SP.flags & ToyotaFlagsSP.ZSS:
      zorro_steer = cp.vl["SECONDARY_STEER_ANGLE"]["ZORRO_STEER"]
      control_available = ret.cruiseState.available

      # Only compute ZSS offset when control is available
      if control_available and not self.zss_cruise_active_last:
        self.zss_threshold_count = 0
        self.zss_compute = True  # Control was just activated, so allow offset to be recomputed
      self.zss_cruise_active_last = control_available

      # Compute ZSS offset once we have meaningful angles
      if self.zss_compute and abs(ret.steeringAngleDeg) > 1e-3 and abs(zorro_steer) > 1e-3:
        self.zss_compute = False
        self.zss_angle_offset = zorro_steer - ret.steeringAngleDeg

      # Sanity checks
      steering_angle_deg = zorro_steer - self.zss_angle_offset
      if self.zss_threshold_count <= ZSS_MAX_THRESHOLD:
        if abs(ret.steeringAngleDeg - steering_angle_deg) > ZSS_DIFF_THRESHOLD:
          self.zss_threshold_count += 1
        else:
          ret.steeringAngleDeg = steering_angle_deg

    if self.CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM:
      left_blindspot, right_blindspot = self.enhanced_bsm.update(cp)
      ret.leftBlindspot |= left_blindspot
      ret.rightBlindspot |= right_blindspot

    # Update traffic signals and speed limit
    self.update_traffic_signals(cp_cam)
    ret_sp.speedLimit = self.calculate_speed_limit()

    # HL-FEAT(bsm-approaching): expose the radar's fast-approaching bits separately. Upstream
    # ORs L/R_APPROACHING into left/rightBlindspot (car/toyota/carstate.py) — right for
    # lane-change blocking, but it erases the adjacent-vs-approaching distinction the
    # approaching-vehicle audible alert keys on.
    if self.CP.flags & ToyotaFlags.HAS_BSM:  # enableBsm is deprecated upstream (#3788); Toyota sets HAS_BSM
      ret_sp.leftBlindspotApproaching = cp.vl["BSM"]["L_APPROACHING"] == 1
      ret_sp.rightBlindspotApproaching = cp.vl["BSM"]["R_APPROACHING"] == 1
