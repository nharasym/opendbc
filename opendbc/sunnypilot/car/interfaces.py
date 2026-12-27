"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import json
import os
import numpy as np
from typing import NamedTuple
from collections.abc import Callable

from opendbc.car import structs
from opendbc.car.can_definitions import CanRecvCallable, CanSendCallable
from opendbc.car.chrysler.values import ChryslerFlags
from opendbc.car.ford.values import FordFlags
from opendbc.car.gm.values import GMFlags
from opendbc.car.honda.values import HondaFlags
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.subaru.values import SubaruFlags
from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.car.volkswagen.values import VolkswagenFlags
from opendbc.sunnypilot.car.hyundai.enable_radar_tracks import enable_radar_tracks as hyundai_enable_radar_tracks
from opendbc.sunnypilot.car.hyundai.longitudinal.helpers import LongitudinalTuningType
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.car.rivian.values import RivianFlagsSP
from opendbc.sunnypilot.car.subaru.values_ext import SubaruFlagsSP, SubaruSafetyFlagsSP
from opendbc.sunnypilot.car.tesla.values import MadsScreenButtonType, TeslaFlagsSP, TeslaSafetyFlagsSP
from opendbc.sunnypilot.car.toyota.angle_limit import angle_limit_code  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.angle_steer import angle_steer_latched, angle_steer_supported, torque_feel_latched  # HL-FEAT(angle-steer)
from opendbc.sunnypilot.car.toyota.wheel_limit import wheel_limit_code, wheel_limit_param  # HL-FEAT(wheel-limit)
from opendbc.sunnypilot.car.toyota.brake_hold import plain_torque_rx_set, res_hand_back_supported
from opendbc.sunnypilot.car.toyota.low_set_speed import FLOOR_DEFAULT_MPH, MEASURED_CAR, flags_floor_code  # HL-FEAT(low-set-speed)
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_SHIFT, torque_cap_code, torque_cap_supported  # HL-FEAT(torque-cap)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP


class LatControlInputs(NamedTuple):
  lateral_acceleration: float
  roll_compensation: float
  vego: float
  aego: float


TorqueFromLateralAccelCallbackTypeTorqueSpace = Callable[[LatControlInputs, structs.CarParams.LateralTorqueTuning, bool], float]


class CarInterfaceBaseSP:
  @staticmethod
  def torque_from_lateral_accel_linear_in_torque_space(latcontrol_inputs: LatControlInputs, torque_params: structs.CarParams.LateralTorqueTuning,
                                                        gravity_adjusted: bool) -> float:
    # The default is a linear relationship between torque and lateral acceleration (accounting for road roll and steering friction)
    return latcontrol_inputs.lateral_acceleration / float(torque_params.latAccelFactor)

  def torque_from_lateral_accel_in_torque_space(self) -> TorqueFromLateralAccelCallbackTypeTorqueSpace:
    return self.torque_from_lateral_accel_linear_in_torque_space


class NanoFFModel:
  def __init__(self, weights_loc: str, platform: str):
    self.weights_loc = weights_loc
    self.platform = platform
    self.load_weights(platform)

  def load_weights(self, platform: str):
    with open(self.weights_loc) as fob:
      self.weights = {k: np.array(v) for k, v in json.load(fob)[platform].items()}

  def relu(self, x: np.ndarray):
    return np.maximum(0.0, x)

  def forward(self, x: np.ndarray):
    assert x.ndim == 1
    x = (x - self.weights['input_norm_mat'][:, 0]) / (self.weights['input_norm_mat'][:, 1] - self.weights['input_norm_mat'][:, 0])
    x = self.relu(np.dot(x, self.weights['w_1']) + self.weights['b_1'])
    x = self.relu(np.dot(x, self.weights['w_2']) + self.weights['b_2'])
    x = self.relu(np.dot(x, self.weights['w_3']) + self.weights['b_3'])
    x = np.dot(x, self.weights['w_4']) + self.weights['b_4']
    return x

  def predict(self, x: list[float], do_sample: bool = False):
    x = self.forward(np.array(x))
    if do_sample:
      pred = np.random.laplace(x[0], np.exp(x[1]) / self.weights['temperature'])
    else:
      pred = x[0]
    pred = pred * (self.weights['output_norm_mat'][1] - self.weights['output_norm_mat'][0]) + self.weights['output_norm_mat'][0]
    return pred


# upstream detects BSM per brand into each brand's HAS_BSM flag
BSM_FLAGS = {
  "chrysler": ChryslerFlags.HAS_BSM,
  "ford": FordFlags.HAS_BSM,
  "gm": GMFlags.HAS_BSM,
  "honda": HondaFlags.HAS_BSM,
  "hyundai": HyundaiFlags.HAS_BSM,
  "subaru": SubaruFlags.HAS_BSM,
  "toyota": ToyotaFlags.HAS_BSM,
  "volkswagen": VolkswagenFlags.HAS_BSM,
}


def has_bsm(CP: structs.CarParams, CP_SP: structs.CarParamsSP | None) -> bool:
  if CP.brand == "tesla":
    return True
  if CP.brand == "rivian":
    return CP_SP is not None and bool(CP_SP.flags & RivianFlagsSP.LONGITUDINAL_HARNESS_UPGRADE)
  if CP.brand == "toyota" and CP_SP is not None and bool(CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM):
    return True
  return CP.brand in BSM_FLAGS and bool(CP.flags & BSM_FLAGS[CP.brand])


def setup_interfaces(CI, CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                     params_list: list[dict[str, str]] | None = None,
                     can_recv: CanRecvCallable | None = None, can_send: CanSendCallable | None = None) -> None:
  if params_list is None:
    params_list = []

  params_dict = {k: v for param in params_list for k, v in param.items()}

  _initialize_custom_longitudinal_tuning(CI, CP, CP_SP, params_dict)
  _initialize_coop_steering(CP, CP_SP, params_dict)
  _initialize_tesla_mads_screen_button(CP, CP_SP, params_dict)
  _initialize_radar_tracks(CP, CP_SP, can_recv, can_send)
  _initialize_stop_and_go(CP, CP_SP, params_dict)
  _initialize_toyota(CP, CP_SP, params_dict)


def _initialize_custom_longitudinal_tuning(CI, CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                                           params_dict: dict[str, str]) -> None:

  # Hyundai Custom Longitudinal Tuning
  if CP.brand == 'hyundai':
    hyundai_longitudinal_tuning = int(params_dict.get("HyundaiLongitudinalTuning", 0))
    if hyundai_longitudinal_tuning == LongitudinalTuningType.DYNAMIC:
      CP_SP.flags |= HyundaiFlagsSP.LONG_TUNING_DYNAMIC.value
    if hyundai_longitudinal_tuning == LongitudinalTuningType.PREDICTIVE:
      CP_SP.flags |= HyundaiFlagsSP.LONG_TUNING_PREDICTIVE.value

  _ = CI.get_longitudinal_tuning_sp(CP, CP_SP)


def _initialize_coop_steering(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                              params_dict: dict[str, str]) -> None:
  if CP.brand == 'tesla':
    coop_steering = int(params_dict.get("TeslaCoopSteering", 0)) == 1
    if coop_steering:
      CP_SP.flags |= TeslaFlagsSP.COOP_STEERING.value


def _initialize_tesla_mads_screen_button(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                                         params_dict: dict[str, str]) -> None:
  if CP.brand == 'tesla' and CP_SP.flags & TeslaFlagsSP.HAS_VEHICLE_BUS:
    selection = int(params_dict.get("TeslaMadsScreenButton", MadsScreenButtonType.OFF))
    if selection == MadsScreenButtonType.THREE_FINGER:
      CP_SP.flags |= TeslaFlagsSP.MADS_SCREEN_BUTTON_3_FINGER.value
      CP_SP.safetyParam |= TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_3_FINGER
    elif selection == MadsScreenButtonType.FOUR_FINGER:
      CP_SP.flags |= TeslaFlagsSP.MADS_SCREEN_BUTTON_4_FINGER.value
      CP_SP.safetyParam |= TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_4_FINGER
    elif selection == MadsScreenButtonType.FIVE_FINGER:
      CP_SP.flags |= TeslaFlagsSP.MADS_SCREEN_BUTTON_5_FINGER.value
      CP_SP.safetyParam |= TeslaSafetyFlagsSP.MADS_SCREEN_BUTTON_5_FINGER


def _initialize_radar_tracks(CP: structs.CarParams, CP_SP: structs.CarParamsSP,
                             can_recv: CanRecvCallable | None = None, can_send: CanSendCallable | None = None) -> None:
  if can_recv is None or can_send is None or os.environ.get("REPLAY"):
    return

  if CP.brand == 'hyundai':
    if CP.flags & HyundaiFlags.MANDO_RADAR and (CP.radarUnavailable or CP_SP.flags & HyundaiFlagsSP.ENHANCED_SCC):
      tracks_enabled = hyundai_enable_radar_tracks(can_recv, can_send, bus=0, addr=0x7d0)
      CP.radarUnavailable = not tracks_enabled


def _initialize_stop_and_go(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  if CP.brand == 'subaru' and not CP.flags & (SubaruFlags.GLOBAL_GEN2 | SubaruFlags.HYBRID):
    stop_and_go = int(params_dict.get("SubaruStopAndGo", 0)) == 1
    stop_and_go_manual_parking_brake = int(params_dict.get("SubaruStopAndGoManualParkingBrake", 0)) == 1

    if stop_and_go:
      CP_SP.flags |= SubaruFlagsSP.STOP_AND_GO.value
    if stop_and_go_manual_parking_brake:
      CP_SP.flags |= SubaruFlagsSP.STOP_AND_GO_MANUAL_PARKING_BRAKE.value
    if stop_and_go or stop_and_go_manual_parking_brake:
      CP_SP.safetyParam |= SubaruSafetyFlagsSP.STOP_AND_GO


def _initialize_toyota(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  if CP.brand == 'toyota':
    toyota_stock_long = int(params_dict.get("ToyotaEnforceStockLongitudinal", 0)) == 1
    toyota_stop_and_go_hack = int(params_dict.get("ToyotaStopAndGoHack", 0)) == 1
    toyota_enhanced_bsm = int(params_dict.get("ToyotaEnhancedBsm", 0)) == 1
    toyota_tss2_smooth = int(params_dict.get("ToyotaTSS2Smooth", 0)) == 1

    if toyota_stock_long:
      CP_SP.flags |= ToyotaFlagsSP.STOCK_LONGITUDINAL.value
      CP.alphaLongitudinalAvailable = False
      CP.openpilotLongitudinalControl = False
      CP.safetyConfigs[0].safetyParam |= ToyotaSafetyFlags.STOCK_LONGITUDINAL.value

    if toyota_stop_and_go_hack and CP.openpilotLongitudinalControl:
      CP_SP.flags |= ToyotaFlagsSP.STOP_AND_GO_HACK.value

    if toyota_enhanced_bsm and not CP.flags & ToyotaFlags.SECOC:
      CP_SP.flags |= ToyotaFlagsSP.ENHANCED_BSM.value
      CP_SP.safetyParam |= ToyotaSafetyFlagsSP.ENHANCED_BSM

    if toyota_tss2_smooth and CP.flags & ToyotaFlags.TSS2 and CP.openpilotLongitudinalControl:
      CP_SP.flags |= ToyotaFlagsSP.TSS2_SMOOTH.value
    # HL-FEAT(stock-hud-lat-off): while openpilot is NOT steering, draw the cluster the way
    # stock Toyota draws it with LTA off (no lane lines, no LKAS symbol). Default ON via
    # params_keys.h; the dict default stays 0 so opendbc's own tests see upstream behavior.
    if int(params_dict.get("ToyotaStockHudLatOff", 0)) == 1:
      CP_SP.flags |= ToyotaFlagsSP.STOCK_HUD_LAT_OFF.value

    # HL-FEAT(angle-steer): first, so every latch below reads the control type and the panda bits of this drive
    _initialize_toyota_angle_steer(CP, CP_SP, params_dict)
    _initialize_toyota_brake_hold(CP, CP_SP, params_dict)
    _initialize_toyota_torque_cap(CP, CP_SP, params_dict)  # HL-FEAT(torque-cap)
    _initialize_toyota_angle_limit(CP_SP, params_dict)  # HL-FEAT(angle-limit)
    _initialize_toyota_wheel_limit(CP_SP, params_dict)  # HL-FEAT(wheel-limit)
    _initialize_toyota_low_set_speed(CP, CP_SP, params_dict)  # HL-FEAT(low-set-speed)
    _initialize_toyota_handback(CP, CP_SP, params_dict)  # HL-FIX(handback-permit)


def _angle_steer_param(params_dict: dict[str, str], key: str) -> bool:
  """HL-FEAT(angle-steer): a stored value that is missing or not a number reads as off."""
  try:
    return int(params_dict.get(key, 0)) == 1
  except (TypeError, ValueError, OverflowError):
    return False


def _initialize_toyota_angle_steer(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(angle-steer): ToyotaAngleSteering, latched here at car start for the whole drive. Only on the car it was
  designed for, the Highlander TSS2 that steers by torque today (angle_steer_supported); every other car keeps its control
  type with the switch on. Latched, the car is an angle car to every layer: openpilot picks its angle controller, the car
  controller sends STEERING_LTA angles (opendbc/sunnypilot/car/toyota/angle_steer.py) and no LKA torque, and the panda
  gets its LTA bit plus the bit for this mode's rules. The torque tune is dropped, as on comma's own angle platform:
  sunnypilot reads a torque tune as "torque control in use". Delay and limit timer are comma's values for LTA.
  ToyotaAngleSteeringTorqueFeel, the torque-like hand rule in place of comma's, is latched only on top of it.
  openpilot hands the switch over as off unless the panda runs this build (the old-panda guard, openpilot
  sunnypilot/selfdrive/car/interfaces.py): an older panda does not know this mode's rules and would refuse its frames."""
  if not _angle_steer_param(params_dict, "ToyotaAngleSteering") or not angle_steer_supported(CP):
    return
  if CP_SP.enableGasInterceptor:  # the panda does not run this mode's rules with the gas interceptor
    return

  CP.steerControlType = structs.CarParams.SteerControlType.angle
  CP.safetyConfigs[0].safetyParam |= ToyotaSafetyFlags.LTA.value
  CP.lateralTuning.init('pid')
  CP.steerActuatorDelay = 0.18
  CP.steerLimitTimer = 0.8

  CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING.value
  CP_SP.safetyParam |= ToyotaSafetyFlagsSP.ANGLE_STEERING
  if _angle_steer_param(params_dict, "ToyotaAngleSteeringTorqueFeel"):
    CP_SP.flags |= ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL.value
    CP_SP.safetyParam |= ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL


def _initialize_toyota_brake_hold(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(brake-hold): ToyotaStandstillBrakeHold, latched here at car start for the car controller, carstate,
  selfdrived and (through safetyParam) the panda, so every layer agrees for the whole drive. Only where it was measured
  and designed: openpilot longitudinal on a TSS2 hybrid, no SecOC, no gas interceptor, DisengageOnAccelerator off.
  The RES path also needs a panda RX set with the 0x361 check (res_hand_back_supported): the plain torque set, or,
  HL-FEAT(angle-steer), the set of the Highlander steered by angle; no other LTA car, no alt brake, no DSU-less car."""
  if int(params_dict.get("ToyotaStandstillBrakeHold", 0)) != 1:
    return
  if int(params_dict.get("DisengageOnAccelerator", 0)) == 1:
    return
  if not (CP.openpilotLongitudinalControl and CP.flags & ToyotaFlags.TSS2 and CP.flags & ToyotaFlags.HYBRID):
    return
  if CP.flags & ToyotaFlags.SECOC or CP_SP.enableGasInterceptor:
    return
  safety_param = CP.safetyConfigs[0].safetyParam
  if safety_param & ToyotaSafetyFlags.ALT_BRAKE:  # the Python twin reads BRAKE_MODULE at 0x226 (none of these is TSS2 today)
    return

  CP_SP.flags |= ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD.value
  CP_SP.safetyParam |= ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD

  if res_hand_back_supported(CP):
    CP_SP.flags |= ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES.value
    CP_SP.safetyParam |= ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES


def _initialize_toyota_handback(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FIX(handback-permit): ToyotaGasReleaseNoBrake ("No Brake Tap After Gas"), latched here at car start for the car
  controller, so the rule is fixed for the whole drive and CarParamsSP.flags records it. Only on the car class it was
  measured on: openpilot longitudinal on a TSS2 hybrid, no SecOC (there ACC_CONTROL's command is always 0 and the bit is
  untested), no gas interceptor. The panda has no rule on PERMIT_BRAKING, so nothing goes into safetyParam. A stored
  value that is missing or not a number reads as off."""
  try:
    on = int(params_dict.get("ToyotaGasReleaseNoBrake", 0)) == 1
  except (TypeError, ValueError, OverflowError):
    on = False
  if not on:
    return
  if not (CP.openpilotLongitudinalControl and CP.flags & ToyotaFlags.TSS2 and CP.flags & ToyotaFlags.HYBRID):
    return
  if CP.flags & ToyotaFlags.SECOC or CP_SP.enableGasInterceptor:
    return
  CP_SP.flags |= ToyotaFlagsSP.HANDBACK_PERMIT.value


def _low_set_speed_param(params_dict: dict[str, str], key: str, default: int = 0) -> int:
  """HL-FEAT(low-set-speed): a stored value that is missing or not a number reads as the default."""
  try:
    return int(params_dict.get(key, default))
  except (TypeError, ValueError, OverflowError):
    return default


def _initialize_toyota_low_set_speed(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(low-set-speed): ToyotaLowSetSpeed ("Cruise Below 18"), latched here at car start together with its floor
  setting (a 4-bit code in CarParamsSP.flags bits 24-27) for the carstate, so the rule is fixed for the whole drive. Only
  where the car's lever and set speed were measured: the Highlander TSS2 hybrid (MEASURED_CAR) with openpilot longitudinal
  under the PCM's own cruise, no SecOC, no gas interceptor. Every other car stays as it is with the switch on.
  ToyotaLowSetSpeedDash, the comma's number on the dash, is latched only on top of that, for the car controller and
  (through safetyParam) the panda, and only with the panda's plain torque RX set, the one that carries the 0x399 check
  (plain_torque_rx_set: no LTA, so, HL-FEAT(angle-steer), not with ToyotaAngleSteering either, no alt brake, no DSU-less
  car)."""
  if _low_set_speed_param(params_dict, "ToyotaLowSetSpeed") != 1:
    return
  if CP.carFingerprint != MEASURED_CAR:
    return
  if not (CP.openpilotLongitudinalControl and CP.pcmCruise and CP.flags & ToyotaFlags.TSS2 and CP.flags & ToyotaFlags.HYBRID):
    return
  if CP.flags & ToyotaFlags.SECOC or CP_SP.enableGasInterceptor:
    return

  floor = _low_set_speed_param(params_dict, "ToyotaLowSetSpeedFloor", FLOOR_DEFAULT_MPH)
  CP_SP.flags |= ToyotaFlagsSP.LOW_SET_SPEED.value | flags_floor_code(floor)

  if _low_set_speed_param(params_dict, "ToyotaLowSetSpeedDash") == 1 and plain_torque_rx_set(CP):
    CP_SP.flags |= ToyotaFlagsSP.LOW_SET_SPEED_DASH.value
    CP_SP.safetyParam |= ToyotaSafetyFlagsSP.DASH_SPEED


def _initialize_toyota_torque_cap(CP: structs.CarParams, CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(torque-cap): ToyotaSteerTorqueMax, latched here at car start as a 6-bit code in CarParamsSP.safetyParam
  bits 7-12, the one carrier the panda (cap 3), the car controller (cap 2) and controlsd (cap 1) each decode, so all three
  hold the same limit for the whole drive. Only on the torque-steered Highlander TSS2 without SecOC (torque_cap_supported).
  Code 0 sets nothing: the setting at 1500, any value off the 1550..3800 grid of 50, and every other car stay at today's
  limit. Nothing else is touched: the brake-hold bits and every other flag keep their values."""
  if not torque_cap_supported(CP):
    return
  code = torque_cap_code(params_dict.get("ToyotaSteerTorqueMax"))
  if code > 0:
    CP_SP.safetyParam |= code << TORQUE_CAP_SHIFT


def _initialize_toyota_angle_limit(CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(angle-limit): ToyotaAngleSteeringForce, latched here at car start as a code in CarParamsSP.safetyParam bits 7-12
  for the panda and the car controller (opendbc/sunnypilot/car/toyota/angle_limit.py). Only on top of the Angle Steering latch
  and only without Torque-Like Feel; the torque limit setting, which uses the same bits, is latched only on a torque-steered
  car, so the bits are free here. Code 0 sets nothing: the setting at 1500 and any value off the 1550..2250 grid of 50."""
  if not angle_steer_latched(CP_SP) or torque_feel_latched(CP_SP):
    return
  code = angle_limit_code(params_dict.get("ToyotaAngleSteeringForce"))
  if code > 0:
    CP_SP.safetyParam |= code << TORQUE_CAP_SHIFT


def _initialize_toyota_wheel_limit(CP_SP: structs.CarParamsSP, params_dict: dict[str, str]) -> None:
  """HL-FEAT(wheel-limit): ToyotaAngleSteeringWheel, latched here at car start as a code in three bits of CarParamsSP.safetyParam
  that mean nothing on a drive steered by angle (opendbc/sunnypilot/car/toyota/wheel_limit.py), for the panda and the car
  controller. Only on top of the Angle Steering latch and only without Torque-Like Feel. Code 0 sets nothing: the setting at 95
  and any value off the 105..165 grid of 10."""
  if not angle_steer_latched(CP_SP) or torque_feel_latched(CP_SP):
    return
  CP_SP.safetyParam |= wheel_limit_param(wheel_limit_code(params_dict.get("ToyotaAngleSteeringWheel")))
