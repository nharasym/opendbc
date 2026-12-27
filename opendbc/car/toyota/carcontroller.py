import copy  # HL-FEAT(torque-cap): cap 2's limiter runs on a copy of the params
import math
import numpy as np
from opendbc.car import Bus, make_tester_present_msg, rate_limit, structs, ACCELERATION_DUE_TO_GRAVITY, DT_CTRL
from opendbc.car.can_definitions import CanData  # HL-FEAT(low-set-speed)
from opendbc.car.lateral import apply_meas_steer_torque_limits, apply_std_steer_angle_limits, common_fault_avoidance
from opendbc.car.carlog import carlog
from opendbc.car.common.filter_simple import FirstOrderFilter, HighPassFilter
from opendbc.car.common.pid import PIDController
from opendbc.car.secoc import add_mac, build_sync_mac
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.toyota import toyotacan
from opendbc.car.toyota.values import CAR, NO_STOP_TIMER_CAR, TSS2_CAR, \
                                        CarControllerParams, ToyotaFlags
from opendbc.can import CANPacker

from opendbc.sunnypilot.car.toyota.angle_limit import latched_angle_limit  # HL-FEAT(angle-limit)
from opendbc.sunnypilot.car.toyota.angle_steer import (RAISE_ENDED_CONTROLSD, AngleSteer, AngleSteerOut, angle_steer_latched,  # HL-FEAT(angle-steer)
                                                       torque_feel_latched)
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_WAIT_FRAMES
from opendbc.sunnypilot.car.toyota.enhanced_bsm import EnhancedBsmCarController
from opendbc.sunnypilot.car.toyota.gas_interceptor import GasInterceptorCarController
from opendbc.sunnypilot.car.toyota.handback import HandbackPermit  # HL-FIX(handback-permit)
from opendbc.sunnypilot.car.toyota.low_set_speed import DASH_SEND_EVERY, SM_ADDR, SM_BUS  # HL-FEAT(low-set-speed)
from opendbc.sunnypilot.car.toyota.torque_cap import (TORQUE_CAP_BASE, TORQUE_CAP_ENDED_STATES, OpposingEase,  # HL-FEAT(torque-cap)
                                                      torque_cap_from_safety_param)
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, TSS2_SMOOTH_KI
from opendbc.sunnypilot.car.toyota.wheel_limit import latched_wheel_limit  # HL-FEAT(wheel-limit)

# HL-FEAT(stock-hud-lat-off): gears in which LTA could actually engage. Park/Reverse/Neutral
# (and unknown) are not drivable, so the cluster shows LKA OFF there even if the button is on.
HUD_DRIVABLE_GEARS = (structs.CarState.GearShifter.drive, structs.CarState.GearShifter.eco, structs.CarState.GearShifter.sport,
                      structs.CarState.GearShifter.low, structs.CarState.GearShifter.manumatic, structs.CarState.GearShifter.brake)


Ecu = structs.CarParams.Ecu
LongCtrlState = structs.CarControl.Actuators.LongControlState
SteerControlType = structs.CarParams.SteerControlType
TorqueCapState = structs.CarControlSP.TorqueCapState  # HL-FEAT(torque-cap)
VisualAlert = structs.CarControl.HUDControl.VisualAlert

# The up limit allows the brakes/gas to unwind quickly leaving a stop,
# the down limit roughly matches the rate of ACCEL_NET, reducing PCM compensation windup
ACCEL_WINDUP_LIMIT = 4.0 * DT_CTRL * 3  # m/s^2 / frame
ACCEL_WINDDOWN_LIMIT = -4.0 * DT_CTRL * 3  # m/s^2 / frame
ACCEL_PID_UNWIND = 0.03 * DT_CTRL * 3  # m/s^2 / frame

MAX_PITCH_COMPENSATION = 1.5  # m/s^2

# HL-FIX(hud-alert-debounce): frames steerRequired must hold before the cluster's 'hold the wheel'
# pictogram (LDA_ALERT) follows it, in either direction. 0.5 s at the 100 Hz controller rate.
HUD_STEER_ALERT_DEBOUNCE_FRAMES = int(0.5 / DT_CTRL)

# LKA limits
# EPS faults if you apply torque while the steering rate is above 100 deg/s for too long
MAX_STEER_RATE = 100  # deg/s
MAX_STEER_RATE_FRAMES = 17  # tx control frames needed before torque can be cut

# EPS allows user torque above threshold for 50 frames before permanently faulting
MAX_USER_TORQUE = 500

CRUISE_CANCEL_DELAY_FRAMES = 20
# the PCM can keep CRUISE_ACTIVE up to ~1.5s after a brake press (hybrid brake blending),
# so a force-cancel is only allowed after this much brake-free time
BRAKE_CLEAR_MIN_FRAMES = 150
# switching the cruise main switch off ends the cruise inside the PCM, which can keep CRUISE_ACTIVE for a while after
# it (measured: 9-51 ms in 11 of 12 logged cases; 510 ms once, where the force-cancel and its chime went out from
# 230 ms on, so the PCM's own time in that case is only known to be 230 ms or more), so while the main switch is off a
# force-cancel is only allowed this long after it went off
MAIN_OFF_CLEAR_MIN_FRAMES = 150

# HL-FEAT(brake-hold): after a granted exit from the PCM's standstill hold, keep the cancel back this long (and only while
# selfdrived's CarControlSP.brakeHoldReady stays set) for selfdrived's 0.5 s re-engage window. If openpilot does not come
# back, the cancel follows CRUISE_CANCEL_DELAY_FRAMES later (~0.8 s after the exit), as it always has.
BRAKE_HOLD_GRACE_FRAMES = 60
PCM_STANDSTILL_HOLD = 7
# arming must see the PCM enter its hold this soon after the brake press (8 -> 11 -> 7 is logged at 30-60 ms)
BRAKE_HOLD_ENTRY_FRAMES = 100


def get_long_tune(CP, params, CP_SP):
  if CP.flags & ToyotaFlags.TSS2:
    kiBP = [2., 5.]
    kiV = [0.5, 0.25]
  else:
    kiBP = [0., 5., 35.]
    kiV = [3.6, 2.4, 1.5]

  if CP_SP.flags & ToyotaFlagsSP.TSS2_SMOOTH:
    kiBP, kiV = TSS2_SMOOTH_KI

  return PIDController(0.0, (kiBP, kiV), k_f=1.0,
                       pos_limit=params.ACCEL_MAX, neg_limit=params.ACCEL_MIN,
                       rate=1 / (DT_CTRL * 3))


class CarController(CarControllerBase, GasInterceptorCarController):
  def __init__(self, dbc_names, CP, CP_SP):
    CarControllerBase.__init__(self, dbc_names, CP, CP_SP)
    GasInterceptorCarController.__init__(self, CP, CP_SP)
    self.params = CarControllerParams(self.CP)
    # HL-FEAT(torque-cap): cap 2. L, latched at car start in CarParamsSP.safetyParam bits 7-12, becomes the limiter's
    # STEER_MAX in a copy of self.params; self.params.STEER_MAX (1500) stays the scale everywhere. At code 0 steer_limits IS
    # self.params and there is no ease, so nothing new runs: today's car controller, byte for byte
    # HL-FEAT(angle-limit): steered by angle, those bits carry the angle force limit, which is no torque limit
    self.torque_cap = TORQUE_CAP_BASE if angle_steer_latched(self.CP_SP) else torque_cap_from_safety_param(self.CP_SP.safetyParam)
    self.steer_limits = self.params
    self.torque_cap_ease = None
    self.torque_cap_ended = False
    if self.torque_cap > TORQUE_CAP_BASE:
      self.steer_limits = copy.copy(self.params)
      self.steer_limits.STEER_MAX = self.torque_cap
      self.torque_cap_ease = OpposingEase()
    self.last_torque = 0
    self.last_angle = 0
    # HL-FEAT(angle-steer): the Highlander steered by angle by the ToyotaAngleSteering switch. Latched at car start; None on
    # every other car and with the switch off, where nothing below runs
    self.angle_steer = None
    if angle_steer_latched(self.CP_SP):
      self.angle_steer = AngleSteer(self.CP, torque_feel_latched(self.CP_SP), latched_angle_limit(self.CP_SP),  # HL-FEAT(angle-limit)
                                    latched_wheel_limit(self.CP_SP))  # HL-FEAT(wheel-limit)
    self.angle_steer_out = AngleSteerOut(0., False, 0)
    self.alert_active = False
    # HL-FIX(hud-alert-debounce): debounced steerRequired for the cluster's LDA_ALERT
    self.steer_required_prev = False
    self.steer_required_frames = 0
    self.steer_required_shown = False
    self.hud_lat_enabled_sent = None  # HL-FEAT(stock-hud-lat-off): symbol state in the last LKAS_HUD we sent
    self.last_standstill = False
    self.standstill_req = False
    self.permit_braking = True
    self.steer_rate_counter = 0
    self.distance_button = 0
    # start clear: no recent brake at init, so openpilot-initiated cancels are not gated at boot
    self.brake_clear_frames = BRAKE_CLEAR_MIN_FRAMES + 1
    # start clear: the main switch has not gone off since init
    self.main_off_frames = MAIN_OFF_CLEAR_MIN_FRAMES + 1
    self.main_on_prev = False

    # HL-FEAT(brake-hold): see update_brake_hold
    self.brake_hold = bool(self.CP_SP.flags & ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD)
    self.brake_hold_armed = False
    self.brake_hold_entry_frames = 0
    self.brake_hold_seen = False
    self.brake_hold_off_seen = False
    self.brake_hold_exit_frames = -1
    self.brake_hold_grace_frames = 0
    self.brake_pressed_prev = False
    self.cc_enabled_prev = False

    # HL-FIX(handback-permit): latched at car start; without the flag there is no rule and PERMIT_BRAKING is as before
    self.handback = HandbackPermit() if self.CP_SP.flags & ToyotaFlagsSP.HANDBACK_PERMIT else None

    # HL-FEAT(low-set-speed): the comma's number on the dash, latched at car start (see low_set_speed.py, THE DASH NUMBER)
    self.low_set_speed_dash = bool(self.CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED_DASH)

    # *** start long control state ***
    self.long_pid = get_long_tune(self.CP, self.params, self.CP_SP)
    self.aego = FirstOrderFilter(0.0, 0.25, DT_CTRL * 3)
    self.pitch = FirstOrderFilter(0, 0.5, DT_CTRL)
    self.pitch_hp = HighPassFilter(0.0, 0.25, 1.5, DT_CTRL)

    self.accel = 0
    self.prev_accel = 0
    # *** end long control state ***

    self.packer = CANPacker(dbc_names[Bus.pt])

    self.secoc_lka_message_counter = 0
    self.secoc_lta_message_counter = 0
    self.secoc_acc_message_counter = 0
    self.secoc_prev_reset_counter = 0

    self.enhanced_bsm = EnhancedBsmCarController()

  def update_brake_hold(self, CC, CC_SP, CS) -> bool:
    """HL-FEAT(brake-hold): True while the CANCEL_REQ must be held back. Two layers must agree, each with its own checks:
    this car controller is armed only when the driver's own brake press ended openpilot at a standstill with PCM cruise
    on (the case the hand-back is for), and selfdrived's hand-back (CarControlSP.brakeHoldReady) is armed or has its
    re-engage window open with nothing blocking the engage. Then no cancel while the PCM holds in state 7, and none for
    BRAKE_HOLD_GRACE_FRAMES after an exit that meets the hand-back rule (its grant may come up to
    BRAKE_HOLD_GRANT_WAIT_FRAMES after the exit, on the RES pending path). Every other case keeps today's cancel: an exit
    without a grant (counted from the exit), any disengagement for another reason, and selfdrived standing down for any
    reason (a disable event, DisengageOnAccelerator, a NO_ENTRY at the grant, no carControlSP at all)."""
    out = CS.out
    cruise_on = out.cruiseState.enabled
    pcm_hold = cruise_on and CS.pcm_acc_status == PCM_STANDSTILL_HOLD
    brake_edge = out.brakePressed and not self.brake_pressed_prev
    self.brake_pressed_prev = out.brakePressed
    ready = bool(CC_SP.brakeHoldReady)

    if brake_edge and out.standstill and cruise_on and (CC.enabled or self.cc_enabled_prev):
      self.brake_hold_armed = True
      self.brake_hold_entry_frames = 0
      self.brake_hold_seen = False
      self.brake_hold_off_seen = False
      self.brake_hold_exit_frames = -1
    self.cc_enabled_prev = CC.enabled

    if self.brake_hold_armed:
      self.brake_hold_entry_frames += 1
      self.brake_hold_seen = self.brake_hold_seen or pcm_hold
      self.brake_hold_off_seen = self.brake_hold_off_seen or not CC.enabled
      if self.brake_hold_exit_frames >= 0:
        self.brake_hold_exit_frames += 1
      elif self.brake_hold_seen and not pcm_hold:
        self.brake_hold_exit_frames = 0  # left the hold: from here only a grant keeps the cancel back
      if CS.brake_hold_grant and self.brake_hold_seen:
        self.brake_hold_grace_frames = BRAKE_HOLD_GRACE_FRAMES
        self.brake_hold_armed = False
      elif (not cruise_on or out.doorOpen or out.seatbeltUnlatched or out.parkingBrake or
            out.gearShifter not in HUD_DRIVABLE_GEARS or
            (self.brake_hold_off_seen and CC.enabled) or  # back on some other way (SET): its next disengage cancels
            self.brake_hold_exit_frames >= BRAKE_HOLD_GRANT_WAIT_FRAMES or  # left the hold, no grant came: today's cancel
            (not self.brake_hold_seen and self.brake_hold_entry_frames > BRAKE_HOLD_ENTRY_FRAMES)):
        self.brake_hold_armed = False

    if not ready:
      self.brake_hold_grace_frames = 0  # selfdrived stood down: no grace, today's cancel
    keep = ready and ((self.brake_hold_armed and pcm_hold and self.brake_hold_exit_frames < 0) or self.brake_hold_grace_frames > 0)
    self.brake_hold_grace_frames = max(self.brake_hold_grace_frames - 1, 0)
    return keep

  def update_torque_cap(self, new_torque: int, CC_SP, CS) -> tuple[int, bool]:
    """HL-FEAT(torque-cap): cap 2's clip of the request (still scaled by 1500), only while the setting is raised. Each side's
    ceiling is L, or 1500 on a side the driver opposes (the shared OpposingEase on carState.steeringTorque, as cap 1 runs
    it), or 1500 on both sides for the rest of the drive from the first frame controlsd's limit state reads an ended state.
    The clip comes before the limiter, so a lowered side falls at STEER_DELTA_DOWN per frame. Returns the clipped request
    and whether this is the standby trip's frame (the first ended frame, when it is endedStandby), which goes out with the
    request off at torque 0. Nothing here raises a ceiling: a missing or inert state leaves L."""
    standby_frame = False
    state = CC_SP.torqueCap.state
    if not self.torque_cap_ended and state in TORQUE_CAP_ENDED_STATES:
      self.torque_cap_ended = True
      standby_frame = state == TorqueCapState.endedStandby
    self.torque_cap_ease.update(CS.out.steeringTorque)
    if self.torque_cap_ended:
      left, right = TORQUE_CAP_BASE, TORQUE_CAP_BASE
    else:
      left, right = self.torque_cap_ease.ceilings(self.torque_cap)
    return min(max(new_torque, -right), left), standby_frame

  def update(self, CC, CC_SP, CS, now_nanos):
    actuators = CC.actuators
    stopping = actuators.longControlState == LongCtrlState.stopping
    hud_control = CC.hudControl
    # Never force-cancel during or shortly after a driver brake press: the PCM always cancels
    # itself on brake, but can hold CRUISE_ACTIVE up to ~1.5s after the press (hybrid brake
    # blending), beyond any workable delay — a timed cancel would still fire the PCM fault chime.
    # The delay below covers short non-brake transients (stalk presses assert cancel for 1-3
    # frames). This path only silences the chime; it has no bearing on lateral behavior.
    self.brake_clear_frames = 0 if CS.out.brakePressed else min(self.brake_clear_frames + 1, BRAKE_CLEAR_MIN_FRAMES + 1)
    # Nor while the main switch is off and went off less than MAIN_OFF_CLEAR_MIN_FRAMES ago: the PCM is ending the
    # cruise itself. With the main switch on again, or after that time, the cancel is today's.
    main_on = bool(CS.out.cruiseState.available)
    self.main_off_frames = 0 if (self.main_on_prev and not main_on) else min(self.main_off_frames + 1, MAIN_OFF_CLEAR_MIN_FRAMES + 1)
    self.main_on_prev = main_on
    main_off_wait = not main_on and self.main_off_frames <= MAIN_OFF_CLEAR_MIN_FRAMES
    brake_hold_keep = self.update_brake_hold(CC, CC_SP, CS) if self.brake_hold else False  # HL-FEAT(brake-hold)
    # HL-FEAT(slip-pause): the slip indicator rule (opendbc/sunnypilot/car/toyota/slip_pause.py) is told what openpilot asks
    # for (read only: the acceleration request is never changed), and its cancel joins the cancel request ahead of the
    # same brake gate and delay as every other cancel. None on every car but the measured one, False with the setting off
    slip_cancel = False
    if CS.slip_pause is not None:
      CS.slip_pause.control(CC.longActive, actuators.accel)
      slip_cancel = CS.slip_pause.cancel
    pcm_cancel_cmd = self.cancel_after_delay((CC.cruiseControl.cancel or slip_cancel) and self.brake_clear_frames > BRAKE_CLEAR_MIN_FRAMES
                                             and not main_off_wait and not brake_hold_keep, CRUISE_CANCEL_DELAY_FRAMES)
    lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE

    if len(CC.orientationNED) == 3:
      self.pitch.update(CC.orientationNED[1])
      self.pitch_hp.update(CC.orientationNED[1])

    # *** control msgs ***
    can_sends = []

    # *** handle secoc reset counter increase ***
    if self.CP.flags & ToyotaFlags.SECOC.value:
      if CS.secoc_synchronization['RESET_CNT'] != self.secoc_prev_reset_counter:
        self.secoc_lka_message_counter = 0
        self.secoc_lta_message_counter = 0
        self.secoc_acc_message_counter = 0
        self.secoc_prev_reset_counter = CS.secoc_synchronization['RESET_CNT']

        expected_mac = build_sync_mac(self.secoc_key, int(CS.secoc_synchronization['TRIP_CNT']), int(CS.secoc_synchronization['RESET_CNT']))
        if int(CS.secoc_synchronization['AUTHENTICATOR']) != expected_mac:
          carlog.error("SecOC synchronization MAC mismatch, wrong key?")

    # *** steer torque ***
    new_torque = int(round(actuators.torque * self.params.STEER_MAX))
    torque_cap_standby_frame = False
    if self.torque_cap_ease is not None:  # HL-FEAT(torque-cap): the per-side ceilings, only while raised
      new_torque, torque_cap_standby_frame = self.update_torque_cap(new_torque, CC_SP, CS)
    apply_torque = apply_meas_steer_torque_limits(new_torque, self.last_torque, CS.out.steeringTorqueEps, self.steer_limits)

    # >100 degree/sec steering fault prevention
    self.steer_rate_counter, apply_steer_req = common_fault_avoidance(abs(CS.out.steeringRateDeg) >= MAX_STEER_RATE, lat_active,
                                                                      self.steer_rate_counter, MAX_STEER_RATE_FRAMES)

    if not lat_active:
      apply_torque = 0

    # HL-FEAT(torque-cap): the EPS went to standby under a raised command: this frame goes out with the request off at
    # torque 0, and the command restarts from 0 under 1500 (in standby the EPS applies no LKA torque, so there is no kick)
    if torque_cap_standby_frame:
      apply_torque = 0
      apply_steer_req = False

    # *** steer angle ***
    if self.CP.steerControlType == SteerControlType.angle:
      # If using LTA control, disable LKA and set steering angle command
      apply_torque = 0
      apply_steer_req = False
      if self.angle_steer is not None and self.frame % 2 != 0:
        # HL-FEAT(angle-steer): the rules see the two torques on every control frame, as the panda sees every sample
        self.angle_steer.observe(CS.out.steeringTorque, CS.out.steeringTorqueEps)
      if self.frame % 2 == 0:
        # EPS uses the torque sensor angle to control with, offset to compensate
        apply_angle = actuators.steeringAngleDeg + CS.out.steeringAngleOffsetDeg

        if self.angle_steer is not None:
          # HL-FEAT(angle-limit): controlsd has ended a raised force limit (it also stores the setting back to 1500)
          if CC_SP.torqueCap.state in TORQUE_CAP_ENDED_STATES:
            self.angle_steer.end_raise(RAISE_ENDED_CONTROLSD)
          if CC_SP.torqueCap.wheelEnded:  # HL-FEAT(wheel-limit): the same for a raised wheel limit (the setting is back at 95)
            self.angle_steer.end_wheel_raise(RAISE_ENDED_CONTROLSD)
          # HL-FEAT(angle-steer): this mode's own rules for the angle, the request and the wind-down (angle_steer.py)
          self.angle_steer_out = self.angle_steer.update(lat_active, apply_angle, CS.torque_sensor_angle_deg,
                                                         CS.out.steeringRateDeg, CS.out.vEgoRaw, CS.out.steeringTorque,
                                                         CS.out.steeringTorqueEps, CS.out.steerFaultTemporary,
                                                         CS.eps_lta_state, CS.pcs_faulted, CS.out.steerFaultPermanent)
          self.last_angle = self.angle_steer_out.angle
          CS.angle_limit_ended = self.angle_steer.raise_ended  # HL-FEAT(angle-limit): for controlsd, through carStateSP
          CS.angle_wheel_ended = self.angle_steer.wheel_raise_ended  # HL-FEAT(wheel-limit)
        else:
          # Angular rate limit based on speed
          self.last_angle = apply_std_steer_angle_limits(apply_angle, self.last_angle, CS.out.vEgoRaw,
                                                         CS.out.steeringAngleDeg + CS.out.steeringAngleOffsetDeg,
                                                         CC.latActive, self.params.ANGLE_LIMITS)

    self.last_torque = apply_torque

    # toyota can trace shows STEERING_LKA at 42Hz, with counter adding alternatively 1 and 2;
    # sending it at 100Hz seem to allow a higher rate limit, as the rate limit seems imposed
    # on consecutive messages
    steer_command = toyotacan.create_steer_command(self.packer, apply_torque, apply_steer_req)
    if self.CP.flags & ToyotaFlags.SECOC.value:
      # TODO: check if this slow and needs to be done by the CANPacker
      steer_command = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_lka_message_counter,
                              steer_command)
      self.secoc_lka_message_counter += 1
    can_sends.append(steer_command)

    # STEERING_LTA does not seem to allow more rate by sending faster, and may wind up easier
    if self.frame % 2 == 0 and self.CP.flags & ToyotaFlags.TSS2:
      lta_active = lat_active and self.CP.steerControlType == SteerControlType.angle
      # cut steering torque with TORQUE_WIND_DOWN when either EPS torque or driver torque is above
      # the threshold, to limit max lateral acceleration and for driver torque blending respectively.
      full_torque_condition = (abs(CS.out.steeringTorqueEps) < self.params.STEER_MAX and
                               abs(CS.out.steeringTorque) < self.params.MAX_LTA_DRIVER_TORQUE_ALLOWANCE)

      # TORQUE_WIND_DOWN at 0 ramps down torque at roughly the max down rate of 1500 units/sec
      torque_wind_down = 100 if lta_active and full_torque_condition else 0
      if self.angle_steer is not None:  # HL-FEAT(angle-steer): the request and the wind-down are this mode's own
        lta_active, torque_wind_down = self.angle_steer_out.request, self.angle_steer_out.wind_down
      can_sends.append(toyotacan.create_lta_steer_command(self.packer, self.CP.steerControlType, self.last_angle,
                                                          lta_active, self.frame // 2, torque_wind_down))

      if self.CP.flags & ToyotaFlags.SECOC.value:
        lta_steer_2 = toyotacan.create_lta_steer_command_2(self.packer, self.frame // 2)
        lta_steer_2 = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_lta_message_counter,
                              lta_steer_2)
        self.secoc_lta_message_counter += 1
        can_sends.append(lta_steer_2)

    # *** gas and brake ***

    # on entering standstill, send standstill request for older TSS-P cars that aren't designed to stay engaged at a stop
    if self.CP.carFingerprint not in NO_STOP_TIMER_CAR or self.CP_SP.enableGasInterceptor:
      if CS.out.standstill and not self.last_standstill and (self.CP_SP.enableGasInterceptor or not self.CP_SP.flags & ToyotaFlagsSP.STOP_AND_GO_HACK):
        self.standstill_req = True
      if CS.pcm_acc_status != 8:
        # pcm entered standstill or it's disabled
        self.standstill_req = False

    else:
      # if user engages at a stop with foot on brake, PCM starts in a special cruise standstill mode. on resume press,
      # brakes can take a while to ramp up causing a lurch forward. prevent resume press until planner wants to move.
      # don't use CC.cruiseControl.resume since it is gated on CS.cruiseState.standstill which goes false for 3s after resume press
      # whitelist hybrids as they do not have this issue and can stay stopped after resume press
      if not self.CP.flags & ToyotaFlags.HYBRID.value:
        should_resume = actuators.accel > 0
        if should_resume:
          self.standstill_req = False

        if not should_resume and CS.out.cruiseState.standstill:
          self.standstill_req = True

    self.last_standstill = CS.out.standstill

    # handle UI messages
    fcw_alert = hud_control.visualAlert == VisualAlert.fcw
    # HL-FIX(hud-alert-debounce): steerRequired is mirrored to the cluster as LDA_ALERT, Toyota's 'hold
    # the wheel' pictogram. Driver monitoring's vision<->wheel-touch policy switch re-raises that alert
    # on every face-detection flip, and in low sun it flickered at 0.1-0.3 s on / 0.1-0.2 s off (15 blips
    # on the 2026-10-15 trip; the car's own camera alerted on none of them). The dash must not strobe on
    # that, so LDA_ALERT follows steerRequired only once it has held for HUD_STEER_ALERT_DEBOUNCE_FRAMES
    # in the new direction: a sub-0.5 s blip never reaches the cluster, a burst of blips with sub-0.5 s
    # gaps becomes one steady pictogram, and the real cases (2 s steerTempUnavailableSilent, door open,
    # saturation, a steady DM prompt) show 0.5 s later and clear 0.5 s later. FCW and the lane-departure
    # visual stay immediate: short by nature and time-critical.
    steer_required = hud_control.visualAlert == VisualAlert.steerRequired
    if steer_required != self.steer_required_prev:
      self.steer_required_frames = 0
    self.steer_required_prev = steer_required
    self.steer_required_frames = min(self.steer_required_frames + 1, HUD_STEER_ALERT_DEBOUNCE_FRAMES)
    if self.steer_required_frames >= HUD_STEER_ALERT_DEBOUNCE_FRAMES:
      self.steer_required_shown = steer_required
    steer_alert = self.steer_required_shown or hud_control.visualAlert == VisualAlert.ldw
    lead = hud_control.leadVisible or CS.out.vEgo < 12.  # at low speed we always assume the lead is present so ACC can be engaged

    if self.CP.openpilotLongitudinalControl:
      if self.frame % 3 == 0:
        # Press distance button until we are at the correct bar length. Only change while enabled to avoid skipping startup popup
        if self.frame % 6 == 0 and self.CP.openpilotLongitudinalControl:
          desired_distance = 4 - hud_control.leadDistanceBars
          if CS.out.cruiseState.enabled and CS.pcm_follow_distance != desired_distance:
            self.distance_button = not self.distance_button
          else:
            self.distance_button = 0

        # internal PCM gas command can get stuck unwinding from negative accel so we apply a generous rate limit
        pcm_accel_cmd = actuators.accel
        if CC.longActive:
          pcm_accel_cmd = rate_limit(pcm_accel_cmd, self.prev_accel, ACCEL_WINDDOWN_LIMIT, ACCEL_WINDUP_LIMIT)
        self.prev_accel = pcm_accel_cmd

        # calculate amount of acceleration PCM should apply to reach target, given pitch.
        # clipped to only include downhill angles, avoids erroneously unsetting PERMIT_BRAKING when stopping on uphills
        accel_due_to_pitch = math.sin(min(self.pitch.x, 0.0)) * ACCELERATION_DUE_TO_GRAVITY
        # TODO: on uphills this sometimes sets PERMIT_BRAKING low not considering the creep force
        net_acceleration_request = pcm_accel_cmd + accel_due_to_pitch

        # GVC does not overshoot ego acceleration when starting from stop, but still has a similar delay
        if not self.CP.flags & ToyotaFlags.SECOC.value:
          a_ego_blended = float(np.interp(CS.out.vEgo, [1.0, 2.0], [CS.gvc, CS.out.aEgo]))
        else:
          a_ego_blended = CS.out.aEgo

        # wind down integral when approaching target for step changes and smooth ramps to reduce overshoot
        prev_aego = self.aego.x
        self.aego.update(a_ego_blended)
        j_ego = (self.aego.x - prev_aego) / (DT_CTRL * 3)

        future_t = float(np.interp(CS.out.vEgo, [2., 5.], [0.25, 0.5]))
        a_ego_future = a_ego_blended + j_ego * future_t

        if CC.longActive:
          # constantly slowly unwind integral to recover from large temporary errors
          self.long_pid.i -= ACCEL_PID_UNWIND * float(np.sign(self.long_pid.i))

          error_future = pcm_accel_cmd - a_ego_future

          if not stopping:
            # Toyota's PCM slowly responds to changes in pitch. On change, we amplify our
            # acceleration request to compensate for the undershoot and following overshoot
            pitch_compensation = float(np.clip(math.sin(self.pitch_hp.x) * ACCELERATION_DUE_TO_GRAVITY,
                                               -MAX_PITCH_COMPENSATION, MAX_PITCH_COMPENSATION))
            pcm_accel_cmd += pitch_compensation

          pcm_accel_cmd = self.long_pid.update(error_future,
                                               speed=CS.out.vEgo,
                                               feedforward=pcm_accel_cmd,
                                               freeze_integrator=actuators.longControlState != LongCtrlState.pid)
        else:
          self.long_pid.reset()

        # Along with rate limiting positive jerk above, this greatly improves gas response time
        # Consider the net acceleration request that the PCM should be applying (pitch included)
        net_acceleration_request_min = min(actuators.accel + accel_due_to_pitch, net_acceleration_request)
        if net_acceleration_request_min < 0.2 or stopping or not CC.longActive:
          self.permit_braking = True
        elif net_acceleration_request_min > 0.3:
          self.permit_braking = False
        if self.handback is not None:  # HL-FIX(handback-permit): no brake tap at the hand-back after the accelerator
          # a frame that carries the cancel request counts as not engaged: the bit is the one above and the rule starts over
          self.permit_braking = self.handback.update(self.permit_braking, CC.enabled and not pcm_cancel_cmd, CS.out.gasPressed,
                                                     CC.longActive, stopping, actuators.accel, CS.out.vEgo, accel_due_to_pitch,
                                                     CS.pcm_acc_status)

        pcm_accel_cmd = pcm_accel_cmd if self.CP.carFingerprint in TSS2_CAR else actuators.accel
        pcm_accel_cmd = float(np.clip(pcm_accel_cmd, self.params.ACCEL_MIN, self.params.ACCEL_MAX))

        main_accel_cmd = 0. if self.CP.flags & ToyotaFlags.SECOC.value else pcm_accel_cmd
        # HL-FEAT(stock-hud-lat-off): stock-idle ACC_CONTROL bytes while cruise is not engaged on
        # EITHER side. Gating on the PCM too keeps three windows bit-identical to upstream: the
        # hybrid's <=1.5 s brake-blend after a pedal release, every CANCEL_REQ frame (the silent
        # cancel was road-validated with upstream bits), and the 1-3 frame engage latency.
        stock_idle = (bool(self.CP_SP.flags & ToyotaFlagsSP.STOCK_HUD_LAT_OFF)
                      and not CC.enabled and not CS.out.cruiseState.enabled)
        can_sends.append(toyotacan.create_accel_command(self.packer, main_accel_cmd, pcm_cancel_cmd, self.permit_braking, self.standstill_req, lead,
                                                        CS.acc_type, fcw_alert, self.distance_button, stock_idle=stock_idle))
        if self.CP.flags & ToyotaFlags.SECOC.value:
          acc_cmd_2 = toyotacan.create_accel_command_2(self.packer, pcm_accel_cmd)
          acc_cmd_2 = add_mac(self.secoc_key,
                              int(CS.secoc_synchronization['TRIP_CNT']),
                              int(CS.secoc_synchronization['RESET_CNT']),
                              self.secoc_acc_message_counter,
                              acc_cmd_2)
          self.secoc_acc_message_counter += 1
          can_sends.append(acc_cmd_2)

        self.accel = pcm_accel_cmd

    else:
      # we can spam can to cancel the system even if we are using lat only control
      if pcm_cancel_cmd:
        if self.CP.flags & ToyotaFlags.UNSUPPORTED_DSU:
          can_sends.append(toyotacan.create_acc_cancel_command(self.packer))
        else:
          can_sends.append(toyotacan.create_accel_command(self.packer, 0, pcm_cancel_cmd, True, False, lead, CS.acc_type, False, self.distance_button))

    can_sends.extend(GasInterceptorCarController.create_gas_command(self, CC, CS, actuators, self.packer, self.frame))

    # *** hud ui ***
    if self.CP.carFingerprint != CAR.TOYOTA_PRIUS_V:
      # ui mesg is at 1Hz but we send asap if:
      # - there is something to display
      # - there is something to stop displaying
      send_ui = False
      if ((fcw_alert or steer_alert) and not self.alert_active) or \
         (not (fcw_alert or steer_alert) and self.alert_active):
        send_ui = True
        self.alert_active = not self.alert_active
      elif pcm_cancel_cmd:
        # forcing the pcm to disengage causes a bad fault sound so play a good sound instead
        send_ui = True

      # HL-FEAT(stock-hud-lat-off): "LKA switched on" for the cluster. MADS 'paused' is an ENABLED
      # state, so mads.enabled survives standstill and blinker-pause (where the symbol must stay),
      # but it ALSO survives Park/Reverse/Neutral, an open door, an unlatched belt and the park
      # brake -- the car-side conditions MADS pauses on (mads/state.py GEARS_ALLOW_PAUSED). Stock
      # shows LKA OFF in those, and openpilot cannot engage there either, so gate on them. Brake
      # hold and standstill are deliberately NOT in this list: those are pauses while driving.
      mads_on = bool(CC_SP.mads.enabled) if CC_SP.mads.available else CC.enabled
      car_drivable = (CS.out.gearShifter in HUD_DRIVABLE_GEARS and not CS.out.seatbeltUnlatched
                      and not CS.out.doorOpen and not CS.out.parkingBrake)
      hud_lat_enabled = mads_on and car_drivable
      stock_hud = bool(self.CP_SP.flags & ToyotaFlagsSP.STOCK_HUD_LAT_OFF)
      # HL-FEAT(stock-hud-lines): controlsd reports real marker visibility now (fork-wide, not behind
      # this flag). With the flag off, keep upstream's always-solid lines so flag-off stays upstream
      # byte for byte on the wire.
      left_line = hud_control.leftLaneVisible if stock_hud else True
      right_line = hud_control.rightLaneVisible if stock_hud else True
      # HL-FEAT(stock-hud-lat-off): the cluster's "Lane Keep Assist ON" pop-up (LDA_ON_MESSAGE) is
      # deliberately never raised. The camera shows it for 6 s when its own LTA turns on; r28
      # mirrored that and r29/r30 raised it on our own on-edge, but the owner preferred no text at all
      # (2026-10-03). The symbol and lines are sent at once when the symbol changes, like the camera.
      if stock_hud and hud_lat_enabled != self.hud_lat_enabled_sent:
        send_ui = True
      if self.frame % 20 == 0 or send_ui:
        self.hud_lat_enabled_sent = hud_lat_enabled
        can_sends.append(toyotacan.create_ui_command(self.packer, steer_alert, pcm_cancel_cmd, left_line, right_line,
                                                     hud_control.leftLaneDepart, hud_control.rightLaneDepart, CC.latActive,
                                                     CS.lkas_hud, stock_hud_when_lat_off=stock_hud, lat_enabled=hud_lat_enabled))

      if (self.frame % 100 == 0 or send_ui) and self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
        can_sends.append(toyotacan.create_fcw_command(self.packer, fcw_alert))

    # keep radar disabled
    if self.frame % 20 == 0 and self.CP.flags & ToyotaFlags.DISABLE_RADAR.value:
      can_sends.append(make_tester_present_msg(0x750, 0, 0xF))

    if self.CP_SP.flags & ToyotaFlagsSP.ENHANCED_BSM:
      can_sends.extend(self.enhanced_bsm.update(CS, self.frame))

    # HL-FEAT(low-set-speed): the comma's number on the dash. While the carstate's rule shows one (CarStateSP.cruiseLowDash),
    # send the car's latest 0x399 frame with only that number in it, at 20 Hz and only with openpilot engaged. The panda
    # checks the frame against the car's latest one and the engagement on its own, newer view of the car (toyota.h). CC
    # trails that view by a few frames, so a brake press holds the send back here too: the panda ends controls on the press
    # itself, before the cruise computer reports the cruise off. At any other edge a refused frame just does not go out
    if self.low_set_speed_dash and CS.low_set_speed is not None and CC.enabled and not CS.out.brakePressed and \
       self.frame % DASH_SEND_EVERY == 0:
      sm_frame = CS.low_set_speed.dash_frame
      if sm_frame is not None:
        can_sends.append(CanData(SM_ADDR, sm_frame, SM_BUS))

    new_actuators = actuators.as_builder()
    new_actuators.torque = apply_torque / self.params.STEER_MAX
    new_actuators.torqueOutputCan = apply_torque
    new_actuators.steeringAngleDeg = self.last_angle
    new_actuators.accel = self.accel
    new_actuators.gas = self.gas

    self.frame += 1
    return new_actuators, can_sends
