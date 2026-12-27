#!/usr/bin/env python3
"""HL-FEAT(angle-steer): the Highlander steered by angle, in lockstep. The panda (opendbc/safety/modes/toyota.h) should
accept the frames the car controller sends in this mode: a refused STEERING_LTA frame is a frame the EPS never gets, and an
EPS that stops hearing its steering message faults (the relay is closed, so the comma is its only source).

A real Highlander car controller, built through the car-start latch with the switch on, runs into libsafety initialized as
pandad does it (CarParams.safetyConfigs, CarParamsSP.safetyParam). Every 10 ms frame the car's bytes go to the panda (the
EPS's angle, driver torque and motor torque on STEER_TORQUE_SENSOR at 50 Hz, the wheel rate, the wheel speeds, the EPS
state), then to the car side, then every message the car controller sends goes through the panda's tx hook.

What the rig models of the car:
  - the EPS state. EPS_STATUS.LTA_STATE is 5 (active) once two STEERING_LTA frames in a row with the request set got
    through the panda, and 1 (standby) otherwise: an EPS that steers by the request while it hears it. A test forces a
    fault state with eps_fault. This is the DBC's meaning of the two values; what this car's EPS reports in angle mode
    has not been seen yet.
  - the panda ahead of the car side (lead). On the car the panda hears every frame before openpilot does. With lead 1
    the panda always holds one STEER_TORQUE_SENSOR sample the car side has not been shown yet (the car side gets each
    sample when the next one is on the bus, 20 ms later, and the car's other frames 20 ms late as well).
  - a wheel that follows a frame only if the panda let it through.

What the tests show, each under both hand rules:
1. Scripted drives, with the panda in the same instant and a sample ahead: engage and track, a wheel that does not
   follow, a hand that comes on and goes firm, driver and EPS torques that swing through zero beyond their limits with
   none to four small samples in between, torque samples that last one control frame, a fast wheel, the wheel beyond
   what the EPS accepts, openpilot off and on, the driver at 500, an EPS fault with a hand on the wheel (the fallback
   rule for the rest of the drive), speed from standstill to the highway. No frame is refused.
2. Random drives: the wheel, the hand, the speed, the motor torque and openpilot's angle each wander on their own, with
   jumps, far beyond anything a car does, torque samples that last one control frame between two STEERING_LTA frames,
   and the car's 50 Hz sensor frames slipping against the controller's clock. The rate signal is the wheel's own
   motion. With the panda in the same instant no frame is refused. With the panda a sample ahead the only refused
   frames are of the kind named in 3b, one at a time.
3. The refused frames that are accepted, one frame per swing, the next frame accepted (the two stay in step):
   a. the panda TWO samples ahead: a driver or EPS torque that swings beyond its limit on both sides on two samples
      next to each other. The panda has both before the car side has either.
   b. the panda ONE sample ahead: an EPS torque that was already up (over a fifth of the ceiling), touches it and swings beyond
      it on the other side within the panda's six samples, with no sample past zero in between. HL-FEAT(angle-limit): one
      touch in a loaded curve does not wind the force down any more (that is what cost the force on the first drive, and at
      every bump), so nothing told the car side a swing was coming. A swing that begins at next to nothing, one with a sample
      past zero before its far extreme, and every driver torque swing cost nothing.
   Every refused frame in these tests is explained by a mirror of the panda's rules in this file, and a refused frame
   that is not of the kind a test allows fails it with the frame's context.
4. Losing step and finding it again. The panda allows steering just before openpilot starts (the wheel turning), or up
   to 40 ms after: the idle frames at the start keep the two in step, no frame refused. The panda's permission drops
   mid-curve and returns, or comes later than that at a start: the frames in between are refused, as they must be, and
   the watchdog on the EPS state ends the refusals (after 0.2 s of standby, 0.5 s on the first engagement of a drive)
   and steering resumes; with the watchdog off (the negative control) the same drive is refused for good. Under comma's
   rule with a firm hand the target is the wheel's own angle and the two are in step again without the watchdog. An EPS
   that never reports active costs three releases of 0.5 s at the first steering of a drive, then the watchdog stands
   down. Starts the panda refuses do not add up to that over several engagements. What is left, as an expected failure
   because this rig does not model openpilot's own check of the panda's permission (which ends such a stretch after 1
   or 2 s): ONE stretch of 2.5 s or more of steering without the panda's permission, before the EPS has ever been
   active, leaves the drive without the watchdog.
5. Negative controls: the same car controller against a panda without this mode's bit (an old panda firmware: the
   reason for openpilot's old-panda guard), the torque-like rule against a panda with comma's rule, and the rules with
   observe() cut out all get frames refused.

6. HL-FEAT(angle-limit): the same drives with a raised force limit (ToyotaAngleSteeringForce), the panda and the car side each
   decoding it from the same bits, and the negative control: a raised car side against a panda at 1500 gets frames refused.
7. HL-FEAT(wheel-limit): the same with a raised wheel limit (ToyotaAngleSteeringWheel): tight corners past 95 deg, scripted and
   random, with nothing refused that is not refused at 95 and never an idle frame beyond 94.9461 deg, and the negative control.

The one test marked expectedFailure says above itself what it shows and why it is left failing.

Mac only, in opendbc's safety suite: never in the device gate.
"""
import math
import random
import unittest
from collections import deque
from typing import NamedTuple

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.lateral import get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.structs import CarParams
from opendbc.car.toyota.carcontroller import MAX_USER_TORQUE
from opendbc.car.toyota.values import EPS_SCALE, ToyotaFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota import angle_steer as A
from opendbc.sunnypilot.car.toyota.values import ToyotaSafetyFlagsSP

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
DBC = "toyota_nodsu_pt_generated"
FINGERPRINT = {i: {} for i in range(7)}
CAR_SETTINGS = {"ToyotaStandstillBrakeHold": "1"}  # the car's own SP bits sit next to the mode's
STEERING_LKA = 0x2E4
STEERING_LTA = 0x191
ANGLE_UNIT = 0.0573
DEG_TO_CAN = 17.452007  # toyota.h angle_deg_to_can
EPS_RAW_SCALE = EPS_SCALE[HIGHLANDER] / 100.
EPS_ACTIVE, EPS_STANDBY, EPS_FAULT = 5, 1, 25
EPS_ACTIVE_AFTER = 2  # accepted request frames in a row before the modelled EPS reports active

# toyota.h, in CAN units
MAX_ANGLE = 1657
TRACK, TRACK_FIRM = 140, 70
PANDA_DRIVER_FIRM, PANDA_DRIVER_MAX, PANDA_EPS_MAX = 150, 500, 1500
# the names this file gives the panda's reasons to refuse a STEERING_LTA frame
EPS_CEILING = "force with the EPS torque over the ceiling"
FIRM_FORCE = "force under a firm hand (comma's rule)"
FIRM_TRACK = "target further from the wheel than the firm bound"
DRIVER_500 = "request with the driver over 500"
NO_PERMISSION = "request without the panda's permission"
CASCADE = "angle step over the jerk limit, from the panda's last angle"


def build_interface(torque_feel: bool, force: int = PANDA_EPS_MAX, wheel: int = 95):
  CarInterface = interfaces[HIGHLANDER]
  CP = CarInterface.get_params(HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  settings = dict(CAR_SETTINGS, ToyotaAngleSteering="1", ToyotaAngleSteeringTorqueFeel="1" if torque_feel else "0",
                  ToyotaAngleSteeringForce=str(force), ToyotaAngleSteeringWheel=str(wheel))
  setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in settings.items()])
  return CarInterface(CP, CP_SP)


class Lta(NamedTuple):
  req: bool
  angle: float     # deg
  wind_down: int
  ok: bool = True  # the panda let it through


class Panda(NamedTuple):
  """What the panda held when it judged a STEERING_LTA frame, read from it just before its tx hook ran."""
  allowed: bool
  last: int        # the last angle it accepted, or the wheel's after a refusal, CAN units
  wheel_min: int   # the smallest and largest of its last six samples
  wheel_max: int
  driver_min: int
  driver_max: int
  eps_min: int
  eps_max: int
  v_min: float     # m/s


def over(lo: int, hi: int, limit: int) -> bool:
  """toyota.h toyota_torque_over_limit: the smallest and the largest sample both beyond +-limit."""
  return (lo > limit or lo < -limit) and (hi > limit or hi < -limit)


def pandas_reasons(lta: Lta, units: int, panda: Panda, torque_feel: bool, VM, limits, eps_max: int = PANDA_EPS_MAX,
                   request_max: int = MAX_ANGLE) -> list[str]:
  """The panda's rules for a STEERING_LTA frame in this mode (toyota_tx_hook and opendbc/safety/lateral.h), written out
  again here so a refused frame can say why. Not modelled: the count of frames per 250 ms."""
  reasons = []
  firm = over(panda.driver_min, panda.driver_max, PANDA_DRIVER_FIRM)
  if lta.req:
    if not panda.allowed:
      reasons.append(NO_PERMISSION)
    else:
      v = max(panda.v_min - 1., 1.)
      if abs(units - panda.last) > int(get_max_angle_delta_vm(v, VM, limits) * DEG_TO_CAN + 1.):
        reasons.append(CASCADE)
      if abs(units) > int(get_max_angle_vm(v, VM, limits) * DEG_TO_CAN + 1.):
        reasons.append("angle over the lateral acceleration limit")
    if abs(units) > request_max:
      reasons.append("request beyond what the EPS accepts")
    track = TRACK_FIRM if firm else TRACK
    if units > panda.wheel_max + track or units < panda.wheel_min - track:
      reasons.append(FIRM_TRACK if firm else "target further from the wheel than the bound")
    if over(panda.driver_min, panda.driver_max, PANDA_DRIVER_MAX):
      reasons.append(DRIVER_500)
  else:
    lo = max(-MAX_ANGLE, min(panda.wheel_min, MAX_ANGLE)) - 1
    hi = max(-MAX_ANGLE, min(panda.wheel_max, MAX_ANGLE)) + 1
    if not lo <= units <= hi:
      reasons.append("idle angle away from the wheel")
    if lta.wind_down:
      reasons.append("force without a request")
  if lta.wind_down not in (0, 100):
    reasons.append("force neither none nor full")
  if firm and lta.wind_down and not torque_feel:
    reasons.append(FIRM_FORCE)
  if over(panda.eps_min, panda.eps_max, eps_max) and lta.wind_down:
    reasons.append(EPS_CEILING)
  return reasons


class Drive:
  """One car start: the car controller and the panda set up from the same CarParams and CarParamsSP, stepped together.
  lead: how many STEER_TORQUE_SENSOR samples the panda holds that the car side has not been shown yet (each sample is
  shown when `lead` newer ones are on the bus; the car's other frames 20 ms later per sample of lead).
  watchdog=False keeps EPS_STATUS.LTA_STATE from the rules (the negative control for the watchdog)."""

  def __init__(self, safety, torque_feel: bool, panda_param_sp=None, lead=0, watchdog=True, force=PANDA_EPS_MAX, wheel=95):
    self.safety = safety
    self.torque_feel = torque_feel
    self.CI = build_interface(torque_feel, force, wheel)
    self.rule = self.CI.CC.angle_steer
    assert self.rule is not None and self.rule.torque_feel == torque_feel
    if not watchdog:
      update = self.rule.update
      self.rule.update = lambda *args: update(*args[:8], None)
    safety.init_tests()
    safety.set_current_safety_param_sp(self.CI.CP_SP.safetyParam if panda_param_sp is None else panda_param_sp)
    config = self.CI.CP.safetyConfigs[0]
    assert config.safetyModel == CarParams.SafetyModel.toyota
    assert safety.set_safety_hooks(CarParams.SafetyModel.toyota, config.safetyParam) == 0
    safety.set_current_safety_param_sp(0)  # the mode latched its SP at init
    self.panda_feel = bool(safety.safety_a.setup.toyota_sp_angle_torque_feel)
    self.eps_max = int(safety.safety_a.setup.toyota_lta_max_meas_torque)  # the panda's own, HL-FEAT(angle-limit)
    self.request_max = int(safety.safety_a.setup.toyota_sp_angle_max)  # HL-FEAT(wheel-limit)
    self.packer = CANPacker(DBC)
    self.t = 1_000_000_000  # ns
    self.frame = 0
    self.lead = lead
    self.heard: deque[list] = deque()          # the car's frames the car side has not been shown yet
    self.heard_samples: deque[tuple] = deque()  # and its STEER_TORQUE_SENSOR samples
    # the car
    self.wheel = 0.      # deg, the EPS's own angle
    self.rate = 0.       # deg/s
    self.driver = 0      # driver torque
    self.eps = 0.        # scaled EPS torque
    self.v = 0.          # m/s
    self.accepted = 0    # STEERING_LTA frames in a row with the request set that the panda let through
    self.eps_fault: int | None = None  # set to an EPS fault state: reported on LKA_STATE and LTA_STATE until None again
    self.sensor_phase = 0     # the control frame parity the car's 50 Hz STEER_TORQUE_SENSOR comes on (0: with our STEERING_LTA)
    self.sensor_slip = False  # set for a frame: the car's 50 Hz clock is not ours, a sample comes a frame early or is missed
    self.odd_samples = 0      # counted by the random drive: torque samples that lasted one control frame between two STEERING_LTA
    self.wheel_max = A.STEER_ANGLE_MAX if wheel == 95 else float(wheel)  # HL-FEAT(wheel-limit)
    self.sent: list[Lta] = []
    self.seen: list[Panda] = []  # per sent frame, what the panda held when it judged it
    self.blocked: list[tuple[int, int, bytes, dict]] = []
    for _ in range(10):  # fill the car side's parser and the panda's sample windows before anything is judged
      self.step(lat_active=False)
    self.sent.clear()
    self.seen.clear()
    self.blocked.clear()
    safety.set_controls_allowed(True)

  @property
  def lta_state(self) -> int:
    """EPS_STATUS.LTA_STATE as the modelled EPS reports it now."""
    if self.eps_fault is not None:
      return self.eps_fault
    return EPS_ACTIVE if self.accepted >= EPS_ACTIVE_AFTER else EPS_STANDBY

  def panda(self) -> Panda:
    s = self.safety
    state = s.safety_a.state
    return Panda(bool(s.get_controls_allowed() or s.get_controls_allowed_lateral()), state.desired_angle_last,
                 state.angle_meas.min, state.angle_meas.max, state.torque_driver.min, state.torque_driver.max,
                 state.torque_meas.min, state.torque_meas.max, s.get_vehicle_speed_min())

  def step(self, lat_active=True, desired=0.) -> Lta | None:
    self.t += int(DT_CTRL * 1e9)
    car = [
      self.packer.make_can_msg("STEER_ANGLE_SENSOR", 0, {"STEER_ANGLE": self.wheel, "STEER_RATE": self.rate}),
      self.packer.make_can_msg("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.v * 3.6 for w in ("FL", "FR", "RL", "RR")}),
      self.packer.make_can_msg("EPS_STATUS", 0, {"LKA_STATE": EPS_STANDBY if self.eps_fault is None else self.eps_fault,
                                                 "LTA_STATE": self.lta_state}),
    ]
    sample = None
    if (self.frame % 2 == self.sensor_phase) != self.sensor_slip:  # 50 Hz (sensor_slip: this one frame early or late)
      sample = self.packer.make_can_msg("STEER_TORQUE_SENSOR", 0, {"STEER_ANGLE": self.wheel, "STEER_TORQUE_DRIVER": self.driver,
                                                                  "STEER_TORQUE_EPS": self.eps / EPS_RAW_SCALE})
    # the panda hears the car now
    self.safety.set_timer(self.t // 1000)
    for addr, dat, bus in car + ([sample] if sample is not None else []):
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
    # the car side is shown each STEER_TORQUE_SENSOR sample when `lead` newer ones are on the bus, the rest as much later
    self.heard.append(car)
    shown = self.heard.popleft() if len(self.heard) > 2 * self.lead else []
    if sample is not None:
      self.heard_samples.append(sample)
      if len(self.heard_samples) > self.lead:
        shown = shown + [self.heard_samples.popleft()]
    self.CI.update([(self.t, shown)])

    CC = structs.CarControl()
    CC.enabled = True
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = float(desired)
    _, msgs = self.CI.apply(CC.as_reader(), structs.CarControlSP(), self.t)
    lta = None
    for addr, dat, bus in msgs:
      panda = self.panda() if addr == STEERING_LTA else None
      ok = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      ctx = dict(wheel=self.wheel, rate=self.rate, driver=self.driver, eps=self.eps, v=self.v, lat_active=lat_active, desired=desired)
      if addr == STEERING_LKA:
        assert not dat[0] & 1 and dat[1:3] == b"\x00\x00", "LKA actuation in angle mode"
      if addr == STEERING_LTA:
        req, req2 = bool(dat[0] & 1), bool(dat[3] & 2)
        assert req == req2
        units = int.from_bytes(dat[1:3], "big", signed=True)
        lta = Lta(req, units * ANGLE_UNIT, dat[5], ok)
        assert lta.wind_down in (0, 100) and (lta.req or lta.wind_down == 0)
        assert abs(lta.angle) <= (self.wheel_max if lta.req else A.STEER_ANGLE_MAX) + ANGLE_UNIT  # idle frames: never beyond 94.9461
        self.sent.append(lta)
        self.seen.append(panda)
        self.accepted = self.accepted + 1 if req and ok else 0
        if not ok:
          CS = self.CI.CS
          ctx.update(lta=lta, units=units, panda=panda, lta_index=len(self.sent) - 1,
                     reasons=pandas_reasons(lta, units, panda, self.panda_feel, self.rule.VM, self.rule.limits, self.eps_max, self.request_max),
                     car_side=dict(wheel=round(CS.torque_sensor_angle_deg, 2), driver=CS.out.steeringTorque, eps=round(CS.out.steeringTorqueEps),
                                   v=round(CS.out.vEgoRaw, 2), lta_state=CS.eps_lta_state,
                                   eps_window=(min(self.rule.eps_samples), max(self.rule.eps_samples)),
                                   driver_window=(min(self.rule.driver_samples), max(self.rule.driver_samples))))
      if not ok:
        self.blocked.append((self.frame, addr, bytes(dat), ctx))
    self.frame += 1
    return lta

  def run(self, n, follow=1.0, **kw):
    """n frames. follow: how much of the way to the last set command the wheel goes per STEERING_LTA frame the panda let
    through (1 = a perfect EPS, 0 = a wheel that does not move). Attributes of the car are set from kw first; lat_active
    and desired go to step."""
    step_kw = {k: kw.pop(k) for k in ("lat_active", "desired") if k in kw}
    for k, v in kw.items():
      setattr(self, k, v)
    for _ in range(n):
      lta = self.step(**step_kw)
      if lta is not None and lta.req and lta.ok and follow:
        self.wheel += follow * (lta.angle - self.wheel)

  def refused_after(self, frame: int) -> list[tuple[int, int, bytes, dict]]:
    return [b for b in self.blocked if b[0] >= frame]


def describe(blocked: list) -> str:
  """The first refused frames with what the panda and the car side each held, for a failure message."""
  lines = [f"{len(blocked)} frames refused by the panda"]
  for frame, addr, dat, ctx in blocked[:4]:
    lines.append(f"  control frame {frame} addr {hex(addr)} bytes {dat.hex()}: {ctx.get('reasons', '?')}")
    lines.append(f"    sent {ctx.get('lta')}  the car now {({k: ctx[k] for k in ('wheel', 'rate', 'driver', 'eps', 'v', 'lat_active', 'desired')})}")
    lines.append(f"    the panda held {ctx.get('panda')}")
    lines.append(f"    the car side had {ctx.get('car_side')}")
  return "\n".join(lines)


def not_a_residual(drive: Drive, entry: tuple, allowed=(EPS_CEILING,)) -> str | None:
  """None if this refused frame is of the accepted kind, else what is wrong with it. The accepted kind: a STEERING_LTA
  frame with the request set, refused ONLY by rules on a torque window (`allowed`), while that window of the panda's
  swings beyond the limit on both sides (not a steady torque) and the car side's own window does not yet, with the next
  STEERING_LTA frame accepted (the two are not out of step)."""
  limits = {EPS_CEILING: drive.eps_max, FIRM_FORCE: PANDA_DRIVER_FIRM, FIRM_TRACK: PANDA_DRIVER_FIRM, DRIVER_500: PANDA_DRIVER_MAX}
  _, addr, _, ctx = entry
  if addr != STEERING_LTA:
    return "not a STEERING_LTA frame"
  if not ctx["reasons"] or not set(ctx["reasons"]) <= set(allowed):
    return f"refused for {ctx['reasons']}, accepted here: {list(allowed)}"
  if not ctx["lta"].req:
    return "a frame without the request"
  panda = ctx["panda"]
  for reason in ctx["reasons"]:
    limit = limits[reason]
    lo, hi = (panda.eps_min, panda.eps_max) if reason == EPS_CEILING else (panda.driver_min, panda.driver_max)
    if not (lo < -limit and hi > limit):
      return "the panda's window does not swing: a steady torque beyond the limit"
    car_lo, car_hi = ctx["car_side"]["eps_window" if reason == EPS_CEILING else "driver_window"]
    if car_lo < -limit and car_hi > limit:
      return "the car side had seen both extremes of the swing"
  index = ctx["lta_index"]
  if index + 1 < len(drive.sent) and not drive.sent[index + 1].ok:
    return "the next frame was refused too"
  return None


class TestAngleSteerLockstep(unittest.TestCase):
  safety = libsafety_py.libsafety

  def tearDown(self):
    self.safety.init_tests()

  def assertNothingBlocked(self, drive: Drive, since: int = 0):
    blocked = drive.refused_after(since)
    self.assertEqual(0, len(blocked), describe(blocked))

  def one_frame_residuals(self, drive: Drive, allowed=(EPS_CEILING,)) -> int:
    """Checks that every refused frame of this drive is of the accepted kind (not_a_residual). Returns how many."""
    for entry in drive.blocked:
      self.assertIsNone(not_a_residual(drive, entry, allowed), describe([entry]))
    return len(drive.blocked)

  def test_setup(self):
    for feel in (False, True):
      d = Drive(self.safety, feel)
      setup = self.safety.safety_a.setup
      self.assertTrue(setup.toyota_lta and setup.toyota_sp_angle_steering and setup.toyota_brake_hold_res)
      self.assertEqual(feel, bool(setup.toyota_sp_angle_torque_feel))
      want = ToyotaSafetyFlagsSP.ANGLE_STEERING | (ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL if feel else 0)
      self.assertEqual(want, d.CI.CP_SP.safetyParam & (ToyotaSafetyFlagsSP.ANGLE_STEERING | ToyotaSafetyFlagsSP.ANGLE_STEERING_TORQUE_FEEL))

  # *** the rig's own model of the EPS and of the panda's lead ***

  def test_eps_state_model(self):
    for lead in (0, 1):
      d = Drive(self.safety, True, lead=lead)
      d.run(40, lat_active=False, v=20.)
      self.assertEqual(EPS_STANDBY, d.lta_state)
      self.assertEqual(EPS_STANDBY, d.CI.CS.eps_lta_state)
      d.run(2 * A.ENGAGE_IDLE_FRAMES, desired=2.)  # the idle frames
      self.assertEqual((False, EPS_STANDBY), (d.sent[-1].req, d.lta_state))
      d.run(2)
      self.assertEqual((True, EPS_STANDBY), (d.sent[-1].req, d.lta_state))  # one request frame through: not yet
      d.run(2)
      self.assertEqual((True, EPS_ACTIVE), (d.sent[-1].req, d.lta_state))   # two in a row: active
      d.run(1 + 2 * lead)
      self.assertEqual(EPS_ACTIVE, d.CI.CS.eps_lta_state)  # and the car side reads it a frame later, plus the lead
      d.run(40)
      self.assertTrue(d.rule.seen_active and d.rule.was_active)
      # a frame without the request, or one the panda refuses: standby
      d.run(2, lat_active=False)
      self.assertEqual(EPS_STANDBY, d.lta_state)
      d.run(20)
      self.assertEqual(EPS_ACTIVE, d.lta_state)
      self.safety.set_controls_allowed(False)
      d.run(2)
      self.assertEqual((False, EPS_STANDBY), (d.sent[-1].ok, d.lta_state))
      self.safety.set_controls_allowed(True)
      # a forced fault state is reported as it is, on both state signals, and is openpilot's steering fault
      d.run(40, lat_active=False)
      d.run(40)
      d.eps_fault = EPS_FAULT
      d.run(1 + 2 * lead)
      self.assertEqual((EPS_FAULT, EPS_FAULT), (d.lta_state, d.CI.CS.eps_lta_state))
      self.assertTrue(d.CI.CS.out.steerFaultTemporary)
      d.eps_fault = None
      d.run(1 + 2 * lead)
      self.assertFalse(d.CI.CS.out.steerFaultTemporary)

  def test_lead_shows_the_car_side_older_frames(self):
    for lead in (0, 1, 2):
      d = Drive(self.safety, True, lead=lead)
      d.run(40, lat_active=False, v=20., wheel=1., driver=10)
      d.run(1, lat_active=False, wheel=5., driver=77)  # a control frame with a STEER_TORQUE_SENSOR sample
      self.assertEqual(77, self.safety.get_torque_driver_max())  # the panda has it
      for late in range(2 * lead):
        self.assertEqual(10, d.CI.CS.out.steeringTorque, (lead, late))  # the car side not yet
        d.run(1, lat_active=False)
      self.assertEqual(77, d.CI.CS.out.steeringTorque)
      self.assertAlmostEqual(5., d.CI.CS.torque_sensor_angle_deg, delta=ANGLE_UNIT)

  def test_the_mirror_explains_what_the_panda_refuses(self):
    # the reasons this file gives are the panda's own: frames built to break one rule each are refused with that reason
    d = Drive(self.safety, False)
    d.run(40, lat_active=False, v=20., wheel=0.)
    d.run(100, desired=0.)
    self.assertNothingBlocked(d)

    def judge(req, units, wind_down):
      lta = Lta(req, units * ANGLE_UNIT, wind_down)
      panda = d.panda()
      values = {"STEER_REQUEST": int(req), "STEER_REQUEST_2": int(req), "STEER_ANGLE_CMD": units * ANGLE_UNIT, "TORQUE_WIND_DOWN": wind_down}
      addr, dat, bus = d.packer.make_can_msg("STEERING_LTA", 0, values)
      d.t += 20_000_000
      self.safety.set_timer(d.t // 1000)
      ok = bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
      reasons = pandas_reasons(lta, units, panda, d.panda_feel, d.rule.VM, d.rule.limits)
      self.assertEqual(ok, not reasons, (req, units, wind_down, reasons))
      return reasons

    step = int(get_max_angle_delta_vm(19., d.rule.VM, d.rule.limits) * DEG_TO_CAN + 1.)
    self.assertEqual([], judge(True, step, 100))
    self.assertEqual(1, len(judge(True, 3 * step + 2, 100)))  # the jerk limit
    self.assertEqual([], judge(True, 0, 100))                 # the last angle is the wheel's again after a refusal
    self.assertEqual(["idle angle away from the wheel"], judge(False, 5, 0))
    self.assertEqual(["force without a request"], judge(False, 0, 100))
    self.safety.set_controls_allowed(False)
    self.assertEqual([NO_PERMISSION], judge(True, 0, 100))
    self.safety.set_controls_allowed(True)
    self.safety.set_torque_driver(151, 300)
    self.assertEqual([FIRM_FORCE], judge(True, 0, 100))
    self.assertEqual([], judge(True, 0, 0))
    self.safety.set_torque_driver(501, 800)
    self.assertEqual([DRIVER_500], judge(True, 0, 0))
    self.safety.set_torque_driver(0, 0)
    self.safety.set_torque_meas(-1501, 1501)
    self.assertEqual([EPS_CEILING], judge(True, 0, 100))
    self.safety.set_torque_meas(0, 0)
    self.safety.set_angle_meas(-TRACK - 5, -TRACK - 5)
    self.assertEqual(["target further from the wheel than the bound"], judge(True, 0, 100))

  # *** scripted drives ***

  def _scripted(self, feel: bool, lead: int = 0, force: int = PANDA_EPS_MAX) -> Drive:
    d = Drive(self.safety, feel, lead=lead, force=force)
    top = d.eps_max / PANDA_EPS_MAX  # the EPS torques of the script are those at 1500, and in proportion at a higher limit
    for v in (0., 4., 12., 22., 33.):
      d.run(40, lat_active=False, v=v, wheel=0., driver=0, rate=0., eps=0.)
      # engage and track a curve, both ways
      for desired in (8., -8., 30., -30., 0.):
        d.run(400, desired=desired)
      sent_on = [f for f in d.sent[-150:] if f.req]
      self.assertGreater(len(sent_on), 100)
      self.assertEqual(EPS_ACTIVE, d.lta_state)
      # a wheel that does not follow (an EPS out of torque), then one that follows slowly
      d.run(200, follow=0., desired=40.)
      d.run(200, follow=0.05, desired=-40.)
      d.run(300, desired=0.)
      # the motor torque at the ceiling and beyond: wound down, the request stays
      d.run(60, desired=5., eps=d.eps_max + 200.)
      self.assertEqual((True, 0), (d.sent[-1].req, d.sent[-1].wind_down))
      d.run(60, eps=-2400. * top)
      d.run(60, eps=300.)
      # a hand comes on, goes firm, pushes hard, eases off
      for sign in (1, -1):
        for driver in (30, 60, 100, 130, 150, 220, 400, 499, 220, 150, 100, 0):
          d.run(40, driver=sign * driver, desired=3.)
      # a hand that jolts: the driver torque swings through zero, firm on each side, with the target away from the wheel
      # (the panda counts that as a firm hand at once), with the samples next to each other and apart
      for pair in ((160, -160), (-300, 300), (155, -500), (600, -600)):
        for between in (0, 2, 4):
          target = d.wheel + 8.
          d.run(60, follow=0., driver=0, desired=target)
          for driver in (pair[0], *[0] * between, pair[1], 0, 0, 0, 0, 0, 0):
            d.run(2, follow=0., driver=driver, desired=target)
          d.run(80, desired=3.)
      # the same with the EPS torque (a pothole, from next to nothing)
      d.run(40, eps=0., desired=3.)
      for pair in ((2100., -2200.), (-1600., 1600.)):
        for between in (0, 1, 2, 3, 4):
          for eps in (top * pair[0], *[100.] * between, top * pair[1], 100., 100., 100., 100., 100., 100.):
            d.run(2, eps=eps, desired=3.)
          d.run(40, eps=0., desired=3.)
      # a torque sample that lasts one control frame, on the frame between two of our STEERING_LTA frames (the car's
      # sensor frame a control frame early): firm, hard and over the ceiling, with the target away from the wheel
      for driver, eps in ((180, 0.), (-520, 0.), (0, -1900.), (-220, 1700.)):
        target = d.wheel + 5.
        d.run(60 + (d.frame + 1) % 2, follow=0., driver=0, eps=0., desired=target)  # to a frame without a STEERING_LTA
        d.run(1, follow=0., driver=driver, eps=top * eps, sensor_slip=True, desired=target)
        d.run(60, follow=0., driver=0, eps=0., sensor_slip=False, desired=target)
        d.run(60, desired=3.)
      # the driver at 500: a release
      d.run(30, driver=MAX_USER_TORQUE)
      self.assertFalse(d.sent[-1].req)
      d.run(150, driver=0)
      # a fast wheel, by hand and on its own
      for rate, driver in ((90., 200), (-140., -80), (300., 0), (-75., 0)):
        d.run(60, follow=0., rate=rate, driver=driver)
        self.assertFalse(d.sent[-1].req)
        d.run(100, rate=0., driver=0)
      # the wheel taken beyond what the EPS accepts and brought back (parking speed)
      if v < 5.:
        for wheel in (60., 93., 96., 200., 400., 96., 91., 89., 30., -96., -300., -89., 0.):
          d.run(30, follow=0., wheel=wheel, desired=wheel, driver=250)
        d.run(100, driver=0, desired=0.)
      # openpilot off and on, on the move
      for _ in range(5):
        d.run(7, lat_active=False, desired=20.)
        d.run(23, desired=-10.)
      d.run(200, desired=0.)
    # an EPS fault with a hand on the wheel: the fallback rule for the rest of the drive, and the end of a raised limit
    self.assertFalse(d.rule.fallback)
    self.assertEqual(d.eps_max, d.rule.max_meas_torque)
    d.run(60, v=20., driver=180, desired=4.)
    d.run(10, eps_fault=EPS_FAULT)
    self.assertTrue(d.rule.fallback)
    self.assertEqual(PANDA_EPS_MAX, d.rule.max_meas_torque)
    d.run(200, eps_fault=None, driver=0)
    for sign in (1, -1):
      for driver in (60, 149, 150, 300, 150, 100, 60, 0, 0, 0):
        d.run(40, driver=sign * driver, desired=-3., eps=500. if driver >= 150 else 0.)
    d.run(200, driver=0, eps=0.)
    self.assertTrue(d.sent[-1].req)
    return d

  def test_scripted_drive(self):
    for feel in (False, True):
      for lead in (0, 1):
        with self.subTest(torque_feel=feel, lead=lead):
          d = self._scripted(feel, lead)
          self.assertNothingBlocked(d)
          self.assertGreater(len(d.sent), 10000)
          self.assertGreater(sum(f.req for f in d.sent), len(d.sent) // 3)
          self.assertTrue(d.rule.seen_active)

  # HL-FEAT(angle-limit)

  def test_scripted_drive_with_a_raised_limit(self):
    for force, lead in ((1550, 1), (2050, 0), (2250, 1)):
      with self.subTest(force=force, lead=lead):
        d = self._scripted(False, lead, force)
        self.assertEqual(force, d.eps_max)
        self.assertNothingBlocked(d)
        self.assertGreater(sum(f.req for f in d.sent), len(d.sent) // 3)

  def test_both_sides_decode_the_same_limit(self):
    for force in range(1500, 2251, 50):
      d = Drive(self.safety, False, force=force)
      self.assertEqual((force, force), (d.eps_max, d.rule.max_meas_torque))
      self.assertEqual(force, self.safety.safety_b.setup.toyota_lta_max_meas_torque)
      d.run(40, lat_active=False, v=20.)
      # the EPS torque comes up to just under the limit and stays: full force for as long as it likes, nothing refused
      for eps in range(0, force - 100, 60):
        d.run(2, desired=2., eps=float(eps))
      d.run(200, eps=force - 5.)
      self.assertEqual((True, 100), (d.sent[-1].req, d.sent[-1].wind_down))
      # beyond it: wound down before the panda would refuse, for as long as it lasts
      d.run(200, eps=force + 5.)
      self.assertEqual((True, 0), (d.sent[-1].req, d.sent[-1].wind_down))
      self.assertNothingBlocked(d)
    # with the torque-like rule both hold 1500 whatever is stored
    d = Drive(self.safety, True, force=2250)
    self.assertEqual((1500, 1500), (d.eps_max, d.rule.max_meas_torque))

  def test_a_steady_torque_at_the_limit_is_never_refused(self):
    # the last resort is in time: an EPS torque that walks up to the limit and stays beyond it, on either sensor phase, with
    # the panda up to two samples ahead, and with sensor frames that slip
    for lead in (0, 1, 2):
      for phase in (0, 1):
        for slips in ((), (0,), (1,), (2, 3), (4,)):
          with self.subTest(lead=lead, phase=phase, slips=slips):
            d = Drive(self.safety, False, lead=lead)
            d.sensor_phase = phase
            d.run(40, lat_active=False, v=15., wheel=2.)
            for eps in range(0, 1490, 50):
              d.run(2, desired=2., eps=float(eps))
            for i in range(60):
              d.run(1, desired=2., eps=1530., sensor_slip=i in slips)
            d.run(60, desired=2., eps=1530., sensor_slip=False)
            self.assertEqual((True, 0), (d.sent[-1].req, d.sent[-1].wind_down))
            self.assertNothingBlocked(d)

  def test_a_raised_car_side_needs_a_raised_panda(self):
    # the negative control, and the reason for openpilot's old-panda guard: the panda at 1500, the car side at 2000
    from_the_latch = build_interface(False, 2000).CP_SP.safetyParam
    d = Drive(self.safety, False, panda_param_sp=from_the_latch & ~0x1F80, force=2000)
    self.assertEqual((1500, 2000), (d.eps_max, d.rule.max_meas_torque))
    d.run(40, lat_active=False, v=20.)
    for eps in range(0, 1800, 60):
      d.run(2, desired=2., eps=float(eps))
    d.run(60, desired=2.)
    self.assertGreater(len(d.blocked), 5)
    self.assertTrue(all(entry[3]["reasons"] == [EPS_CEILING] or CASCADE in entry[3]["reasons"] for entry in d.blocked), describe(d.blocked))

  # *** random drives ***

  def _random(self, feel: bool, seed: int, frames: int, lead: int = 0, force: int = PANDA_EPS_MAX, wheel: int = 95) -> Drive:
    """Mostly a car that steers (a wheel that follows, a light or no hand), with disturbances that each last a while and
    then end: a hand at any force, a wheel that turns on its own at any rate, a wheel that stops following, the motor
    torque anywhere, speed steps, openpilot off, EPS faults, and jumps no wheel makes. The rate signal is the wheel's
    own motion from one control frame to the next. d.odd_samples counts the torque samples that lasted one control
    frame and came on the frame between two STEERING_LTA frames."""
    rng = random.Random(seed)
    d = Drive(self.safety, feel, lead=lead, force=force, wheel=wheel)
    above = d.eps_max - PANDA_EPS_MAX  # the EPS torques around the limit move up with it
    d.v = rng.choice((3., 12., 25.))
    lat_active, desired, follow, spin, wheel_speed = True, 0., 1., 0., 0.
    ends = {}  # disturbance -> the frame it ends at
    spike = None  # the torques to put back after a one-frame sample

    def start(name, chance, longest):
      if name not in ends and rng.random() < chance:
        ends[name] = i + rng.randint(1, longest)
        return True
      return False

    for i in range(frames):
      if spike is not None:
        d.driver, d.eps = spike
        spike = None
      for name in [n for n, end in ends.items() if end <= i]:
        del ends[name]
        if name == "off":
          lat_active = True
        elif name == "hand":
          d.driver = int(rng.choice((0, 0, 20, -35)))
        elif name == "motor":
          d.eps = 0.
        elif name == "stall":
          follow = 1.
        elif name == "spin":
          spin = 0.
        elif name == "fault":
          d.eps_fault = None
      if start("off", 0.002, 60):
        lat_active = False
      if start("hand", 0.004, 250):
        d.driver = int(rng.choice((45, 60, 90, 99, 100, 120, 149, 150, 151, 200, 350, 499, 500, 700)) * rng.choice((-1, 1)))
      if "hand" in ends and rng.random() < 0.02:
        d.driver = -d.driver  # the hand jolts: the driver torque swings through zero
      if "motor" in ends and rng.random() < 0.05:
        d.eps = -d.eps  # and the EPS torque (a pothole)
      if start("motor", 0.002, 150):
        d.eps = (rng.choice((400., 1000., 1499., 1500., 1501., 2300.)) + above) * rng.choice((-1, 1))
      if start("stall", 0.002, 200):
        follow = rng.choice((0.5, 0.1, 0.02, 0.))
      if start("spin", 0.002, 80):
        spin = rng.choice((20., 60., 74., 75., 76., 120., 400.)) * rng.choice((-1, 1))
      if start("fault", 0.00015, 200):  # rare: a fault with a hand on the wheel latches the fallback rule for the rest
        d.eps_fault = EPS_FAULT
      if rng.random() < 0.003:
        d.v = max(0., min(45., d.v + rng.choice((-12., -3., -0.5, 0.5, 3., 12.))))
      if rng.random() < 0.01:
        if wheel > 95 and rng.random() < 0.3:  # HL-FEAT(wheel-limit): a tight corner at a corner's speed
          desired, d.v = rng.uniform(80., 200.) * rng.choice((-1, 1)), rng.uniform(1., 7.)
        else:
          desired = rng.uniform(-120., 120.) if rng.random() < 0.1 else max(-50., min(50., desired + rng.uniform(-8., 8.)))
      d.sensor_slip = rng.random() < 0.08
      if i % 2 == 1 and rng.random() < 0.006:
        # one torque sample that lasts this control frame only, on the frame without a STEERING_LTA: the car's sensor frame
        # comes a control frame early with it, and the next one has the old value again
        spike = (d.driver, d.eps)
        if rng.random() < 0.5:
          d.driver = int(rng.choice((150, 160, 300, 500, 650)) * rng.choice((-1, 1)))
        else:
          d.eps = (rng.choice((1500., 1700., 2300.)) + above) * rng.choice((-1, 1))
        d.sensor_slip = True
        d.odd_samples += 1
      # the wheel moves at wheel_speed for this control frame, and the rate signal says so
      before = d.wheel
      if rng.random() < 0.0005:
        d.wheel += rng.uniform(-25., 25.)  # a jump no wheel makes
      d.wheel = max(-400., min(400., d.wheel + (spin or wheel_speed) * DT_CTRL))
      d.rate = max(-2000., min(2000., (d.wheel - before) / DT_CTRL))
      lta = d.step(lat_active=lat_active, desired=desired)
      if lta is not None:
        if lta.req and lta.ok:
          wheel_speed = follow * (lta.angle - d.wheel) / A.DT_LTA  # on its way to the command over this frame
        elif abs(d.wheel) > 0.5:
          wheel_speed = -math.copysign(40., d.wheel)  # let go: the wheel centers itself at 40 deg/s
        else:
          wheel_speed = 0.
    return d

  def test_random_drives(self):
    total = on = odd = residuals = 0
    for feel in (False, True):
      for lead in (0, 1):
        for seed in range(6):
          with self.subTest(torque_feel=feel, lead=lead, seed=seed):
            d = self._random(feel, seed, 12000, lead)
            if lead == 0:
              self.assertNothingBlocked(d)
            else:
              residuals += self.one_frame_residuals(d)
            total += len(d.sent)
            on += sum(f.req for f in d.sent)
            odd += d.odd_samples
    # the drives did steer: the test would pass trivially on a car controller that never set the request
    self.assertGreater(on, total // 3)
    # and they did have torque samples that exist on one control frame between two STEERING_LTA frames
    self.assertGreater(odd, 500)
    # the accepted kind of refused frame is rare even here (a torque that flips sign every few frames)
    self.assertLess(residuals, total // 2000)

  def test_random_drives_with_a_raised_limit(self):
    # HL-FEAT(angle-limit)
    total = residuals = 0
    for force in (1550, 2050, 2250):
      for lead in (0, 1):
        for seed in range(2):
          with self.subTest(force=force, lead=lead, seed=seed):
            d = self._random(False, 50 + seed, 12000, lead, force)
            self.assertEqual(force, d.eps_max)
            if lead == 0:
              self.assertNothingBlocked(d)
            else:
              residuals += self.one_frame_residuals(d)
            total += len(d.sent)
    self.assertLess(residuals, total // 2000)

  # HL-FEAT(wheel-limit)

  def test_a_tight_corner_past_95(self):
    for wheel in (95, 105, 135, 165):
      for lead in (0, 1):
        with self.subTest(wheel=wheel, lead=lead):
          d = Drive(self.safety, False, lead=lead, wheel=wheel)
          self.assertEqual(1657 + 175 * (wheel - 95) // 10, d.request_max)
          top = 93. if wheel == 95 else wheel
          d.run(60, lat_active=False, v=5., wheel=0.)
          for sign in (1, -1):
            for ask in (120., 150., 200.):  # into the corner, held there, and out again
              d.run(700, desired=sign * ask)
              self.assertTrue(d.sent[-1].req)
              self.assertAlmostEqual(sign * min(ask, top), d.sent[-1].angle, delta=2 * ANGLE_UNIT)
              d.run(700, desired=0.)
              self.assertAlmostEqual(0., d.wheel, delta=0.2)
          self.assertNothingBlocked(d)
          # the driver takes over past 95 and turns further, then comes back slowly: no request beyond 95 on the way back
          d.run(700, desired=150.)
          d.run(40, desired=150., follow=0., driver=200)
          before = len(d.sent)
          for _ in range(100):
            d.wheel += 1.5
            d.run(1, desired=150., follow=0., driver=300, rate=150.)
          while d.wheel > 80.:
            d.wheel -= 0.5
            d.run(1, desired=150., follow=0., driver=40, rate=-50.)
            if d.wheel > 91.:
              self.assertFalse(d.sent[-1].req and len(d.sent) > before + 4, d.wheel)
          self.assertNothingBlocked(d)
          # a wheel that goes on past the limit by itself ends the request, on frames the panda takes
          d.run(400, desired=0., driver=0, rate=0.)
          d.run(700, desired=200.)
          self.assertTrue(d.sent[-1].req)
          d.run(60, wheel=top + 3., follow=0.)
          self.assertFalse(d.sent[-1].req)
          self.assertNothingBlocked(d)

  def test_random_drives_with_a_raised_wheel_limit(self):
    past = total = residuals = 0
    for wheel, force in ((105, 1500), (135, 2000), (165, 2250)):
      for lead in (0, 1):
        for seed in range(2):
          with self.subTest(wheel=wheel, lead=lead, seed=seed):
            d = self._random(False, 80 + seed, 12000, lead, force, wheel)
            if lead == 0:
              self.assertNothingBlocked(d)
            else:
              residuals += self.one_frame_residuals(d)
            total += len(d.sent)
            past += sum(f.req and abs(f.angle) > 95.1 for f in d.sent)
    self.assertGreater(past, total // 100)
    self.assertLess(residuals, total // 2000)

  def test_a_raised_wheel_limit_needs_the_pandas(self):
    # the negative control: the car side at 135, the panda at 94.9461
    from_the_latch = build_interface(False, wheel=135).CP_SP.safetyParam
    d = Drive(self.safety, False, panda_param_sp=from_the_latch & ~0x1840, wheel=135)
    d.run(60, lat_active=False, v=5.)
    d.run(500, desired=120.)
    self.assertGreater(len(d.blocked), 3)
    self.assertEqual(["request beyond what the EPS accepts"], d.blocked[0][3]["reasons"])

  def test_sent_requests_are_inside_the_pandas_bounds(self):
    # the mode's own bounds on a set request, checked on every frame the car controller sent in a random drive, from
    # what the panda held when it judged the frame and independently of the panda's verdict: the angle within what the
    # EPS accepts, within 8 deg of the panda's recent wheel angles (4 deg while it counts the driver as firm), and no
    # request while it counts the driver at 500. And the drive did go near those bounds
    for lead in (0, 1):
      with self.subTest(lead=lead):
        d = self._random(True, 99, 12000, lead)
        self.one_frame_residuals(d)
        requests = firm_requests = far = 0
        for lta, panda in zip(d.sent, d.seen, strict=True):
          self.assertTrue(math.isfinite(lta.angle))
          self.assertLessEqual(abs(lta.angle), A.STEER_ANGLE_MAX + ANGLE_UNIT)
          if not lta.req:
            continue
          requests += 1
          units = round(lta.angle / ANGLE_UNIT)
          self.assertLessEqual(abs(units), MAX_ANGLE)
          firm = over(panda.driver_min, panda.driver_max, PANDA_DRIVER_FIRM)
          bound = TRACK_FIRM if firm else TRACK
          self.assertTrue(panda.wheel_min - bound <= units <= panda.wheel_max + bound, (lta, panda))
          self.assertFalse(over(panda.driver_min, panda.driver_max, PANDA_DRIVER_MAX), (lta, panda))
          firm_requests += firm
          far += not (panda.wheel_min - 87 <= units <= panda.wheel_max + 87)  # more than 5 deg from the wheel
        self.assertGreater(requests, 2000)
        self.assertGreater(firm_requests, 50)
        self.assertGreater(far, 20)

  # *** torques that swing, and the refused frames that are accepted ***

  def _torque_swing(self, feel, lead, eps=None, driver=None, phase=0, target_off=0., quiet_eps=100.) -> Drive:
    """Steady steering at 15 m/s, then this run of EPS torque or driver torque samples, one per sensor frame, and quiet
    again. target_off: openpilot wants this much more than a wheel that does not follow. phase: the control frame
    parity the car's sensor frame comes on (1: on the frame between two STEERING_LTA frames)."""
    d = Drive(self.safety, feel, lead=lead)
    d.sensor_phase = phase
    follow = 0. if target_off else 1.
    desired = 2. + target_off
    d.run(40, lat_active=False, v=15., wheel=2., driver=0, rate=0., eps=0.)
    d.run(300, follow=follow, desired=desired, eps=quiet_eps)
    self.assertNothingBlocked(d)
    self.assertAlmostEqual(min(target_off, A.TRACK_ERROR_MAX), d.sent[-1].angle - d.wheel, delta=0.1)
    for sample in eps if eps is not None else driver:
      d.run(2, follow=follow, desired=desired, **(dict(eps=sample) if eps is not None else dict(driver=sample)))
    d.run(100, follow=follow, desired=desired, eps=quiet_eps, driver=0)
    self.assertEqual((True, 100, True), (d.sent[-1].req, d.sent[-1].wind_down, d.sent[-1].ok))  # steering, full force
    return d

  def test_swings_up_to_a_sample_ahead_cost_nothing(self):
    # the worst a pothole or a jolting hand does to the panda's windows: one sample beyond the limit on each side, with
    # none to six small samples in between (at five the first has left the panda's window). With the panda in the same
    # instant and with it one sample ahead, on either sensor phase, near the target and far from it: no frame refused
    for feel in (False, True):
      for lead in (0, 1):
        for phase in (0, 1):
          for between in range(7):
            with self.subTest(torque_feel=feel, lead=lead, phase=phase, between=between):
              d = self._torque_swing(feel, lead, eps=(2120., *[100.] * between, -2232.), phase=phase)
              self.assertNothingBlocked(d)
              d = self._torque_swing(feel, lead, eps=(-1500., *[0.] * between, 1500.), phase=phase)
              self.assertNothingBlocked(d)
              for target_off in (0., 20.):
                for size in (200, 600):
                  d = self._torque_swing(feel, lead, driver=(size, *[0] * between, -size), phase=phase, target_off=target_off)
                  self.assertNothingBlocked(d)

  def test_swing_across_missing_sensor_frames(self):
    # the panda's window is six SAMPLES: when sensor frames are missing it spans more of our frames. A driver torque
    # swing whose two halves are eight frames apart, with three sensor frames missing in between, is still whole in the
    # panda's window, and with the panda a sample ahead the car side has only the first half when the second arrives.
    # What covers that frame is the hold of the first half: HOLD_FRAMES, the panda's six plus two. Under comma's rule a
    # hold one frame shorter sends full force under a hand the panda counts as firm
    for feel in (False, True):
      for lead in (0, 1):
        for phase in (0, 1):
          for missing in ((), (2,), (2, 4), (2, 4, 6)):
            with self.subTest(torque_feel=feel, lead=lead, phase=phase, missing=missing):
              d = Drive(self.safety, feel, lead=lead)
              d.sensor_phase = phase
              d.run(40, lat_active=False, v=15., wheel=2., driver=0, rate=0., eps=0.)
              d.run(300, desired=2.)
              hand = [200] + [0] * (4 + len(missing)) + [-200] + [0] * 14  # the first half is the oldest of the panda's six
              for period, driver in enumerate(hand):
                for _ in range(2):
                  # a missing sensor frame: the control frame it would come on goes without one
                  d.run(1, desired=2., driver=driver, sensor_slip=period in missing and d.frame % 2 == phase)
              d.run(60, desired=2., driver=0, sensor_slip=False)
              self.assertNothingBlocked(d)
              self.assertEqual((True, 100, True), (d.sent[-1].req, d.sent[-1].wind_down, d.sent[-1].ok))

  def test_accepted_residual_two_samples_ahead(self):
    # the panda TWO samples ahead (the car side 40 ms behind): a swing on two samples next to each other is whole in the
    # panda's window before the car side has seen its first half. One frame is refused: full force over the EPS ceiling;
    # under comma's rule full force under a hand the panda counts as firm; far from the target the firm tracking bound;
    # the request itself at 500. The frame after is accepted, and with a sample or more in between nothing is refused
    for feel in (False, True):
      for phase in (0, 1):
        with self.subTest(torque_feel=feel, phase=phase):
          d = self._torque_swing(feel, 2, eps=(2120., -2232.), phase=phase)
          self.assertEqual(1, self.one_frame_residuals(d, (EPS_CEILING,)), describe(d.blocked))
          d = self._torque_swing(feel, 2, driver=(200, -200), phase=phase)
          self.assertEqual(0 if feel else 1, self.one_frame_residuals(d, (FIRM_FORCE,)), describe(d.blocked))
          d = self._torque_swing(feel, 2, driver=(200, -200), phase=phase, target_off=20.)
          self.assertEqual(1, self.one_frame_residuals(d, (FIRM_TRACK, FIRM_FORCE)), describe(d.blocked))
          d = self._torque_swing(feel, 2, driver=(-600, 600), phase=phase)
          self.assertEqual(1, self.one_frame_residuals(d, (DRIVER_500, FIRM_FORCE)), describe(d.blocked))
          for between in (1, 2, 3, 4):
            self.assertNothingBlocked(self._torque_swing(feel, 2, eps=(2120., *[100.] * between, -2232.), phase=phase))
            self.assertNothingBlocked(self._torque_swing(feel, 2, driver=(200, *[0] * between, -200), phase=phase, target_off=20.))

  def test_accepted_residual_one_sample_ahead(self):
    # the panda ONE sample ahead and a torque that was up already: from beyond the ceiling to beyond it on the other side in one
    # step, with up to four samples that are not past zero in between. One frame with full force is refused, the next one
    # accepted. With more in between the first extreme has left the panda's window, and with the panda in the same instant
    # nothing is refused at all
    for feel in (False, True):
      for phase in (0, 1):
        for between in range(8):
          with self.subTest(torque_feel=feel, phase=phase, between=between):
            eps = (1600., *[1300.] * between, -2232.)
            d = self._torque_swing(feel, 1, eps=eps, phase=phase, quiet_eps=1300.)
            self.assertEqual(1 if between <= 4 else 0, self.one_frame_residuals(d), describe(d.blocked))
            self.assertNothingBlocked(self._torque_swing(feel, 0, eps=eps, phase=phase, quiet_eps=1300.))

  def test_one_sample_ahead_swings_past_zero_cost_nothing(self):
    # every swing that shows a sample past zero before its far extreme, on either sensor phase, with the panda one sample
    # ahead: a ramp and a sine through zero, the far side at once
    shapes = [(1600., *[1300.] * between, -100., -2232.) for between in range(5)]
    shapes += [(2120., 1400., 700., -700., -1400., -2100.), (1600., 1100., 300., -600., -1300., -1700.), (2120., -800., -800., -800., -800., -2232.),
               (2120., 1300., 0., -1300., -2100.)]
    for feel in (False, True):
      for phase in (0, 1):
        for eps in shapes:
          with self.subTest(torque_feel=feel, phase=phase, eps=eps):
            self.assertNothingBlocked(self._torque_swing(feel, 1, eps=eps, phase=phase, quiet_eps=900.))

  def test_a_refused_frame_with_the_target_ahead_does_not_run_on(self):
    # what the accepted frames cost: one of them, at speed, with the target well ahead of a wheel that lags, and the next frame
    # goes through (the panda refuses the force there and not the angle, so it keeps the last angle)
    for v in (12., 20., 31.):
      d = Drive(self.safety, False, lead=1)
      d.run(40, lat_active=False, v=v, eps=1000.)
      d.run(200, follow=0., desired=5., eps=1000.)
      for eps in (1600., 1300., -2232., 900., 900., 900., 900., 900., 900.):
        d.run(2, follow=0., desired=5., eps=eps)
      d.run(100, follow=0., desired=5., eps=1000.)
      self.assertEqual(1, self.one_frame_residuals(d), describe(d.blocked))
      self.assertEqual((True, 100, True), (d.sent[-1].req, d.sent[-1].wind_down, d.sent[-1].ok))

  def test_one_sample_ahead_swings_cost_one_frame_at_most(self):
    # and the shapes that do not drop first, on either sensor phase: ONE refused frame per swing at most, of the accepted
    # kind, the next frame accepted
    shapes = ((1600., 1300., 1300., 1300., -2232.), (1600., 1300., 1300., 1300., 1300., -2232.),
              (1500., 1450., 1400., 1350., 1300., -1500.), (1600., 1600., 1600., 1400., 1400., 1400., 1400., -1600.),
              (1600., 1300., 1600., 1300., 1300., 1300., 1300., -1600.), (1600., 1300., 1300., 1300., 1300., -1600., -1300., -1300., -1300., -1300., 1600.))
    refused = 0
    for feel in (False, True):
      for phase in (0, 1):
        for eps in shapes:
          with self.subTest(torque_feel=feel, phase=phase, eps=eps):
            d = self._torque_swing(feel, 1, eps=eps, phase=phase, quiet_eps=1300.)
            refused += self.one_frame_residuals(d)
            self.assertLessEqual(len(d.blocked), sum(1 for a, b in zip(eps, eps[1:], strict=False) if a * b < 0), describe(d.blocked))
    self.assertGreater(refused, 0)

  def _without_the_car_controllers_observe(self, d: Drive):
    """The rules as they were before observe(): the two torques sampled on the STEERING_LTA frames only. update() still
    records its own frame's (twice, as it does for a caller that never calls observe)."""
    observe, update = d.rule.observe, d.rule.update
    inside = []

    def only_from_update(driver_torque, eps_torque):
      if inside:
        observe(driver_torque, eps_torque)

    def marked_update(*args):
      inside.append(True)
      try:
        return update(*args)
      finally:
        inside.pop()

    d.rule.observe, d.rule.update = only_from_update, marked_update

  def test_one_control_frame_sample_between_two_lta_frames(self):
    # a torque sample that the car side is shown on one control frame only, the frame between two STEERING_LTA frames (the
    # next sensor frame comes a control frame later). The panda has it in its window for six samples like any other. The
    # car controller shows the rules every control frame (observe), so they know it; the negative control leaves that
    # out: the rules then never see that sample, and the same drive has refused frames.
    #  - an EPS torque swing whose first half is such a sample (and the torque stays near the ceiling after the second)
    #  - a driver torque swing whose first half is such a sample, with the target 5 deg from the wheel. With the panda in
    #    the same instant the hold of the half the rules do see covers the panda's window: nothing refused either way
    for feel in (False, True):
      for lead in (0, 1):
        for case in ("eps", "driver"):
          refused = {}
          for cut_observe in (False, True):
            d = Drive(self.safety, feel, lead=lead)
            if cut_observe:
              self._without_the_car_controllers_observe(d)
            first = dict(eps=1900.) if case == "eps" else dict(driver=200)
            second = dict(eps=-1900.) if case == "eps" else dict(driver=-200)
            quiet = dict(eps=-1300.) if case == "eps" else dict(driver=0)
            desired = 0. if case == "eps" else 5.
            d.run(40, lat_active=False, v=20., wheel=0., driver=0, rate=0., eps=0.)
            for _ in range(2):
              d.run(201, follow=0., desired=desired, **quiet)
              self.assertEqual(1, d.frame % 2)  # the next control frame carries no STEERING_LTA
              # the sample comes a control frame early, the next one on time: shown to the car side on one control frame
              # with the panda in the same instant
              d.run(1, follow=0., desired=desired, sensor_slip=True, **first)
              d.run(2, follow=0., desired=desired, sensor_slip=False, **second)
              d.run(98, follow=0., desired=desired, **quiet)
              # the sample comes on time, the next a control frame early: the same with the panda a sample ahead
              d.run(1, follow=0., desired=desired, **first)
              d.run(1, follow=0., desired=desired, sensor_slip=True, **quiet)
              d.run(4, follow=0., desired=desired, sensor_slip=False)
              d.run(2, follow=0., desired=desired, **second)
              d.run(98, follow=0., desired=desired, **quiet)
            refused[cut_observe] = len(d.blocked)
            if not cut_observe:
              self.assertNothingBlocked(d)
          with self.subTest(torque_feel=feel, lead=lead, case=case):
            if case == "driver" and lead == 0:
              self.assertEqual(0, refused[True])
            else:
              self.assertGreater(refused[True], 0)

  # *** losing step with the panda and finding it again ***

  def _engage_after_permission(self, feel, lead, v, wheel_rate, gap, side) -> Drive:
    """Not engaged, the driver turning the wheel. The panda allows steering; openpilot starts `gap` control frames later
    and wants an angle `side` deg from the wheel. The wheel keeps turning for 0.1 s more, then follows."""
    d = Drive(self.safety, feel, lead=lead)
    d.run(40, lat_active=False, v=v, wheel=0., driver=0, rate=0., eps=0.)
    self.safety.set_controls_allowed(False)
    d.rate = wheel_rate
    for _ in range(20):
      d.wheel += wheel_rate * DT_CTRL
      d.step(lat_active=False)
    self.safety.set_controls_allowed(True)
    for _ in range(gap):
      d.wheel += wheel_rate * DT_CTRL
      d.step(lat_active=False)
    for _ in range(10):
      d.wheel += wheel_rate * DT_CTRL
      d.step(lat_active=True, desired=d.wheel + side)
    target = d.wheel + side
    d.run(150, rate=0., desired=target)
    return d

  def test_engaging_right_after_the_pandas_permission(self):
    # the review's finding 1, scenario B: the panda allows steering less than a STEERING_LTA frame before openpilot starts,
    # with the wheel turning at 10 deg/s and the panda ahead. Before, the first request stepped from an angle the panda
    # had already replaced by a newer wheel angle, and at 20 and 30 m/s all 75 request frames of the next 1.5 s were
    # refused. Now the idle frames at the start put the panda's last angle where the car side's is: none refused
    for feel in (False, True):
      for lead in (0, 1):
        for v in (20., 30.):
          for wheel_rate in (10., -10.):
            for gap in (0, 1, 2):
              for side in (3., -3.):
                with self.subTest(torque_feel=feel, lead=lead, v=v, wheel_rate=wheel_rate, gap=gap, side=side):
                  d = self._engage_after_permission(feel, lead, v, wheel_rate, gap, side)
                  self.assertNothingBlocked(d)
                  self.assertEqual(EPS_ACTIVE, d.lta_state)
                  self.assertTrue(d.sent[-1].req)
                  self.assertGreater(sum(f.req for f in d.sent[-85:]), 70)

  def _permission_drop(self, feel, lead, watchdog=True, gone=6) -> tuple[Drive, int, int]:
    """Steering in a curve at 30 m/s, the wheel a degree or more behind the target. The panda's permission is gone for
    `gone` control frames and comes back. Returns the drive and the control frames the permission left and returned at."""
    d = Drive(self.safety, feel, lead=lead, watchdog=watchdog)
    d.run(40, lat_active=False, v=30., wheel=0., driver=0, rate=0., eps=0.)
    d.run(300, desired=3.)
    d.run(100, follow=0.03, desired=9.)  # openpilot turns in, the wheel lags
    self.assertNothingBlocked(d)
    self.assertEqual(EPS_ACTIVE, d.lta_state)
    self.assertGreater(d.sent[-1].angle - d.wheel, 1.)
    left = d.frame
    self.safety.set_controls_allowed(False)
    d.run(gone, follow=0.03, desired=9.)
    self.safety.set_controls_allowed(True)
    back = d.frame
    d.run(400, follow=0.03, desired=9.)
    return d, left, back

  def test_pandas_permission_drops_and_returns(self):
    # the review's finding 1, scenario A. While the permission is gone the request frames are refused, as they must be,
    # and the panda's last angle becomes the wheel's. The car side goes on from the angle it last sent, a degree or more
    # away, where the angle may move 0.34 deg per frame: every frame after is refused too. The EPS, hearing nothing,
    # reports standby, and the watchdog drops the request: within 0.4 s of the permission's return no frame is refused
    # any more, the two are in step, and steering is back at full force
    for feel in (False, True):
      for lead in (0, 1):
        for gone in (2, 6, 20):
          with self.subTest(torque_feel=feel, lead=lead, gone=gone):
            d, left, back = self._permission_drop(feel, lead, gone=gone)
            during = [b for b in d.blocked if left <= b[0] < back]
            after = d.refused_after(back)
            self.assertGreater(len(during), 0)
            self.assertTrue(all(NO_PERMISSION in b[3]["reasons"] for b in during), describe(during))
            # after: only the cascade (the step from an angle the panda no longer has), and it ends
            if gone <= 6:  # (gone for longer, the watchdog has let go before the permission is back)
              self.assertGreater(len(after), 0)
            self.assertTrue(all(b[3]["reasons"] == [CASCADE] for b in after),
                            describe(after))
            self.assertTrue(all(b[0] - back <= 40 for b in after), describe(after[-3:]))  # 0.4 s
            self.assertNothingBlocked(d, back + 41)
            tail = d.sent[-100:]
            self.assertTrue(all(f.req and f.ok and f.wind_down == 100 for f in tail))
            self.assertEqual(EPS_ACTIVE, d.lta_state)
            self.assertFalse(d.rule.fallback)

  def test_without_the_watchdog_a_dropped_permission_is_refused_for_good(self):
    # the negative control: the same drive with EPS_STATUS.LTA_STATE kept from the rules. The request stays set, the
    # panda refuses every frame, the EPS hears nothing for the rest of the drive (on the car: until it faults)
    for feel in (False, True):
      for lead in (0, 1):
        with self.subTest(torque_feel=feel, lead=lead):
          d, _, back = self._permission_drop(feel, lead, watchdog=False)
          tail = d.sent[-150:]
          self.assertTrue(all(f.req and not f.ok for f in tail))
          self.assertEqual(EPS_STANDBY, d.lta_state)
          self.assertGreater(len(d.refused_after(back)), 190)

  def _engage_before_permission(self, feel, lead, early, steered_before: bool) -> tuple[Drive, int]:
    """openpilot starts steering `early` control frames BEFORE the panda allows it (the two disagree for a moment), at
    30 m/s, wanting 3 deg more than a wheel that follows slowly. steered_before: the EPS has reported active earlier in
    this drive. Returns the drive and the control frame the permission came at."""
    d = Drive(self.safety, feel, lead=lead)
    d.run(40, lat_active=False, v=30., wheel=0., driver=0, rate=0., eps=0.)
    if steered_before:
      d.run(200, desired=1.)
      self.assertTrue(d.rule.seen_active)
      d.run(40, lat_active=False)
    self.assertNothingBlocked(d)
    self.safety.set_controls_allowed(False)
    d.run(10, lat_active=False)
    d.run(early, follow=0.2, desired=d.wheel + 3.)
    self.safety.set_controls_allowed(True)
    back = d.frame
    d.run(600, follow=0.2, desired=d.wheel + 3.)
    return d, back

  def test_engaging_before_the_pandas_permission(self):
    # openpilot ahead of the panda. Up to the idle frames' worth (four control frames) the idle frames cover it: nothing
    # is refused once the permission is there. Beyond that the first request frames are refused for the missing
    # permission, the panda's last angle is the wheel's, and every frame after is refused too, until the watchdog lets
    # go after 0.5 s of standby, on the first engagement of a drive as on any later one. Then steering is back, the
    # watchdog has seen this EPS active and stays armed. That holds for a disagreement of up to 2 s (openpilot's own
    # check of the panda's permission ends one after 1 s when only steering is engaged, after 2 s when all is)
    for feel in (False, True):
      for lead in (0, 1):
        for early in (1, 2, 3, 4):
          with self.subTest(torque_feel=feel, lead=lead, early=early):
            d, back = self._engage_before_permission(feel, lead, early, steered_before=False)
            self.assertNothingBlocked(d, back)
            self.assertEqual(EPS_ACTIVE, d.lta_state)
        for steered_before in (True, False):
          for early in (6, 10, 30, 90, 150, 200):
            with self.subTest(torque_feel=feel, lead=lead, steered_before=steered_before, early=early):
              d, back = self._engage_before_permission(feel, lead, early, steered_before)
              after = d.refused_after(back)
              self.assertTrue(all(b[3]["reasons"] == [CASCADE] for b in after), describe(after))
              self.assertTrue(all(b[0] - back <= 50 for b in after), describe(after[-3:]))
              self.assertTrue(all(f.req and f.ok and f.wind_down == 100 for f in d.sent[-200:]))
              self.assertEqual((True, False, 0), (d.rule.seen_active, d.rule.watchdog_off, d.rule.fruitless))

  @unittest.expectedFailure
  def test_a_long_disagreement_at_the_first_engagement_leaves_the_watchdog_armed(self):
    # RULE PROBLEM in this rig, accepted by the lead on the strength of a guard that this rig does not model: the
    # watchdog stands down for the drive after three releases in one stretch of openpilot steering that never saw the EPS
    # active, so that an EPS which reports something else in angle mode is not cut off for ever. Three starts refused by
    # the PANDA look the same to it (the idle frames of each release are accepted, the request frames after them are
    # not). If openpilot goes on steering for 2.5 s or more without the panda's permission before this EPS has ever been
    # active in the drive, the watchdog is off when the permission comes: at 2.5 s steering happens to resume (the
    # permission came during a release) with no watchdog for the rest of the drive; at 3.1 s every frame is refused for
    # good (300 of 300 in 6 s). On the car openpilot's own check of the panda's permission ends such a stretch first
    # (sunnypilot mads.py LATERAL_MISMATCH_MAX_COUNT: after 1 s when only steering is engaged; selfdrived
    # mismatch_counter: after 2 s when all is), and the count starts again with the next stretch
    # (test_refused_starts_do_not_add_up_over_engagements). Here nothing ends the stretch, so this fails
    for feel in (False, True):
      for early in (250, 310):
        with self.subTest(torque_feel=feel, early=early):
          d, back = self._engage_before_permission(feel, 1, early, steered_before=False)
          self.assertFalse(d.rule.watchdog_off)
          self.assertTrue(all(f.req and f.ok for f in d.sent[-200:]), describe(d.refused_after(back)[-2:]))

  def test_refused_starts_do_not_add_up_over_engagements(self):
    # three attempts of 1 s each in which the panda does not allow steering and every request frame is refused (openpilot's
    # own check of the panda's permission ends such an attempt; here the test does), then a normal start: the watchdog
    # has let go once per attempt, has not stood down, and with the permission there the EPS is seen active and steers
    for feel in (False, True):
      for lead in (0, 1):
        with self.subTest(torque_feel=feel, lead=lead):
          d = Drive(self.safety, feel, lead=lead)
          d.run(40, lat_active=False, v=30., wheel=0., driver=0, rate=0., eps=0.)
          for attempt in range(3):
            self.safety.set_controls_allowed(False)
            first = len(d.sent)
            d.run(100, follow=0.2, desired=3.)
            requests = [f for f in d.sent[first:] if f.req]
            self.assertGreater(len(requests), 20)
            self.assertFalse(any(f.ok for f in requests))
            self.assertEqual((1, False, False), (d.rule.fruitless, d.rule.watchdog_off, d.rule.seen_active), attempt)
            d.run(30, lat_active=False)
            self.assertEqual(0, d.rule.fruitless)
          self.safety.set_controls_allowed(True)
          d.run(10, lat_active=False)
          mark = d.frame
          d.run(300, desired=3.)
          self.assertNothingBlocked(d, mark)
          self.assertEqual((True, False, 0), (d.rule.seen_active, d.rule.watchdog_off, d.rule.fruitless))
          self.assertTrue(all(f.req and f.ok and f.wind_down == 100 for f in d.sent[-100:]))
          self.assertAlmostEqual(3., d.wheel, delta=0.1)

  def test_an_eps_that_never_reports_active_costs_three_releases(self):
    # what the first drive shows if this EPS stays at LTA_STATE 1 under a request (the rig's EPS is told to report standby
    # whatever it hears): the request is set for 0.5 s and off for 0.5 s three times, in the first 3 s of the first
    # steering of the drive, then the watchdog stands down and the request stays set. No frame is refused at any point
    for feel in (False, True):
      for lead in (0, 1):
        with self.subTest(torque_feel=feel, lead=lead):
          d = Drive(self.safety, feel, lead=lead)
          d.eps_fault = EPS_STANDBY
          d.run(40, lat_active=False, v=20., wheel=0., driver=0, rate=0., eps=0.)
          first = len(d.sent)
          d.run(1200, desired=3.)
          self.assertNothingBlocked(d)
          request = [f.req for f in d.sent[first + A.ENGAGE_IDLE_FRAMES:]]
          releases = [i for i in range(1, len(request)) if request[i - 1] and not request[i]]
          self.assertEqual(A.WATCHDOG_TRIES, len(releases))
          self.assertEqual(A.WATCHDOG_TRIES * A.RELEASE_FRAMES, sum(not on for on in request))
          self.assertLess(releases[-1], A.WATCHDOG_TRIES * (A.WATCHDOG_START_FRAMES + A.RELEASE_FRAMES + 2 * lead + 2))
          self.assertTrue(all(request[-300:]))
          self.assertTrue(d.rule.watchdog_off)
          self.assertAlmostEqual(3., d.wheel, delta=0.1)  # and it steers

  def _permission_drop_with_a_hand(self, feel, lead, hand) -> tuple[Drive, int]:
    """_permission_drop, with the driver's hand on the wheel from the moment the permission is back (hand: the driver
    torque per control frame, cycled)."""
    d = Drive(self.safety, feel, lead=lead)
    d.run(40, lat_active=False, v=30., wheel=0., driver=0, rate=0., eps=0.)
    d.run(300, desired=3.)
    d.run(100, follow=0.03, desired=9.)
    self.assertNothingBlocked(d)
    self.safety.set_controls_allowed(False)
    d.run(6, follow=0.03, desired=9.)
    self.safety.set_controls_allowed(True)
    back = d.frame
    for i in range(600):
      d.run(1, follow=0.03, desired=9., driver=hand[i % len(hand)])
    return d, back

  def test_permission_drop_with_a_hand_on_the_wheel(self):
    # the same loss of step with a hand on the wheel when the permission is back. A hand under firm under either rule,
    # and any hand under 500 under the torque-like rule: the watchdog ends it as with no hand, within 0.2 s. A firm hand
    # under comma's rule (160, 300, hovering 140/160, one sample at 151 in every ten): the force is wound down, the
    # target is the wheel's own angle, and the two are in step again without the watchdog, within 0.1 s. (Before the
    # wound-down target was the wheel's angle that last case was never ended: frames with the force wound down are not
    # judged by the watchdog, and all 300 request frames of the next 6 s were refused.)
    light = [(False, (120,)), (False, (-149,)), (True, (120,)), (True, (160,)), (True, (-300,)), (True, (140, 140, 160, 160))]
    firm = [(False, (160,)), (False, (-300,)), (False, (140, 140, 160, 160)), (False, (151, 151) + (149,) * 18)]
    for (feel, hand), within in [(case, 20) for case in light] + [(case, 10) for case in firm]:
      for lead in (0, 1):
        with self.subTest(torque_feel=feel, lead=lead, hand=hand[:4]):
          d, back = self._permission_drop_with_a_hand(feel, lead, hand)
          after = d.refused_after(back)
          self.assertGreater(len(after), 0)
          self.assertTrue(all(b[3]["reasons"] == [CASCADE] for b in after), describe(after))
          self.assertTrue(all(b[0] - back <= within for b in after), describe(after[-3:]))
          self.assertTrue(all(f.req and f.ok for f in d.sent[-250:]))
          self.assertEqual(EPS_ACTIVE, d.lta_state)
          self.assertFalse(d.rule.fallback or d.rule.watchdog_off)

  # *** negative controls for the mode ***

  def test_old_panda_refuses_this_mode(self):
    # the car controller in this mode against a panda that only knows comma's LTA rules (the first boot after a deploy can
    # run the old panda firmware): frames are refused, which is why openpilot does not latch the mode on an old panda
    d = Drive(self.safety, True, panda_param_sp=0)
    self.assertFalse(self.safety.safety_a.setup.toyota_sp_angle_steering)
    d.run(40, lat_active=False, v=20.)
    d.run(300, desired=20.)
    self.assertGreater(len(d.blocked), 0)

  def test_torque_like_rule_needs_the_pandas_bit(self):
    # the torque-like rule keeps the EPS torque under a firm hand: a panda with comma's rule refuses those frames
    d = Drive(self.safety, True, panda_param_sp=int(ToyotaSafetyFlagsSP.ANGLE_STEERING))
    self.assertFalse(self.safety.safety_a.setup.toyota_sp_angle_torque_feel)
    d.run(40, lat_active=False, v=20.)
    d.run(100, desired=2.)
    self.assertEqual([], d.blocked)
    d.run(100, driver=200)
    self.assertGreater(len(d.blocked), 0)
    self.assertTrue(all(addr == STEERING_LTA and dat[5] == 100 for _, addr, dat, _ in d.blocked))
    self.assertTrue(all(ctx["reasons"] == [FIRM_FORCE] for _, _, _, ctx in d.blocked))


if __name__ == "__main__":
  unittest.main()
