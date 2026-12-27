"""
HL-FEAT(angle-steer): the torque-steered Highlander steered by angle instead (ToyotaAngleSteering, default off).

With the switch latched at car start (opendbc/sunnypilot/car/interfaces.py) the comma sends the EPS a wheel angle on
STEERING_LTA (0x191), the message the car's own camera centers the lane with, and no torque on STEERING_LKA (0x2E4).
The EPS then runs its own position loop toward that angle. This module is every rule about what that angle may be and
whether the request bit is set. It has no CAN in it: the car controller shows it the driver torque and the EPS torque on
every control frame (observe, 100 Hz), feeds it carState values on every STEERING_LTA frame (update, 50 Hz) and sends what
update returns.

The panda (opendbc/safety/modes/toyota.h) enforces the outer bounds named below. The rules here stay inside them with a
margin and judge the driver torque and the EPS torque the way the panda does (see firm_hand), so that the panda has no
reason to refuse a frame: a refused frame is one the EPS never gets. tests/test_toyota_angle_steer_lockstep.py runs the
car controller against the panda's code, also with the panda a sample ahead. What is left is named there and under
"what the panda may still refuse" below.

The request is off, and the angle sent is the measured wheel angle, whenever
  - openpilot is not steering, or the driver pushes 500 or more (and for 0.3 s after),
  - openpilot has only just started steering (two frames: see ENGAGE_IDLE_FRAMES),
  - the wheel is outside what the EPS accepts (beyond 94.9 deg, until it is back inside 90; HL-FEAT(wheel-limit): a running
    request may go on beyond that up to a raised wheel limit, see "The wheel limit"),
  - the wheel turns fast (75 deg/s or more on consecutive frames), for 0.5 s: the EPS faults when it is asked to steer
    while the wheel turns faster than 100 deg/s, and openpilot's own commands never move faster than 50,
  - the angle cannot meet the tracking bound and the vehicle-model limits together, for 0.5 s,
  - the EPS reports standby although the request has been set for a while (the watchdog), for 0.5 s,
  - the fallback hand rule has let go (below).

While the request is on, the target is openpilot's angle plus the spring shift, kept inside the tracking window around
the measured wheel angle and moved under the vehicle-model limits (lateral acceleration, jerk, 50 deg/s), and never
beyond 93 deg, a little inside what the EPS accepts so that a wheel that reaches the target is still inside.

The wheel limit (HL-FEAT(wheel-limit), wheel_limit.py). 95 unless the ToyotaAngleSteeringWheel setting raised it for the drive.
Raised, a request that is running may ask for angles up to it. Every other rule stays, the lateral acceleration limit among them,
which alone keeps such angles to low speeds. Three things keep the untested range to what the setting asks for:
  - a request still begins only where it does at 95: never with the wheel beyond 94.9, and after one that ended beyond it, or a
    wheel that was turned beyond it, not until the wheel is back inside 90,
  - with the request off the angle sent is never beyond 94.9: a wheel turned by hand sends what it always did,
  - the raise ends for the drive (95 again, and the request with it) when, with or shortly after a request beyond 94.9, the EPS
    faults, the EPS quits to standby, or the pre-collision system reports a fault, which is what comma saw.

The spring (both hand rules): driver torque beyond a deadzone shifts the target the way the hand pushes, in proportion,
scaled with speed so a given hand force means about the same sideways pull at any speed. The EPS follows the target, so
to the hand the wheel is a spring toward openpilot's line, as it is with torque steering today.

The tracking window: the target is kept within TRACK_ERROR_MAX of the wheel, and within TRACK_ERROR_FIRM under a firm
hand (tapered in between). A target far from the wheel is what makes an EPS in angle mode pull hard against the driver,
snap back on release, and fault. How hard the EPS pulls toward a target inside the window is the EPS's own doing; what
bounds that is the measured-torque ceiling.

The ceiling (HL-FEAT(angle-limit)). The only way to make this EPS give less force at once is TORQUE_WIND_DOWN 0, and it
costs far more than it asks for: on the first angle drive (2026-12-26) every wind-down at the ceiling, 60 to 160 ms long,
made the EPS shed force for another 460 to 580 ms after full force was asked for again, from about 1550 to 420-660. In a
long curve that left 1110 of the 1500 on average, and at 69 mph the car drifted to the lane line. So the ceiling is not
where the force is cut, it is where it is not allowed to go:
  - force_lead_max: the EPS's force grows with how far the target is ahead of the wheel (on that drive: not at all within
    0.3 deg, by about 250 units/s at 1 deg, by 750-900 at 6 deg). From 400 under the ceiling the target may lead the wheel
    by less and less, in the direction of the force only, down to where the force neither grows nor falls. The force levels
    off about a tenth under the ceiling and stays there for as long as the curve needs it.
  - eps_over: the wind-down is the last resort, for a force that stays beyond the ceiling and for one that a pothole or a hand
    throws there from next to nothing, or swings through zero. One or two samples beyond it, which is what two of that drive's
    four touches were and what a bump in a held curve makes, wind nothing down: the panda counts six in a row.
The ceiling is comma's 1500 unless the ToyotaAngleSteeringForce setting raised it (angle_limit.py). An EPS that faults while
steering, or that goes to standby from a force above 1500, ends the raise for the drive.

The hand rules, under a firm hand (DRIVER_FIRM):
  - torque-like (ToyotaAngleSteeringTorqueFeel on): nothing else changes. The EPS keeps its force and keeps carrying
    the curve under the hand, as torque steering does. The panda allows force there only inside its firm tracking bound.
  - comma's rule (off): the EPS force is wound down (TORQUE_WIND_DOWN 0) for as long as the hand is firm.
  - fallback, latched for the rest of the drive by an EPS fault that follows a hand on the wheel (and not a fast wheel),
    under either rule: wind down, then drop the request, and bring it back after the hand has been off for a second. If
    this EPS cannot stand a hand on the wheel in angle mode, this is the rule that still works.

Staying in step with the panda. After a frame it refuses, and while it does not allow steering, the panda takes the
wheel's angle as the last angle sent (opendbc/safety/lateral.h). This module goes on from the angle it last tried to
send, so at speed, where an angle may move only a little per frame, one refused frame with the target away from the
wheel means every next frame is refused too. Two things keep that from lasting:
  - ENGAGE_IDLE_FRAMES: openpilot starts steering a moment after the panda allows it. The first frames after that go
    out with the request off and the wheel's angle, which the panda then accepts as the last angle sent.
  - the watchdog: the EPS reports LTA active while it steers by our request and standby when it gets none. Standby
    under a full-force request for WATCHDOG_FRAMES (WATCHDOG_START_FRAMES at the start of a request) means the
    frames are not arriving: request off (the wheel's angle, which the panda accepts) for 0.5 s, then a new start from
    the wheel. If three such starts in a row, within one stretch of openpilot steering, never bring this EPS to active,
    it reports something else in angle mode than expected: the watchdog stands down for the drive rather than cut the
    steering off again and again.
  - a hand rule that winds the force down sends the wheel's own angle as the target (reached at the allowed rate): with
    no force it changes nothing for the EPS, the force comes back from where the wheel is, and an angle at the wheel is
    one the panda accepts whatever it holds as the last angle, so the two fall back into step by themselves.

What the panda may still refuse, one frame each time, without putting the two out of step:
  - a torque that swings beyond its limit on both sides within two sensor samples when the panda has BOTH before we
    have either (the car side 40 ms or more behind the panda),
  - an EPS torque that was already up, touches the ceiling and swings beyond it on the other side with no sample past zero in
    between, with the panda a sample ahead (nothing has shown the swing yet). 40 h of logs hold two. Winding down at every
    touch that came or went fast would cover it, and costs a half-second drop at every bump in a loaded curve (74 in the same
    logs; review of r114, finding 1).
This car's logs (24.7 h of steering) hold seven EPS-torque swings beyond the ceiling, six with the two extremes on
neighbouring samples and one with one sample between, and no such driver-torque swing.

Units: driver torque is carState.steeringTorque (STEER_TORQUE_DRIVER, 100 = steeringPressed), EPS torque is
carState.steeringTorqueEps (scaled, the unit of comma's 1500 ceiling), angles are in the EPS's frame (torque sensor
angle, carState.steeringAngleDeg + steeringAngleOffsetDeg), positive to the left like driver torque.
"""
import math
from collections import deque
from dataclasses import dataclass
from typing import NamedTuple

import numpy as np

from opendbc.car import DT_CTRL, structs
from opendbc.car.carlog import carlog
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.lateral import AngleSteeringLimitsVM, get_max_angle_delta_vm, get_max_angle_vm
from opendbc.car.toyota.values import CAR, ToyotaFlags, ToyotaSafetyFlags
from opendbc.car.vehicle_model import VehicleModel
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP

LTA_STEP = 2                 # STEERING_LTA goes out every second control frame
DT_LTA = DT_CTRL * LTA_STEP  # 20 ms

STEER_ANGLE_MAX = 94.9461    # deg, the EPS ignores commands above this and the PCS faults (toyota/values.py)
# the most a set request asks for: inside the wheel window below with room for the wheel to reach it and overshoot
TARGET_ANGLE_MAX = 93.0      # deg
# 50 deg/s: well under the fast-wheel release below, so a wheel that follows openpilot's own command never trips it, and half
# the EPS's 100 deg/s fault threshold
MAX_ANGLE_RATE = 1.0         # deg per STEERING_LTA frame
# the lateral acceleration limit is judged at the speed of this frame, and the panda judges it at the lowest of its recent
# speed samples less 1 m/s. A frame is given up as "cannot comply" only beyond the limit at this speed less this much, so
# that one speed sample a little higher than the last does not cost the steering
SPEED_TOLERANCE = 0.75       # m/s

# the measured EPS torque ceiling: comma's value for angle cars and the panda's TOYOTA_LTA_MAX_MEAS_TORQUE. Its own name
# here because the torque path's STEER_MAX is the same number for a different thing. HL-FEAT(angle-limit): the default of
# the ceiling; a drive may be latched to a higher one (angle_limit.py)
LTA_MAX_MEAS_TORQUE = 1500

# HL-FEAT(angle-limit): how far the target may lead the wheel as the force nears the ceiling (module text, "The ceiling").
# The force is judged where it will be in SOFT_LOOKAHEAD if it keeps rising as it does now: the EPS answers a target about
# 0.1 s later and builds up to 2200 units/s. The points were chosen against an EPS built from the first angle drive
# (tests/test_toyota_angle_steer_loop.py): a steeper curve hunts, one that starts later runs into the ceiling
SOFT_LOOKAHEAD = 0.15                  # s
SOFT_UNDER = (400., 250., 60., -40.)   # the expected force, units under the ceiling
SOFT_LEAD = (6., 2., 0.6, 0.)          # deg, the lead allowed there: TRACK_ERROR_MAX first, about 0.6 holds the force
SOFT_FORCE_OBS = 6           # observations (60 ms, three sensor samples) averaged for the force
SOFT_RISE_OBS = 10           # observations (100 ms) between the two averages the rise is taken from

# the wheel must be inside what the EPS accepts
WINDOW_OUT = 94.9            # deg, request off beyond this
WINDOW_IN = 90.0             # deg, and back on inside this

# fast wheel and cannot-comply release. Replayed on this car's logs (~/sunnypilot-angle/fit/fast_wheel_replay.md): the
# request would have been off at least 0.2 s before each of the 28 logged fast-wheel EPS faults, with no release of a
# free wheel above 25 mph. carState.steeringRateDeg comes in steps of 8.33 deg/s and 75 is one of them: keep the ">=".
# (The replay's own pick was 90 deg/s for 3 frames, quieter with a hand on the wheel at 25-45 mph. 75 stays for the first
# drives: whether this EPS faults at a lower wheel rate in angle mode than in torque mode is not known.)
FAST_WHEEL_RATE = 75.0       # deg/s
FAST_WHEEL_FRAMES = 2        # consecutive STEERING_LTA frames (40 ms)
RELEASE_FRAMES = int(0.5 / DT_LTA)

# staying in step with the panda (module text)
ENGAGE_IDLE_FRAMES = 2       # frames with the request off after openpilot starts steering
EPS_LTA_ACTIVE = 5           # EPS_STATUS.LTA_STATE: steering by the STEERING_LTA request
EPS_LTA_STANDBY = 1          # no request
WATCHDOG_FRAMES = 10         # full-force request and the EPS in standby this long (200 ms): the frames are not arriving
WATCHDOG_START_FRAMES = 25   # the same at the start of a request, before the EPS has been active in it (500 ms)
WATCHDOG_TRIES = 3           # watchdog releases in a row without ever seeing this EPS active: it stands down for the drive

# tracking window: where the target is kept, and how far outside it a frame may still go out. The target heads into the
# window at the allowed rate. The panda refuses beyond 8 deg, and beyond 4 deg while it counts the driver as firm; the
# hard bounds here are inside both
TRACK_ERROR_MAX = 6.0        # deg
TRACK_ERROR_FIRM = 3.0       # deg under a firm hand
TRACK_HARD_MAX = 7.0         # deg
TRACK_HARD_FIRM = 3.5        # deg while the panda may count the driver as firm
# the window is tapered by the largest driver torque of the last second, so it narrows at once and widens again only
# after the hand has been lighter for that long: a hand that hovers between pressed and firm neither moves the target
# back and forth nor finds it outside the firm bound each time it touches firm
TAPER_FRAMES = int(1.0 / DT_LTA)

# the panda judges the driver torque and the EPS torque on its last 6 samples of STEER_TORQUE_SENSOR (50 Hz): "over the
# limit" is both its smallest and its largest sample beyond +-limit (toyota.h toyota_torque_over_limit). That is true for
# a torque that stays beyond the limit on one side, and ALSO for one sample beyond it on each side (a torque that swings
# through zero: a hand that jolts, a pothole), however small the samples in between. The car sends its samples on its
# own clock and the panda sees each before we do, so its window can hold a sample we have not seen and keep one we have
# dropped. The rules here therefore act on the FIRST sample beyond a limit and keep acting for longer than the panda's
# window can last. And they look at the two torques on EVERY control frame, not only on the frames a STEERING_LTA goes
# out: a sample that lasts one sensor frame can fall between two of those, and the panda has it all the same.
PANDA_SAMPLES = 6
HOLD_FRAMES = PANDA_SAMPLES + 2        # a driver sample beyond a limit counts for this many STEERING_LTA frames (160 ms)
SWING_FRAMES = int(0.3 / DT_LTA)       # and a swing for this long, which outlasts the panda's window with samples missing
EPS_OVER_OBS = 6                       # observations in a row at the ceiling (60 ms) that wind the torque down (see eps_over)
EPS_QUIET = 0.2                        # of the ceiling: a torque whose mean was under this before it touched the ceiling was thrown there
OBSERVATIONS = LTA_STEP                # observe() calls per STEERING_LTA frame: the windows below are kept in observations

# driver torque
DRIVER_DEADZONE = 80         # below this the spring does nothing (fitted, see the spring)
DRIVER_PRESSED = 100         # toyota STEER_THRESHOLD: a hand is on the wheel
DRIVER_FIRM = 150            # comma's MAX_LTA_DRIVER_TORQUE_ALLOWANCE and the panda's TOYOTA_LTA_MAX_DRIVER_TORQUE
DRIVER_MAX = 500             # the car controller's MAX_USER_TORQUE and the panda's TOYOTA_SP_LTA_MAX_USER_TORQUE: no request

# the spring. Deadzone and lateral acceleration per unit of driver torque are fitted on this car's own torque-steering
# logs (24.7 h, steady hand pushes; ~/sunnypilot-angle/fit/spring_fit.md): with torque steering a hand moves the car off
# openpilot's line by about 0.0025 m/s2 per unit beyond 80, the same at every speed (0.0020-0.0031 over the builds), so the
# same hand force moves it about as far here. The angle per unit is capped so the loop through the driver's hand stays
# well damped at low speed, where a lateral acceleration is a large angle (tests/test_toyota_angle_steer_loop.py): below
# about 30 mph the spring is firmer than torque steering is today
SPRING_LAT_ACCEL_PER_UNIT = 0.0025  # m/s2 per unit beyond the deadzone
SPRING_MAX_LAT_ACCEL = 1.0          # m/s2
SPRING_MAX_DEG_PER_UNIT = 0.04      # deg per unit
SPRING_RATE = 15.0                  # deg/s, how fast the shift may change
SPRING_FILTER_RC = 0.1              # s, on the driver torque

# HL-FEAT(angle-limit): why a raised ceiling ended (carStateSP.angleLimitEnded)
RAISE_NOT_ENDED = 0
RAISE_ENDED_FAULT = 1       # an EPS fault while steering
RAISE_ENDED_STANDBY = 2     # the EPS went to standby from a force above comma's ceiling, with the request set
RAISE_ENDED_CONTROLSD = 3   # controlsd says so
RAISE_ENDED_PCS = 4         # HL-FEAT(wheel-limit): the pre-collision system reported a fault (carStateSP.angleWheelEnded only)
FORCE_RECENT_FRAMES = int(1.0 / DT_LTA)   # a standby this soon after a force above comma's ceiling is the raise's
# HL-FEAT(wheel-limit): what goes wrong this soon after a request beyond 94.9 deg is the raised wheel limit's. The pre-collision
# system's state comes once a second, and how long it takes to give up is not known
WHEEL_RECENT_FRAMES = int(5.0 / DT_LTA)
WHEEL_OVERSHOOT = 2.0                     # deg the wheel may be beyond a raised limit before the request goes off
WHEEL_QUIT_FRAMES = 2                     # standby frames in a row that make a release beyond 94.9 deg the EPS's own quit (see update)

# fallback rule
HAND_RECENT_FRAMES = int(1.0 / DT_LTA)    # a fault this soon after a pressed hand latches the fallback
LETGO_EPS_TORQUE = 100                    # request off once the wound-down EPS torque is under this
LETGO_WIND_FRAMES = int(1.0 / DT_LTA)     # or after this long
LETGO_RETURN_TORQUE = 80                  # and back on after the hand has been under this
LETGO_RETURN_FRAMES = int(1.0 / DT_LTA)   # for this long


def angle_steer_supported(CP) -> bool:
  """The one car the switch acts on: the Highlander TSS2 that steers by torque today, with the camera and DSU layout the
  messages were measured on (not a DSU-less car), no SecOC, no alt brake. Reads only CarParams fields, so it serves the
  car start (dataclass) and openpilot's capnp CarParams alike. Read BEFORE the latch changes steerControlType."""
  if CP.carFingerprint != CAR.TOYOTA_HIGHLANDER_TSS2 or CP.steerControlType != structs.CarParams.SteerControlType.torque:
    return False
  if not CP.flags & ToyotaFlags.TSS2 or CP.flags & (ToyotaFlags.SECOC | ToyotaFlags.UNSUPPORTED_DSU):
    return False
  safety_param = CP.safetyConfigs[0].safetyParam if len(CP.safetyConfigs) else 0
  return not safety_param & (ToyotaSafetyFlags.LTA | ToyotaSafetyFlags.ALT_BRAKE)


def angle_steer_car(CP) -> bool:
  """True for the CarParams of a drive the switch latched to angle steering, read from CarParams alone (dataclass or
  capnp) for the callers that have no CarParamsSP. The Highlander TSS2 has no ANGLE_CONTROL platform flag, so on it the
  panda's LTA bit can only come from the switch."""
  if CP.carFingerprint != CAR.TOYOTA_HIGHLANDER_TSS2 or CP.flags & (ToyotaFlags.ANGLE_CONTROL | ToyotaFlags.SECOC | ToyotaFlags.UNSUPPORTED_DSU):
    return False
  safety_param = CP.safetyConfigs[0].safetyParam if len(CP.safetyConfigs) else 0
  return bool(safety_param & ToyotaSafetyFlags.LTA) and not safety_param & ToyotaSafetyFlags.ALT_BRAKE


def angle_steer_latched(CP_SP) -> bool:
  """True when this drive was latched to angle steering by the switch (dataclass or capnp CarParamsSP). CarParamsSP.flags
  is shared by every brand: only ask this about a Toyota."""
  return bool(CP_SP.flags & ToyotaFlagsSP.ANGLE_STEERING)


def torque_feel_latched(CP_SP) -> bool:
  """True when this drive runs the torque-like hand rule (only ever together with angle_steer_latched)."""
  return angle_steer_latched(CP_SP) and bool(CP_SP.flags & ToyotaFlagsSP.ANGLE_STEERING_TORQUE_FEEL)


@dataclass
class _Limits:
  """What get_max_angle_vm and get_max_angle_delta_vm read: the vehicle-model limits at the STEERING_LTA rate."""
  ANGLE_LIMITS: AngleSteeringLimitsVM
  STEER_STEP: int = LTA_STEP


ANGLE_LIMITS_VM = AngleSteeringLimitsVM(STEER_ANGLE_MAX, MAX_ANGLE_RATE=MAX_ANGLE_RATE)


def swings_over(samples, limit: float) -> bool:
  """One sample beyond +limit and one beyond -limit among these samples."""
  return len(samples) > 0 and min(samples) < -limit and max(samples) > limit


def recent_over(samples, limit: float, frames: int) -> bool:
  """One of the observations of the last `frames` STEERING_LTA frames is beyond +-limit."""
  return any(abs(x) > limit for x in list(samples)[-frames * OBSERVATIONS:])


def firm_hand(driver_samples) -> bool:
  """Whether the panda may count the driver as firm now (its narrower tracking bound, and under comma's rule its
  wind-down): a sample at DRIVER_FIRM or more in our last HOLD_FRAMES, or a swing beyond it in our last SWING_FRAMES."""
  return recent_over(driver_samples, DRIVER_FIRM - 0.5, HOLD_FRAMES) or swings_over(driver_samples, DRIVER_FIRM - 0.5)


def hard_hand(driver_samples) -> bool:
  """A driver sample at DRIVER_MAX or more in our last SWING_FRAMES: no request (the EPS faults for good when it is asked
  to steer against that for a second, and it is where the panda itself ends the request in this mode)."""
  return recent_over(driver_samples, DRIVER_MAX - 0.5, SWING_FRAMES)


def eps_over(eps_samples, ceiling: float = LTA_MAX_MEAS_TORQUE) -> bool:
  """Whether the EPS torque must be wound down (HL-FEAT(angle-limit): the last resort, see "The ceiling" above):
    - the torque has been at the ceiling, on one side, for the last EPS_OVER_OBS observations in a row. The panda refuses at
      six sensor samples in a row, which span 100 ms, so 60 ms of them here leave it 40 ms to be ahead of us. The first
      sample under the ceiling ends it: the panda's window holds that sample for five more,
    - a torque that was thrown there (a pothole, a wheel torn round by hand): beyond the ceiling in our last HOLD_FRAMES, and
      either next to nothing on that side before (its mean over the HOLD_FRAMES before that sample under EPS_QUIET of the
      ceiling) or past zero at any time since. The sample beyond the ceiling on the other side may be next, the panda has it
      before we do, and its window still holds the first. Where the force was next to nothing no curve needed it, so this
      costs nothing; a bump in a loaded curve moves the torque by hundreds of units both ways, and its mean stays,
    - a swing beyond the ceiling on both sides in our last SWING_FRAMES."""
  limit = ceiling - 0.5
  if not eps_samples or (max(eps_samples) <= limit and min(eps_samples) >= -limit):  # nothing at the ceiling: the usual case
    return False
  samples = list(eps_samples)
  last = samples[-EPS_OVER_OBS:]
  if len(last) == EPS_OVER_OBS and (min(last) > limit or max(last) < -limit):
    return True
  if swings_over(samples, limit):
    return True
  for i in range(max(len(samples) - HOLD_FRAMES * OBSERVATIONS, 0), len(samples)):
    if abs(samples[i]) > limit:
      side = math.copysign(1., samples[i])
      before = samples[max(i - HOLD_FRAMES * OBSERVATIONS, 0):i]
      if (before and sum(before) * side < EPS_QUIET * ceiling * len(before)) or any(x * side < 0. for x in samples[i + 1:]):
        return True
  return False


def force_lead_max(eps_samples, ceiling: float = LTA_MAX_MEAS_TORQUE) -> tuple[float, float]:
  """HL-FEAT(angle-limit): how far the target may be ahead of the wheel to the right and to the left (deg, both positive),
  from the EPS force and its rise (module text, "The ceiling"). TRACK_ERROR_MAX on both sides while the force is well under
  the ceiling; the side the force pushes to shrinks as it comes near, the other side never does."""
  samples = list(eps_samples)
  if not samples:
    return TRACK_ERROR_MAX, TRACK_ERROR_MAX
  now = samples[-SOFT_FORCE_OBS:]
  force = sum(now) / len(now)
  side = math.copysign(1., force)
  rise = 0.
  if len(samples) >= SOFT_FORCE_OBS + SOFT_RISE_OBS:
    before = samples[-SOFT_FORCE_OBS - SOFT_RISE_OBS:-SOFT_RISE_OBS]
    rise = max((force - sum(before) / len(before)) * side, 0.) / (SOFT_RISE_OBS * DT_CTRL)
  expected = abs(force) + rise * SOFT_LOOKAHEAD
  lead = float(np.interp(expected, [ceiling - under for under in SOFT_UNDER], SOFT_LEAD))
  return (TRACK_ERROR_MAX, lead) if side > 0 else (lead, TRACK_ERROR_MAX)


def track_error_max(driver_torque: float) -> float:
  """Half-width of the tracking window, deg: TRACK_ERROR_MAX up to a pressed hand, TRACK_ERROR_FIRM from a firm one."""
  return float(np.interp(abs(driver_torque), [DRIVER_PRESSED, DRIVER_FIRM], [TRACK_ERROR_MAX, TRACK_ERROR_FIRM]))


def spring_shift_target(driver_torque: float, v_ego: float, VM: VehicleModel) -> float:
  """Where the spring wants the shift, deg, for this (filtered) driver torque and speed. Zero inside the deadzone, then
  proportional: a lateral acceleration per unit, turned into a wheel angle at this speed, with the angle per unit capped."""
  excess = abs(driver_torque) - DRIVER_DEADZONE
  if excess <= 0.:
    return 0.
  lat_accel = min(excess * SPRING_LAT_ACCEL_PER_UNIT, SPRING_MAX_LAT_ACCEL)
  v = max(v_ego, 1.)
  angle = math.degrees(VM.get_steer_from_curvature(lat_accel / v ** 2, v, 0.))
  return math.copysign(min(angle, excess * SPRING_MAX_DEG_PER_UNIT), driver_torque)


class AngleSteerOut(NamedTuple):
  angle: float     # STEER_ANGLE_CMD, deg, EPS frame
  request: bool    # STEER_REQUEST and STEER_REQUEST_2
  wind_down: int   # TORQUE_WIND_DOWN, 0 or 100


class AngleSteer:
  """One instance per drive, in the car controller. update() once per STEERING_LTA frame."""

  def __init__(self, CP, torque_feel: bool, max_meas_torque: int = LTA_MAX_MEAS_TORQUE, wheel_limit: float = STEER_ANGLE_MAX):
    self.VM = VehicleModel(CP)
    self.limits = _Limits(ANGLE_LIMITS_VM)
    self.torque_feel = torque_feel
    self.max_meas_torque = max_meas_torque  # HL-FEAT(angle-limit): the ceiling, latched at car start (angle_limit.py)
    self.raise_ended = RAISE_NOT_ENDED
    self.raised_force_frames = 0  # frames left in which a standby counts as coming from a force above comma's ceiling
    self.quit_frames = 0          # frames in a row with the EPS in standby after it was steering in this run of the request
    # HL-FEAT(wheel-limit): how far a running request may go: the most it asks for, the most a frame may carry, and the wheel
    # angle that ends it. Latched at car start (wheel_limit.py)
    self.wheel_raised = wheel_limit > STEER_ANGLE_MAX + 0.1
    self.target_max = wheel_limit if self.wheel_raised else TARGET_ANGLE_MAX
    self.angle_max = wheel_limit if self.wheel_raised else STEER_ANGLE_MAX
    self.window_out = wheel_limit + WHEEL_OVERSHOOT if self.wheel_raised else WINDOW_OUT
    self.wheel_raise_ended = RAISE_NOT_ENDED
    self.wheel_recent_frames = 0  # frames left in which a fault counts as coming from a request beyond 94.9 deg
    self.wheel_fault_prev = self.pcs_fault_prev = False

    self.last_angle = 0.
    self.request = False
    self.lat_frames = 0        # frames since openpilot started steering
    self.outside = False       # wheel beyond what the EPS accepts
    self.fast_frames = 0
    self.fast_recent_frames = 0  # frames left in which an EPS fault counts as a fast wheel's
    self.release_frames = 0    # fast wheel, cannot comply, watchdog: frames left with the request off
    self.driver_samples: deque[float] = deque(maxlen=SWING_FRAMES * OBSERVATIONS)  # see observe
    self.eps_samples: deque[float] = deque(maxlen=SWING_FRAMES * OBSERVATIONS)
    self.observed = 0          # observe() calls since the last update()
    self.numbers_ok = True     # every value seen since the last update() was a number
    self.driver_recent: deque[float] = deque(maxlen=TAPER_FRAMES)  # |driver torque| per frame, for the window's taper
    self.driver_filter = FirstOrderFilter(0., SPRING_FILTER_RC, DT_LTA)
    self.shift = 0.
    # the watchdog
    self.standby_frames = 0    # full-force frames in a row with the EPS in standby
    self.seen_active = False   # this EPS reported LTA active under a request in this drive
    self.was_active = False    # in this run of the request
    self.full_force = False    # the last frame asked for full force (TORQUE_WIND_DOWN 100)
    self.fruitless = 0         # watchdog releases in a row, in this stretch of openpilot steering, with the EPS never active
    self.watchdog_off = False  # the watchdog has stood down for the drive
    # the fallback
    self.fallback = False      # the let-go rule, latched for the drive
    self.fault_prev = False
    self.hand_frames = 0       # frames left in which a fault counts as "with a hand on the wheel"
    self.steered_frames = 0    # and as "while steering": the EPS also reports fault states while it starts up
    self.letgo = False         # fallback: request dropped for the hand
    self.letgo_wind_frames = 0
    self.letgo_calm_frames = 0

  def end_raise(self, why: int) -> None:
    """HL-FEAT(angle-limit): comma's ceiling for the rest of the drive. The panda keeps the higher one it was started with,
    which allows everything the lower one does."""
    if self.max_meas_torque > LTA_MAX_MEAS_TORQUE:
      carlog.error(f"angle steer: force limit {self.max_meas_torque} back to {LTA_MAX_MEAS_TORQUE} for the rest of the drive, reason {why}")
      self.max_meas_torque = LTA_MAX_MEAS_TORQUE
      self.raise_ended = why

  def end_wheel_raise(self, why: int) -> None:
    """HL-FEAT(wheel-limit): 95 deg for the rest of the drive. A request with the wheel beyond that ends with it: update()
    judges the window right after."""
    if self.wheel_raised:
      carlog.error(f"angle steer: wheel limit {self.angle_max:.0f} back to 95 for the rest of the drive, reason {why}, last angle {self.last_angle:.1f}")
      self.wheel_raised = False
      self.target_max, self.angle_max, self.window_out = TARGET_ANGLE_MAX, STEER_ANGLE_MAX, WINDOW_OUT
      self.wheel_raise_ended = why

  def _update_wheel_raise(self, measured_angle: float, steer_fault: bool, pcs_fault: bool) -> None:
    """HL-FEAT(wheel-limit): ends a raised wheel limit on a fault that begins with, or within WHEEL_RECENT_FRAMES of, a request
    beyond 94.9 deg. The quiet quit is _update_watchdog's."""
    if self.wheel_raised and self.request and max(abs(self.last_angle), abs(measured_angle)) > STEER_ANGLE_MAX:
      self.wheel_recent_frames = WHEEL_RECENT_FRAMES
    else:
      self.wheel_recent_frames = max(self.wheel_recent_frames - 1, 0)
    if self.wheel_recent_frames > 0:
      if steer_fault and not self.wheel_fault_prev:
        self.end_wheel_raise(RAISE_ENDED_FAULT)
      elif pcs_fault and not self.pcs_fault_prev:
        self.end_wheel_raise(RAISE_ENDED_PCS)
    self.wheel_fault_prev, self.pcs_fault_prev = steer_fault, pcs_fault

  def _update_fallback(self, pressed: bool, steer_fault: bool) -> None:
    """Latches the fallback on an EPS fault that begins within a second of both a set request and a pressed hand, unless
    the wheel was fast just before: that fault is the fast wheel's, whatever the hand rule. HL-FEAT(angle-limit): any EPS
    fault that begins within a second of a set request ends a raised force limit, whatever its cause."""
    self.hand_frames = HAND_RECENT_FRAMES if pressed else max(self.hand_frames - 1, 0)
    self.steered_frames = HAND_RECENT_FRAMES if self.request else max(self.steered_frames - 1, 0)
    if steer_fault and not self.fault_prev and self.steered_frames > 0:
      self.end_raise(RAISE_ENDED_FAULT)
    if (steer_fault and not self.fault_prev and self.hand_frames > 0 and self.steered_frames > 0 and
        self.fast_recent_frames == 0 and not self.fallback):
      self.fallback = True
      carlog.error("angle steer: EPS fault with a hand on the wheel, the let-go hand rule for the rest of the drive")
    self.fault_prev = steer_fault

  def _update_letgo(self, driver: float, eps_torque: float) -> bool:
    """Fallback rule. Returns whether the EPS force is wound down this frame; self.letgo is the dropped request."""
    if self.letgo:
      self.letgo_calm_frames = self.letgo_calm_frames + 1 if driver < LETGO_RETURN_TORQUE else 0
      if self.letgo_calm_frames < LETGO_RETURN_FRAMES:
        return True
      self.letgo = False
      self.letgo_wind_frames = 0
    if driver >= DRIVER_FIRM:
      self.letgo_wind_frames += 1
      if abs(eps_torque) < LETGO_EPS_TORQUE or self.letgo_wind_frames >= LETGO_WIND_FRAMES:
        self.letgo = True
        self.letgo_calm_frames = 0
      return True
    self.letgo_wind_frames = 0
    return False

  def _update_watchdog(self, eps_state: int | None) -> None:
    """Called with the EPS state that answers the frames sent so far (self.request and self.full_force are the last
    frame's). Standby is counted over full-force frames in a row: what this EPS reports while its force is wound down, and
    for a moment after, is not known, so a wound-down frame clears the count (a hand rule that winds down resyncs by
    itself, see the module text, and a torque that saws at the ceiling never collects a count across its wind-downs).
    How long standby is waited for: WATCHDOG_START_FRAMES until the EPS has been active in this run of the request (a
    fixed time, whatever earlier starts took: starts may differ), WATCHDOG_FRAMES after."""
    if not self.request or eps_state is None or self.watchdog_off:
      self.standby_frames = self.quit_frames = 0
      self.was_active = False
      return
    # HL-FEAT(angle-limit): an EPS that was steering and gives up from a force above comma's ceiling, without a fault, would do it
    # again and again, half a second without steering each time: the raise ends. Counted whether or not the force is wound down
    # (a hand that goes firm at that moment winds it down). In the first drives' 62 minutes it never read standby after active
    self.quit_frames = self.quit_frames + 1 if self.was_active and eps_state == EPS_LTA_STANDBY else 0
    if self.quit_frames >= WATCHDOG_FRAMES and self.wheel_recent_frames > 0:
      self.end_wheel_raise(RAISE_ENDED_STANDBY)  # HL-FEAT(wheel-limit): the same question for a request beyond 94.9 deg
    if self.quit_frames >= WATCHDOG_FRAMES and self.raised_force_frames > 0:
      self.end_raise(RAISE_ENDED_STANDBY)
    if not self.full_force:
      self.standby_frames = 0
      return
    if eps_state == EPS_LTA_ACTIVE:
      self.seen_active = self.was_active = True
      self.standby_frames = 0
      self.fruitless = 0
    elif eps_state == EPS_LTA_STANDBY:
      self.standby_frames += 1
    else:
      self.standby_frames = 0  # a fault state: the fault's own business
    if self.standby_frames >= (WATCHDOG_FRAMES if self.was_active else WATCHDOG_START_FRAMES):
      self.release_frames = RELEASE_FRAMES
      self.standby_frames = 0
      if not self.seen_active:
        self.fruitless += 1
        if self.fruitless >= WATCHDOG_TRIES:
          self.watchdog_off = True
          carlog.error("angle steer: this EPS never reports LTA active under a request, the watchdog stands down for the drive")
          return
      carlog.error("angle steer: the EPS is in standby under a set request, a new start from the wheel's angle")

  def observe(self, driver_torque: float, eps_torque: float) -> None:
    """The driver torque and the EPS torque of this control frame, for the windows the panda's rules are mirrored on. The
    car controller calls it on every control frame that is not a STEERING_LTA frame; update() calls it for its own frame.
    So the windows hold OBSERVATIONS samples per STEERING_LTA frame, every sensor sample among them."""
    if not (math.isfinite(driver_torque) and math.isfinite(eps_torque)):
      self.numbers_ok = False
      driver_torque = driver_torque if math.isfinite(driver_torque) else 0.
      eps_torque = eps_torque if math.isfinite(eps_torque) else 0.
    self.driver_samples.append(driver_torque)
    self.eps_samples.append(eps_torque)
    self.observed += 1

  def update(self, lat_active: bool, desired_angle: float, measured_angle: float, steer_rate: float, v_ego_raw: float,
             driver_torque: float, eps_torque: float, steer_fault: bool, eps_state: int | None = None,
             pcs_fault: bool = False, permanent_fault: bool = False) -> AngleSteerOut:
    """lat_active: openpilot steers and the driver pushes less than 500. desired_angle: openpilot's angle in the EPS
    frame. steer_fault: carState.steerFaultTemporary. eps_state: EPS_STATUS.LTA_STATE (None: no watchdog). pcs_fault: the
    pre-collision system reports a fault (PCS_HUD.PCS_INDICATOR 2). permanent_fault: carState.steerFaultPermanent."""
    # this frame's two torques, and once more for each control frame the car controller did not show us (a caller that
    # only ever calls update, like a test, still gets windows of the right length)
    for _ in range(max(OBSERVATIONS - self.observed, 1)):
      self.observe(driver_torque, eps_torque)
    self.observed = 0
    # a value that is not a number: no request for a while, and nothing of it is kept
    numbers_ok = self.numbers_ok and all(math.isfinite(x) for x in (desired_angle, measured_angle, steer_rate, v_ego_raw, driver_torque, eps_torque))
    self.numbers_ok = True
    if not numbers_ok:
      measured_angle = measured_angle if math.isfinite(measured_angle) else self.last_angle
      desired_angle = measured_angle
      steer_rate = steer_rate if math.isfinite(steer_rate) else 0.
      v_ego_raw = v_ego_raw if math.isfinite(v_ego_raw) else 0.
      driver_torque = driver_torque if math.isfinite(driver_torque) else 0.
      eps_torque = eps_torque if math.isfinite(eps_torque) else 0.

    driver = abs(driver_torque)

    self.release_frames = max(self.release_frames - 1, 0)
    self.raised_force_frames = max(self.raised_force_frames - 1, 0)
    if self.request and recent_over(self.eps_samples, LTA_MAX_MEAS_TORQUE, 1):
      self.raised_force_frames = FORCE_RECENT_FRAMES
    self._update_wheel_raise(measured_angle, steer_fault or permanent_fault, pcs_fault)  # HL-FEAT(wheel-limit)
    self._update_watchdog(eps_state)
    if not numbers_ok:
      self.release_frames = RELEASE_FRAMES

    # the wheel inside what the EPS accepts. HL-FEAT(wheel-limit): beyond 94.9 deg only a request that is already running
    if abs(measured_angle) > (self.window_out if self.request else WINDOW_OUT):
      self.outside = True
    elif abs(measured_angle) < WINDOW_IN:
      self.outside = False

    # fast wheel: the request stays off until RELEASE_FRAMES after the last fast frame
    self.fast_recent_frames = max(self.fast_recent_frames - 1, 0)
    self.fast_frames = self.fast_frames + 1 if abs(steer_rate) >= FAST_WHEEL_RATE else 0
    if self.fast_frames >= FAST_WHEEL_FRAMES:
      self.release_frames = RELEASE_FRAMES
      self.fast_recent_frames = RELEASE_FRAMES

    self._update_fallback(driver >= DRIVER_PRESSED, steer_fault)

    # the hand rule under a firm hand
    firm = firm_hand(self.driver_samples)
    if self.fallback:
      wound_down = self._update_letgo(driver, eps_torque)
    else:
      self.letgo = False
      wound_down = False
    if firm and not self.torque_feel:
      wound_down = True  # comma's rule, which the panda holds to as well without the torque-like bit

    # openpilot steering for more than the first frames after it started
    self.lat_frames = min(self.lat_frames + 1, ENGAGE_IDLE_FRAMES + 1) if lat_active else 0
    if not lat_active:
      # the watchdog's tries are counted within one stretch of openpilot steering: when the panda does not allow what
      # openpilot asks, openpilot's own guards end the stretch after a second or two, and those starts must not add up
      # over a drive to a watchdog that has stood down
      self.fruitless = 0
    request = (lat_active and self.lat_frames > ENGAGE_IDLE_FRAMES and not self.outside and self.release_frames == 0 and
               not self.letgo and not hard_hand(self.driver_samples))

    # the vehicle-model limits at this speed: the most the angle may be (lateral acceleration) and may move in a frame
    # (lateral jerk, and never faster than MAX_ANGLE_RATE). The panda's are the same with a little more room
    v = max(v_ego_raw, 1.)
    max_angle = min(get_max_angle_vm(v, self.VM, self.limits), self.target_max)
    max_angle_hard = min(get_max_angle_vm(max(v - SPEED_TOLERANCE, 1.), self.VM, self.limits), self.angle_max)
    max_delta = min(get_max_angle_delta_vm(v, self.VM, self.limits), MAX_ANGLE_RATE)
    self.driver_recent.append(driver)
    window = track_error_max(max(self.driver_recent))
    hard = TRACK_HARD_FIRM if firm else TRACK_HARD_MAX
    if firm:
      # for as long as the hard bound is the firm one the window is too: a window that widened again before the hold of
      # firm_hand ran out would walk the target out past the hard bound, and the request would go off for nothing
      window = TRACK_ERROR_FIRM

    # the spring
    self.driver_filter.update(driver_torque)
    shift_target = spring_shift_target(self.driver_filter.x, v_ego_raw, self.VM) if request else 0.
    step = SPRING_RATE * DT_LTA
    self.shift = float(np.clip(shift_target, self.shift - step, self.shift + step)) if request else 0.

    angle = 0.
    if request:
      # the target inside the tracking window and the lateral acceleration limit, reached at the allowed rate from the last
      # angle sent. (comma's own limiter applies the acceleration limit after the rate limit, so a limit that drops with
      # a rising speed moves the angle in one step, which the panda's rate limit then refuses.)
      target = float(np.clip(desired_angle + self.shift, measured_angle - window, measured_angle + window))
      # HL-FEAT(angle-limit): and no further ahead of the wheel than the force leaves room for
      lead_right, lead_left = force_lead_max(self.eps_samples, self.max_meas_torque)
      target = float(np.clip(target, measured_angle - lead_right, measured_angle + lead_left))
      if wound_down:
        target = measured_angle  # a hand rule has wound the force down: the wheel's own angle (module text)
      target = float(np.clip(target, -max_angle, max_angle))
      angle = float(np.clip(target, self.last_angle - max_delta, self.last_angle + max_delta))
      # cannot comply: at that rate the angle is still beyond the hard tracking bound (the wheel moved away faster than
      # the target may) or beyond the acceleration limit (it dropped faster than the target may, or the wheel is beyond
      # it). The request goes off for a while rather than this frame going out
      if abs(angle - measured_angle) > hard or abs(angle) > max_angle_hard:
        self.release_frames = RELEASE_FRAMES
        request = False
        self.shift = 0.
    if not request:
      # with the request off the angle is the wheel's own, within what the EPS accepts
      angle = float(np.clip(measured_angle, -STEER_ANGLE_MAX, STEER_ANGLE_MAX))

    # HL-FEAT(wheel-limit): an EPS that quits lets the wheel spring back, and a fast wheel ends the request before the watchdog has
    # its 200 ms: standby that was there while the request still was is the EPS's quit all the same (review of r116, finding 1)
    if self.request and not request and self.quit_frames >= WHEEL_QUIT_FRAMES and self.wheel_recent_frames > 0:
      self.end_wheel_raise(RAISE_ENDED_STANDBY)

    self.full_force = request and not wound_down and not eps_over(self.eps_samples, self.max_meas_torque)
    self.last_angle = angle
    self.request = request
    return AngleSteerOut(angle, request, 100 if self.full_force else 0)
