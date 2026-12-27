"""
HL-FEAT(angle-limit): the force limit of Angle Steering (ToyotaAngleSteeringForce), for the Highlander the ToyotaAngleSteering
switch steers by angle.

In angle mode the EPS decides its own force and openpilot bounds it by the force the EPS reports (carState.steeringTorqueEps,
the scaled unit of comma's 1500 ceiling). One value L, 1500..2250 in steps of 50 (1500 = comma's ceiling, the default), is that
ceiling for a whole drive, in both places that hold it:
  the panda:           opendbc/safety/modes/toyota.h, no force request while the reported force stays beyond L
  the car controller:  opendbc/sunnypilot/car/toyota/angle_steer.py, which eases the target off before L

2250 is the top because the one Toyota that was pushed further in angle mode, a Camry with openpilot's limits removed, faulted
at about 2660 and stayed off until the next start: 2250 is 15 % under that. Where this EPS faults in angle mode is not known.
(The force can go beyond the limit by a sensor sample or two. What went far beyond it on the first drive, up to 1950 at 31 mph, was
the power steering's own help to the driver's push, with the request already off.)

It is latched at car start (opendbc/sunnypilot/car/interfaces.py) as a code in CarParamsSP.safetyParam bits 7-12,
code = (L - 1500) / 50, 1..15. Those are the bits of the torque limit setting (torque_cap.py). They can carry both because a
drive is steered by torque or by angle, never both: the torque limit is latched only on a torque-steered car and this one only
on top of the Angle Steering latch, and every reader asks which of the two the drive is before it reads the bits. (No other
bits are free: safetyParam is an Int16.) The code takes the lower four of the six, bits 7-10: on a drive steered by angle bits
11 and 12 are the wheel limit's (HL-FEAT(wheel-limit), wheel_limit.py).

Only without Torque-Like Feel. Under comma's hand rule a firm push fades the force whatever the ceiling is; under the
torque-like rule it stays, so a higher ceiling there would be more force against the driver's hand.
"""
from opendbc.sunnypilot.car.toyota.angle_steer import LTA_MAX_MEAS_TORQUE, angle_steer_latched, torque_feel_latched
from opendbc.sunnypilot.car.toyota.torque_cap import TORQUE_CAP_SHIFT

ANGLE_LIMIT_BASE = LTA_MAX_MEAS_TORQUE  # 1500, comma's ceiling
ANGLE_LIMIT_MAX = 2250
ANGLE_LIMIT_STEP = 50
# the highest value a drive has proved; the start notice and the setting's text call every value above it "untested".
# Raised only by a later release, once the logs show the value works without issues
ANGLE_LIMIT_VALIDATED = 1500

ANGLE_LIMIT_CODE_MAX = (ANGLE_LIMIT_MAX - ANGLE_LIMIT_BASE) // ANGLE_LIMIT_STEP  # 15
ANGLE_LIMIT_MASK = ANGLE_LIMIT_CODE_MAX << TORQUE_CAP_SHIFT                       # 0x780, safetyParam bits 7-10


def angle_limit_code(value) -> int:
  """The safetyParam code of a stored setting: 1..15 for an integer on the 50 grid in 1550..2250, else 0 (= 1500)."""
  if isinstance(value, bool):
    return 0
  if isinstance(value, bytes):
    value = value.decode("ascii", "replace")
  if isinstance(value, str):
    value = value.strip()
    # ASCII digits only: isdigit() alone also takes characters int() rejects, such as a superscript two
    if not (value.isascii() and value.isdigit()):
      return 0
    value = int(value)
  if not isinstance(value, int):
    return 0
  if value <= ANGLE_LIMIT_BASE or value > ANGLE_LIMIT_MAX or (value - ANGLE_LIMIT_BASE) % ANGLE_LIMIT_STEP != 0:
    return 0
  return (value - ANGLE_LIMIT_BASE) // ANGLE_LIMIT_STEP


def latched_angle_limit(CP_SP) -> int:
  """L for this drive (dataclass or capnp CarParamsSP of a Toyota): 1500 unless the drive is latched to Angle Steering
  without Torque-Like Feel and carries a code of 1..15. The panda decodes it the same way (toyota_init)."""
  if not angle_steer_latched(CP_SP) or torque_feel_latched(CP_SP):
    return ANGLE_LIMIT_BASE
  return ANGLE_LIMIT_BASE + ((int(CP_SP.safetyParam) & ANGLE_LIMIT_MASK) >> TORQUE_CAP_SHIFT) * ANGLE_LIMIT_STEP
