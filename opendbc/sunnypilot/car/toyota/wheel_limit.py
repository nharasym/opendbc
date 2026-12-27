"""
HL-FEAT(wheel-limit): the wheel limit of Angle Steering (ToyotaAngleSteeringWheel), for the Highlander the ToyotaAngleSteering
switch steers by angle.

How far the wheel may be turned by a set request. 95 (the default) is today's limit: this car's own camera never puts more than
95.0 deg in STEERING_LTA, however far the wheel is turned (181,000 frames of its logs), and comma's note is that the EPS ignores
a larger angle and the pre-collision system faults. Whether this car does that is not known: nobody has published a test. The
setting is there to find out, 95..165 in steps of 10, and to use what it finds: a tight residential corner takes 140-155 deg.

One value, latched at car start, in both places that hold it:
  the panda:           opendbc/safety/modes/toyota.h, no request with an angle beyond it
  the car controller:  opendbc/sunnypilot/car/toyota/angle_steer.py
Only a request that began inside 95 deg and is still running may go beyond it. With the request off nothing beyond 95 is ever
sent, so turning the wheel by hand sends exactly what it sends today. The lateral acceleration limit keeps large angles to low
speeds by itself.

It is latched as a code in CarParamsSP.safetyParam, code = (limit - 95) / 10, 1..7. No bit is free on every drive (safetyParam is
an Int16), so it uses three that mean nothing on a drive steered by angle: bit 6, the dash speed's (torque steering only), and bits
11 and 12, the top two of the torque limit's six, of which the angle force limit needs four. Every reader asks how the drive is
steered before it reads them. Only without Torque-Like Feel, as the force limit: past 95 deg a firm hand must always win.
"""
from opendbc.sunnypilot.car.toyota.angle_steer import angle_steer_latched, torque_feel_latched

WHEEL_LIMIT_BASE = 95   # deg, today's limit. The module's own numbers for it (angle_steer.py) are 93.0, 94.9 and 94.9461
WHEEL_LIMIT_MAX = 165
WHEEL_LIMIT_STEP = 10
# the highest value a drive has proved; the setting's text and the start notice call every value above it "untested"
WHEEL_LIMIT_VALIDATED = 95

WHEEL_LIMIT_CODE_MAX = (WHEEL_LIMIT_MAX - WHEEL_LIMIT_BASE) // WHEEL_LIMIT_STEP  # 7
_LOW_BIT, _HIGH_SHIFT = 6, 11                                                       # code bit 0, and code bits 1-2
WHEEL_LIMIT_MASK = (1 << _LOW_BIT) | (0x3 << _HIGH_SHIFT)                           # 0x1840


def wheel_limit_code(value) -> int:
  """The code of a stored setting: 1..7 for an integer on the grid 105, 115, ... 165, else 0 (= 95)."""
  if isinstance(value, bool):
    return 0
  if isinstance(value, bytes):
    value = value.decode("ascii", "replace")
  if isinstance(value, str):
    value = value.strip()
    if not (value.isascii() and value.isdigit()):
      return 0
    value = int(value)
  if not isinstance(value, int):
    return 0
  if value <= WHEEL_LIMIT_BASE or value > WHEEL_LIMIT_MAX or (value - WHEEL_LIMIT_BASE) % WHEEL_LIMIT_STEP != 0:
    return 0
  return (value - WHEEL_LIMIT_BASE) // WHEEL_LIMIT_STEP


def wheel_limit_param(code: int) -> int:
  """The code's safetyParam bits."""
  return ((code & 1) << _LOW_BIT) | ((code >> 1) << _HIGH_SHIFT)


def latched_wheel_limit(CP_SP) -> int:
  """The limit of this drive, deg (dataclass or capnp CarParamsSP of a Toyota): 95 unless the drive is latched to Angle Steering
  without Torque-Like Feel and carries a code. The panda decodes it the same way (toyota_init)."""
  if not angle_steer_latched(CP_SP) or torque_feel_latched(CP_SP):
    return WHEEL_LIMIT_BASE
  param = int(CP_SP.safetyParam)
  return WHEEL_LIMIT_BASE + WHEEL_LIMIT_STEP * (((param >> _LOW_BIT) & 1) | (((param >> _HIGH_SHIFT) & 0x3) << 1))
