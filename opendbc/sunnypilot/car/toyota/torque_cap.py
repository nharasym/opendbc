"""
HL-FEAT(torque-cap): the steering torque limit setting (ToyotaSteerTorqueMax) for the torque-steered Highlander.

One value L, 1500..3800 in steps of 50 (1500 = today's STEER_MAX), drives all three caps for a whole drive:
  cap 3, the panda:          opendbc/safety/modes/toyota.h, max_torque = L
  cap 2, the car controller: opendbc/car/toyota/carcontroller.py, the limiter's STEER_MAX = L (the scale stays 1500)
  cap 1, controlsd:          openpilot sunnypilot/selfdrive/controls/lib/torque_cap.py, per-side limits in units of 1500

It is latched at car start (opendbc/sunnypilot/car/interfaces.py) as a 6-bit code in CarParamsSP.safetyParam bits 7-12,
code = (L - 1500) / 50, 1..46. Code 0, codes 47-63 and every invalid stored value mean 1500: today's behavior, byte for byte.
The bits live here and not in ToyotaSafetyFlagsSP, whose members must each be a single bit (test_toyota_brake_hold.py).
"""
from opendbc.car import structs
from opendbc.car.toyota.values import CAR, ToyotaFlags, ToyotaSafetyFlags

TORQUE_CAP_BASE = 1500  # today's limit: toyota/values.py CarControllerParams.STEER_MAX for this car
TORQUE_CAP_MAX = 3800
TORQUE_CAP_STEP = 50
# the highest value a drive has proved; the start notice and the setting's text call every value above it "untested".
# Raised only by a later release, once the logs show the value works without issues and the numbers improved
TORQUE_CAP_VALIDATED = 1500

TORQUE_CAP_SHIFT = 7
TORQUE_CAP_MASK = 0x3F << TORQUE_CAP_SHIFT  # 0x1F80, safetyParam bits 7-12
TORQUE_CAP_CODE_MAX = (TORQUE_CAP_MAX - TORQUE_CAP_BASE) // TORQUE_CAP_STEP  # 46

# CarControlSP.TorqueCapState values that mean a latch in cap 1 ended the raise for this drive. They compare equal to the
# capnp enum on the car and to the structs enum in opendbc's tests alike
TORQUE_CAP_ENDED_STATES = (structs.CarControlSP.TorqueCapState.endedFault, structs.CarControlSP.TorqueCapState.endedStandby,
                           structs.CarControlSP.TorqueCapState.endedCollapse)


def torque_cap_supported(CP) -> bool:
  """The one car the setting acts on: the Highlander TSS2 steered by torque (LKA, not LTA), without SecOC. Reads only
  CarParams fields, so it serves opendbc's CarParams at car start and openpilot's capnp CarParams alike."""
  if CP.carFingerprint != CAR.TOYOTA_HIGHLANDER_TSS2 or CP.steerControlType != structs.CarParams.SteerControlType.torque:
    return False
  if not CP.flags & ToyotaFlags.TSS2 or CP.flags & ToyotaFlags.SECOC:
    return False
  return not any(cfg.safetyParam & ToyotaSafetyFlags.LTA for cfg in CP.safetyConfigs)


def torque_cap_code(value) -> int:
  """The safetyParam code of a stored setting: 1..46 for an integer on the 50 grid in 1550..3800, else 0 (= 1500)."""
  if isinstance(value, bool):
    return 0
  if isinstance(value, bytes):
    value = value.decode("ascii", "replace")
  if isinstance(value, str):
    value = value.strip()
    # ASCII digits only, as bytes decode above: isdigit() alone also takes characters int() rejects, such as a superscript two
    if not (value.isascii() and value.isdigit()):
      return 0
    value = int(value)
  if not isinstance(value, int):
    return 0
  if value <= TORQUE_CAP_BASE or value > TORQUE_CAP_MAX or (value - TORQUE_CAP_BASE) % TORQUE_CAP_STEP != 0:
    return 0
  return (value - TORQUE_CAP_BASE) // TORQUE_CAP_STEP


def torque_cap_from_safety_param(safety_param: int) -> int:
  """L for a CarParamsSP.safetyParam: 1500 for code 0 or a code above 46 (the panda decodes it the same way)."""
  code = (int(safety_param) & TORQUE_CAP_MASK) >> TORQUE_CAP_SHIFT
  if code == 0 or code > TORQUE_CAP_CODE_MAX:
    return TORQUE_CAP_BASE
  return TORQUE_CAP_BASE + code * TORQUE_CAP_STEP


# The opposing-driver ease. Cap 1 and cap 2 each run one, fed the same driver torque (carState.steeringTorque, raw counts,
# positive = a push to the left, the sign of actuators.torque), so both lower the same side on the same frames.
# A push to the right is against a left command: it lowers the LEFT side to 1500. A push to the left lowers the RIGHT side.
# A push in the command's own direction (helping) lowers only the other side, which the command is not using, so helping
# never lowers the command.
EASE_ON_TORQUE = 100  # more than this against a side ...
EASE_ON_FRAMES = 3  # ... for this many frames in a row lowers that side to 1500
EASE_OFF_TORQUE = 50  # the side comes back once the push against it stays under this ...
EASE_OFF_FRAMES = 100  # ... for 1 s at 100 Hz


class OpposingEase:
  def __init__(self):
    self.left_eased = False
    self.right_eased = False
    self._on = [0, 0]  # (left, right) frames in a row with more than EASE_ON_TORQUE against that side
    self._off = [0, 0]  # (left, right) frames in a row with less than EASE_OFF_TORQUE against that side

  def update(self, driver_torque: float) -> tuple[bool, bool]:
    """One frame. Returns (left_eased, right_eased)."""
    self.left_eased = self._side(0, -driver_torque, self.left_eased)
    self.right_eased = self._side(1, driver_torque, self.right_eased)
    return self.left_eased, self.right_eased

  def _side(self, i: int, against: float, eased: bool) -> bool:
    self._on[i] = min(self._on[i] + 1, EASE_ON_FRAMES) if against > EASE_ON_TORQUE else 0
    self._off[i] = min(self._off[i] + 1, EASE_OFF_FRAMES) if against < EASE_OFF_TORQUE else 0
    if eased:
      return self._off[i] < EASE_OFF_FRAMES
    return self._on[i] >= EASE_ON_FRAMES

  def ceilings(self, limit: int) -> tuple[int, int]:
    """(left, right) ceilings in raw counts: the limit, or TORQUE_CAP_BASE on an eased side."""
    return (TORQUE_CAP_BASE if self.left_eased else limit), (TORQUE_CAP_BASE if self.right_eased else limit)
