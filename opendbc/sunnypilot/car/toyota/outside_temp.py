"""
HL-FEAT(weather-caution): the car's own outside temperature, read only.

The air conditioner computer sends the number the dash shows as the outside temperature once a second (0x3B0, DBC
AIR_CONDITIONER_2): a whole part (byte 3) and a half bit (byte 5 bit 4), in degrees C above a zero point that is not on the
bus. Toyota's reference file names the two fields (ACN_AMB, AC_AMB05) and gives no offset. ZERO_C was fitted on the measured
car against the device's own temperature sensor at cold starts; it is good to about 1 C and errs cold if at all. It is one
constant so that correcting it needs no DBC change.

The car filters this number itself: it moves in steps of 0.5, almost only while the car is moving, and holds while stopped.
After a warm park it can start several degrees too warm and needs some minutes of driving to settle. Nothing here smooths
or corrects it; whoever uses it has to know that.

What is published (CarStateSP, on the measured car only):
  outsideTempC      the temperature, or 0.0 while it is not valid
  outsideTempValid  a frame within STALE_S and a value inside MIN_C..MAX_C

Not valid never reads as a temperature: 0.0 with the flag False is "no reading", not freezing. Nothing acts on the value
yet. The message is registered with no alive check (carstate_ext.get_parser), so its absence can never make the bus read
invalid.
"""

from collections.abc import Sequence

from opendbc.car import DT_CTRL, structs
from opendbc.car.toyota.values import CAR

# the car whose 0x3B0 was measured; no other car reads it
MEASURED_CAR = CAR.TOYOTA_HIGHLANDER_TSS2

MESSAGE = "AIR_CONDITIONER_2"

ZERO_C = -50.0   # temperature = whole part + half + ZERO_C
MIN_C = -40.0    # a value outside MIN_C..MAX_C is not a temperature (0 and 255 on the bus are far outside)
MAX_C = 60.0
STALE_S = 5.0    # no frame for this long: no reading (the message comes once a second)

STALE_FRAMES = int(round(STALE_S / DT_CTRL))

NEVER = 1 << 30  # an age in updates that is past the window: "no frame yet"


def outside_temp_supported(CP: structs.CarParams) -> bool:
  """Only the car the message was measured on."""
  return bool(CP.carFingerprint == MEASURED_CAR)


def decode(whole: float, half: float) -> float:
  """The two fields as received -> degrees C."""
  return float(whole) + (0.5 if half else 0.0) + ZERO_C


class OutsideTemp:
  def __init__(self) -> None:
    # published on every update
    self.temp_c = 0.0
    self.valid = False

    self._age = NEVER   # updates since the last frame
    self._last = 0.0    # the last frame, decoded

  def update(self, whole_samples: Sequence[float], half_samples: Sequence[float]) -> None:
    """One carstate update (100 Hz). The two lists are this update's samples of the two fields, empty on most updates."""
    if len(whole_samples) > 0 and len(whole_samples) == len(half_samples):
      self._last = decode(whole_samples[-1], half_samples[-1])
      self._age = 0
    elif self._age < NEVER:
      self._age += 1

    self.valid = bool(self._age <= STALE_FRAMES and MIN_C <= self._last <= MAX_C)
    self.temp_c = self._last if self.valid else 0.0
