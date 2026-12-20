"""
HL-FEAT(slip-pause): "Slip Pause", the car's slip indicator light pauses openpilot's steering and can cancel cruise.

The car's own lane centering stops steering while ABS, stability control or traction control is working, and its cruise
cancels when that lasts. openpilot inherits neither: the steering computer keeps taking openpilot's torque through a slip.
This module is the rule that gives both back, with one exception the stock car does not have: wheel spin while pulling
away (a launch) never pauses steering. It is one pure state machine per drive. The Toyota carstate feeds it the car's
reports on every update, the Toyota car controller feeds it openpilot's own speed request, and the result is published
(CarStateSP.slipPause / slipCancel) for controlsd (steering), the car controller (cancel) and selfdrived (alerts).

What it reads:
  - the dash slip indicator, ESP_CONTROL.SLIP_LAMP (0x3B7, a 3-bit field at bit 10): not 0 while the light is lit. The
    message comes about 3.3 times a second, so the last value is held between samples and the light reaches the rule up
    to 0.3 s late. No sample for STALE_S reads as "no light" and clears everything the rule holds (see STALE below).
  - two reference bits of BRAKE_MODULE (0x226): "stability control active" (bit 36) and "ABS active" (bit 59). Neither
    is proven on this car. The first cancels cruise at once if it is ever set (the stock rule); the second is only logged.
  - the speed, the accelerator, and from the car controller whether openpilot controls speed and what it asks for.

The rules, with every time counted in carstate updates (100 Hz):

  light    SLIP_LAMP != 0, and its message is not stale
  launch   (accelerator down, or openpilot's speed control active and asking for more than 0, now or within GAS_GRACE_S)
           and the car was at SLOW_MPH or less at some point in the last SLOW_WINDOW_S
           and the car is below CEILING_MPH
  pause    starts on any update with the light on and no launch; it is then held until the light has been off for
           HOLD_S. A pause that has started never ends early because launch turns true, and a light that outlasts the
           launch starts a pause at that moment.
  cancel   openpilot's speed control active and the accelerator not down, and one of:
             the light on without a break for more than SUSTAIN_S,
             the light came on within REPEAT_S of the previous light going out (held for as long as that light is on),
             the "stability control active" bit set.
           Once one of the three is met the request is kept until openpilot's speed control is no longer active (or the
           accelerator goes down): the car controller debounces a cancel over 0.2 s, and a light or a bit shorter than
           that must still cancel. cancel does not use launch.

There is no acceleration limit anywhere: a short slip leaves the speed request alone (the car's own traction control
limits the spin, as under the stock cruise) and speed control only ever cancels.

THE SWITCH. `enabled` is the SlipPause setting, written by card while driving. Off (and the default here, so the car port
without card does nothing): pause and cancel stay False whatever the rule holds. The raw values are published either way.

STALE. 0x3B7 missing for STALE_S (three of its periods) reads as no light and as no light ever seen: a pause ends at once,
nothing is cancelled, and the first light after the gap is not a "second light". The feature is then inert, which is
today's behaviour. The 0x226 bits are read as the parser holds them (that message is one the car port already needs).

Openpilot's speed request reaches the rule one update late (the car controller runs after the carstate), which the
2 s windows cover; a request older than CONTROL_STALE_S reads as "openpilot is not controlling speed".
"""

from collections.abc import Sequence

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.values import CAR

# the car whose slip indicator and 0x226 bits were measured; no other car runs the rule
MEASURED_CAR = CAR.TOYOTA_HIGHLANDER_TSS2

GAS_GRACE_S = 2.0     # the accelerator (or openpilot's own acceleration) counts for this long after it ends
SLOW_MPH = 10.0       # a launch starts from this speed or less ...
SLOW_WINDOW_S = 10.0  # ... at some point in this long
CEILING_MPH = 35.0    # at this speed or more it is no longer a launch
HOLD_S = 1.0          # a pause ends once the light has been off this long
SUSTAIN_S = 2.0       # a light on for longer than this cancels cruise
REPEAT_S = 10.0       # a light within this long of the previous one going out cancels cruise
STALE_S = 1.0         # no 0x3B7 sample for this long: no light
CONTROL_STALE_S = 0.5  # no car controller update for this long: openpilot is not controlling speed


def _frames(seconds: float) -> int:
  return int(round(seconds / DT_CTRL))


GAS_GRACE_FRAMES = _frames(GAS_GRACE_S)
SLOW_WINDOW_FRAMES = _frames(SLOW_WINDOW_S)
HOLD_FRAMES = _frames(HOLD_S)
SUSTAIN_FRAMES = _frames(SUSTAIN_S)
REPEAT_FRAMES = _frames(REPEAT_S)
STALE_FRAMES = _frames(STALE_S)
CONTROL_STALE_FRAMES = _frames(CONTROL_STALE_S)
SLOW_MS = SLOW_MPH * CV.MPH_TO_MS
CEILING_MS = CEILING_MPH * CV.MPH_TO_MS

NEVER = 1 << 30  # an age in updates that is past every window: "has not happened"


def slip_pause_supported(CP: structs.CarParams) -> bool:
  """Only the car the signals were measured on."""
  return bool(CP.carFingerprint == MEASURED_CAR)


class SlipPause:
  def __init__(self) -> None:
    self.enabled = False  # the SlipPause setting (card writes it while driving); off = pause and cancel stay False

    # published on every update
    self.lamp_raw = 0     # the 3-bit slip indicator value as received (0 once its message is stale)
    self.vsc_bit = False  # 0x226 bit 36 as received
    self.abs_bit = False  # 0x226 bit 59 as received
    self.launch = False
    self.pause = False
    self.cancel = False

    # ages in updates: 0 on an update where the thing is true, NEVER when it has not happened
    self._lamp_age = NEVER     # since the last 0x3B7 sample
    self._gas_age = NEVER      # since the accelerator or openpilot's own acceleration
    self._slow_age = NEVER     # since the car was at SLOW_MPH or less
    self._off_age = NEVER      # since the light was last on
    self._on_frames = 0        # updates the light has been on without a break
    self._repeat = False       # this light came on within REPEAT_S of the previous one going out
    self._pausing = False
    self._cancelling = False

    # from the car controller (control)
    self._long_active = False
    self._accel = 0.0
    self._control_age = NEVER

  def control(self, long_active: bool, accel: float) -> None:
    """The car controller's update: whether openpilot controls speed now (CarControl.longActive) and its acceleration
    request (m/s2). Read only; nothing here changes the request."""
    self._long_active = bool(long_active)
    self._accel = float(accel)
    self._control_age = 0

  def update(self, lamp_samples: Sequence[float], vsc_bit: bool, abs_bit: bool, v_ego: float, gas_pressed: bool) -> None:
    """One carstate update. lamp_samples: the SLIP_LAMP values received in this update, in order (usually none: the
    message comes at about 3.3 Hz); vsc_bit / abs_bit: the two 0x226 bits as the parser holds them."""
    gas_pressed = bool(gas_pressed)
    self.vsc_bit, self.abs_bit = bool(vsc_bit), bool(abs_bit)

    if len(lamp_samples):
      self.lamp_raw = int(lamp_samples[-1]) & 0x7
      self._lamp_age = 0
    else:
      self._lamp_age = min(self._lamp_age + 1, NEVER)
    if self._lamp_age > STALE_FRAMES:
      self._stale()
    lamp = self.lamp_raw != 0

    long_active = self._long_active and self._control_age <= CONTROL_STALE_FRAMES
    self._control_age = min(self._control_age + 1, NEVER)

    # the launch test
    self._gas_age = 0 if (gas_pressed or (long_active and self._accel > 0.0)) else min(self._gas_age + 1, NEVER)
    self._slow_age = 0 if v_ego <= SLOW_MS else min(self._slow_age + 1, NEVER)
    self.launch = self._gas_age <= GAS_GRACE_FRAMES and self._slow_age <= SLOW_WINDOW_FRAMES and v_ego < CEILING_MS

    # the light: how long it has been on, and whether it is a second light
    if lamp:
      if self._on_frames == 0:
        self._repeat = self._off_age <= REPEAT_FRAMES
      self._on_frames = min(self._on_frames + 1, NEVER)
      self._off_age = 0
    else:
      self._on_frames = 0
      self._repeat = False
      self._off_age = min(self._off_age + 1, NEVER)

    # steering
    if lamp and not self.launch:
      self._pausing = True
    elif not lamp and self._off_age >= HOLD_FRAMES:
      self._pausing = False

    # speed: cancel only
    sustained = self._on_frames - 1 > SUSTAIN_FRAMES
    wanted = (lamp and (sustained or self._repeat)) or self.vsc_bit
    speed_is_openpilots = long_active and not gas_pressed
    self._cancelling = speed_is_openpilots and (self._cancelling or wanted)

    self.pause = self.enabled and self._pausing
    self.cancel = self.enabled and self._cancelling

  def _stale(self) -> None:
    """No 0x3B7 sample for STALE_S: no light, and no light ever seen."""
    self.lamp_raw = 0
    self._on_frames = 0
    self._off_age = NEVER
    self._repeat = False
