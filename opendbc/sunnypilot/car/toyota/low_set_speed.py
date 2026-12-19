"""
HL-FEAT(low-set-speed): "Cruise Below 18", the comma's own cruise ceiling below the car's lowest set speed.

The car's cruise takes no set speed below 18 mph: "-" stops at 18, and SET below that lands on 19. openpilot does the
speed control on this car (the PCM only holds the number, the planner uses it as its ceiling), so the comma can keep a
lower ceiling of its own under the car's number. This module is that rule: one pure state machine per drive. The Toyota
carstate feeds it the car's own reports and publishes the result (CarStateSP.cruiseLowSpeed*), and card lowers
carState.vCruise to it. The low speed is always below the car's own number, and nothing in the rule commands the car
but the experiment at the end of this text (send_minus, its own switch, off by default).

Two of the car's reports say what the driver did with the lever:
  - the dash's set speed number (PCM_CRUISE_SM.UI_SET_SPEED, sent on every change): it moves once for each click the PCM
    took, and by more when the lever is held;
  - the lever itself in 0x361 (DBC name CLUTCH), the PCM's own report at ~15.5 Hz with no checksum or counter: byte0 bit4
    SET/"-", bit5 RES/"+", bit2 cruise main on, bit1 cruise active. The PCM reports a click as a pulse of seven or eight
    samples however short the click was, so quick clicks run into one longer pulse and read like a held lever.
So the rule follows the car's number wherever that number moves, and counts lever pulses only where it cannot move: "-"
with the number already on 18. The numbers below are the dash's whole mph.

  ENTER  a) a "-" pulse that began with the car's number already on 18: 17.
         b) SET engages the cruise while moving below 18: the speed as the dash numbers it, not below the floor setting.
         c) RES engages the cruise and a low speed was held when the cruise last went off: that speed again.
  SET    with the accelerator down and the car SET_OVER_MPH or more faster than the low speed held, the lever is SET as on
         the car itself, not "-": the speed driven now as in b), and at 18 or faster the car's own number, unless that
         number is above the speed driven ("+" clicks ran it ahead: handing back to it would speed the car up, and the
         car itself takes the lever as "-" there). Nearer to the low speed than that it is "-" with the accelerator down
         too, which is the car's own line: of the logged "-" clicks with the accelerator down it stepped its number down
         in every one that came less than 3 over that number and took the speed driven in every one that came more than
         4 over with the pedal well in. With a light pedal it stepped down from 5 to 7 over as well (4 clicks); the rule
         reads only whether the accelerator is down, not how far, so it takes those as SET.
  STEP   with a low speed held: down by what the car's number drops under "-", and by one for a "-" pulse (whichever is
         more, so a click is never counted twice); up by what the car's number rises under "+". Not below the floor.
         A "-" pulse counts once when it begins and again from its REPEAT_START_SAMPLES-th sample, every
         REPEAT_EVERY_SAMPLES (about 4 mph per second): a held lever keeps going down, and so do quick clicks. Over the
         logged pulses above 18, where the car's own number gives the answer, that count matched the clicks in 9 of 10
         pulses and was otherwise more often one short than one over: a click too few only asks for another click.
  LEAVE  "+" reaches 18 (the car's own number takes over), the car's number rises with no "+" and no SET held (the car
         took a new set speed some other way), SET at 18 or faster or standing, cruise main off, a metric dash.
  KEEP   the cruise going off (brake, cancel) keeps the low speed for the next RES. Cruise main off forgets it.

A "-" pulse counts only if at its first sample the cruise was active in a normal state with the car moving (so the press
that engages the cruise never also steps the speed). While a SET press is still held, the car's number settling to its
own answer (19 after a SET below 18) is part of that SET and changes nothing.

The lever comes in its own, slower message. What a press causes (the cruise going active, the car's number moving) is
reported in faster ones, and in the drive logs it reached the carstate up to two updates before the first lever sample of
that press: RES in 2 of 22 engages, the car's number in 1 of some 540 "-" clicks. So the rule never reads a missing lever
at once: after an engage with no lever seen, and after the car's number rose with no "+" seen, it waits
LEVER_LATE_FRAMES for the sample and keeps the low speed meanwhile; and a "-" pulse enters only from an 18 that had been
standing for that long, never from the 18 its own click had just made of 19. The other way round the car may engage only
as SET is let go: in 2 of 514 SET engages the lever's clear sample came with the engage or three updates ahead of it. So
the press that engaged the cruise is the lever with a sample down within LEVER_LATE_FRAMES of the engage, before or after.

THE COMMA'S OWN "-" PRESS (MinusPress; its own switch, off by default; an experiment). The PCM sees the same lever, so each
"+" also raises the car's number by one. After a "+" that raised it by one, with no try pending (a further "+" drops a
pending try), the car controller may send the car's latest 0x361 frame back with only the "-" bit added (minus_frame), for
MINUS_PRESS_FRAMES, to bring the car's number back down. 0x361 is the PCM's
own report, so the PCM very likely ignores it; the rule therefore checks the number: if it is not back within
MINUS_PRESS_WATCH_FRAMES the experiment is off for the rest of the drive. The panda allows that one frame and nothing else
on 0x361 (opendbc/safety/modes/toyota.h, toyota_lever_minus; lockstep test: test_toyota_low_set_speed_lockstep.py).
"""

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.toyota.values import CAR

# everything below was measured on this car, so the car start latches the rule on no other (_initialize_toyota_low_set_speed)
MEASURED_CAR = CAR.TOYOTA_HIGHLANDER_TSS2

LEVER_ADDR = 0x361
LEVER_BUS = 0
LEVER_LEN = 8
LEVER_MINUS = 0x10   # byte0 bit4: SET / "-"
LEVER_PLUS = 0x20    # byte0 bit5: RES / "+"
# byte0 of the car's frame with cruise main on (bit2) and cruise active (bit1), no lever, going forward: the only frame the
# comma may send back, and only with "-" added. Every other value in the logs is main off, cruise off, a lever, reverse
# or the car's cancel transition (bit3: 0x8e)
LEVER_IDLE = 0x86
LEVER_IDLE_MINUS = LEVER_IDLE | LEVER_MINUS  # 0x96: what the car itself sends for "-" with the cruise active

PCM_MIN_SET_MPH = 18   # the lowest number the car's own cruise takes
DASH_MAX_MPH = 130     # a number outside PCM_MIN_SET_MPH..DASH_MAX_MPH is not a reading
FLOOR_MIN_MPH = 5      # the setting's range: the lowest speed the comma may hold
FLOOR_MAX_MPH = 17
FLOOR_DEFAULT_MPH = 5
SET_OVER_MPH = 4       # with the accelerator down the lever is SET from this far over the speed held, "-" below it

# CarParamsSP.flags carries the floor setting as a 4-bit code (floor - FLOOR_MIN_MPH) in bits 24-27, next to the two
# ToyotaFlagsSP bits. The bits live here and not in ToyotaFlagsSP, whose members are single bits
FLOOR_FLAGS_SHIFT = 24
FLOOR_FLAGS_MASK = 0xF << FLOOR_FLAGS_SHIFT

# the PCM's own number in true speed: it holds round(1.609344 * 0.96 * mph) km/h for a dash number reached with the lever
# (18 -> 28, 19 -> 29, 20 -> 31, 25 -> 39, 30 -> 46, 35 -> 54 in the drive logs), so the dash reads 1/0.96 of true speed.
# The low speed continues the same line below 18
DASH_KPH_PER_MPH = CV.MPH_TO_KPH * 0.96

# PCM_CRUISE.CRUISE_STATE with CRUISE_ACTIVE set: 8 is the plain active state, 9 and 10 follow lever clicks. A pulse never
# counts in the standstill hold (7), its transition (11), the non-adaptive states (1-6) or on the way out (0: the car keeps
# CRUISE_ACTIVE set for up to 1.7 s after a cancel)
PCM_BLOCKED_STATES = (0, 1, 2, 3, 4, 5, 6, 7, 11)

# the lever, in 0x361 samples (64.5 ms each). In the drive logs no run of set samples is shorter than 7 and a single click
# is 7 or 8. Two quick clicks are two such runs with as little as one clear sample between them, or one run of 10 to 12,
# and each further quick click adds about 3
PRESS_SAMPLES = 2          # a pulse begins with two consecutive samples set,
RELEASE_SAMPLES = 1        # and ends with one clear
REPEAT_START_SAMPLES = 10  # from its 10th sample a pulse is more than one click,
REPEAT_EVERY_SAMPLES = 4   # and every 4 more are counted as one more (see STEP above)
# everything below is in carstate updates (10 ms each)
LEVER_TIMEOUT_FRAMES = 30       # no 0x361 for this long: both levers read as released
ENGAGE_SETTLE_FRAMES = 20       # after the engage the car's number may still jump to its new value: not a click
# a lever sample and what its press caused come at most this far apart. In the logs: the first sample two updates after
# (one lost 0x361 frame fits as well: gaps reach 14 updates), and the last sample of a SET let go as the car engaged nine
# before
LEVER_LATE_FRAMES = 15

MINUS_PRESS_SETTLE_FRAMES = 30  # after the last "+" sample, before the comma's own press
MINUS_PRESS_WAIT_FRAMES = 200   # give up waiting for the lever to settle
MINUS_PRESS_FRAMES = 30         # length of the comma's own press: a click, shorter than the car's hold threshold
MINUS_PRESS_WATCH_FRAMES = 150  # from the start of the press: the car's number must be back by then
# a "-" seen during the comma's own try (press and watch), or this long after it ends, never steps the speed
MINUS_PRESS_BLANK_FRAMES = 30
MINUS_PRESS_SEND_AGE = 2        # send in the update a 0x361 frame arrived and in the two after it (three per frame)

AGE_MAX = 10000  # saturating counters


def flags_floor_code(floor_mph: int) -> int:
  """The floor setting as its CarParamsSP.flags bits. Out of range reads as the nearest end."""
  return (min(max(int(floor_mph), FLOOR_MIN_MPH), FLOOR_MAX_MPH) - FLOOR_MIN_MPH) << FLOOR_FLAGS_SHIFT


def floor_from_flags(flags: int) -> int:
  """The floor setting latched at car start. A code above the range reads as the highest floor (the narrowest feature)."""
  return min(FLOOR_MIN_MPH + ((int(flags) & FLOOR_FLAGS_MASK) >> FLOOR_FLAGS_SHIFT), FLOOR_MAX_MPH)


def dash_to_true_kph(dash_mph: float) -> float:
  """The true speed for a dash number, on the PCM's own line (DASH_KPH_PER_MPH)."""
  return DASH_KPH_PER_MPH * dash_mph


def dash_number(v_ego: float) -> int:
  """The whole mph the dash's set speed would show for this true speed (m/s): the inverse of dash_to_true_kph. A speed
  that is not a forward speed (negative, not a number) reads as DASH_MAX_MPH: far too fast for a low speed."""
  number = v_ego * CV.MS_TO_KPH / DASH_KPH_PER_MPH
  return int(round(number)) if 0 <= number < DASH_MAX_MPH else DASH_MAX_MPH


def minus_frame(frame: bytes) -> bytes | None:
  """The one frame the comma may send for the car's 0x361 frame: the same bytes with SET/"-" added. None unless the car's
  frame is the plain cruise-active one (LEVER_IDLE). toyota.h applies the same test to the frame it last received."""
  if len(frame) != LEVER_LEN or frame[0] != LEVER_IDLE:
    return None
  return bytes((LEVER_IDLE_MINUS,)) + bytes(frame[1:])


class MinusPress:
  """CarStateSP.cruiseLowMinusPress."""
  IDLE = 0
  WAITING = 1    # for the driver's "+" to end
  PRESSING = 2   # the car controller sends minus_frame
  WATCHING = 3   # press over, the car's number is not back yet
  WORKED = 4     # the number came back (stays until the next try)
  NO_EFFECT = 5  # it did not: off for the rest of the drive


class LeverPulse:
  """One direction of the lever over the 0x361 samples."""

  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.run = 0                  # consecutive samples set
    self.clear = RELEASE_SAMPLES  # consecutive samples clear
    self.pressed = False          # a pulse is in progress
    self.samples = 0              # samples set in this pulse so far
    self.since = AGE_MAX          # updates since a sample was set
    self.first_dash = 0           # at the first sample of the pulse: the car's number,
    self.first_counts = False     # whether a pulse beginning then may step the low speed at all,
    self.first_set = False        # or is a SET instead (the accelerator down, faster than the low speed held)
    self.applied = 0              # steps this pulse has given the low speed
    self.car_steps = 0            # steps the car's own number took under it

  def tick(self) -> None:
    self.since = min(self.since + 1, AGE_MAX)

  def sample(self, bit: bool, dash: int, counts: bool, is_set: bool = False) -> None:
    if bit:
      if self.run == 0 and not self.pressed:
        self.first_dash, self.first_counts, self.first_set = dash, counts and not is_set, counts and is_set
        self.samples = self.applied = self.car_steps = 0
      self.run = min(self.run + 1, AGE_MAX)
      self.samples = min(self.samples + 1, AGE_MAX)
      self.clear = 0
      self.since = 0
      self.pressed = self.pressed or self.run >= PRESS_SAMPLES
    else:
      self.clear = min(self.clear + 1, AGE_MAX)
      self.run = 0
      self.pressed = self.pressed and self.clear < RELEASE_SAMPLES

  @property
  def steps(self) -> int:
    """What the pulse is worth so far: one when it begins, one more from its REPEAT_START_SAMPLES-th sample, and then one
    every REPEAT_EVERY_SAMPLES."""
    if not self.pressed:
      return 0
    if self.samples < REPEAT_START_SAMPLES:
      return 1
    return 2 + (self.samples - REPEAT_START_SAMPLES) // REPEAT_EVERY_SAMPLES


class LowSetSpeed:
  """One instance per drive, owned by the Toyota carstate: feed_frames() with each update's raw frames, then update()."""

  def __init__(self, floor_mph: int = FLOOR_DEFAULT_MPH, minus_press: bool = False):
    self.floor = min(max(int(floor_mph), FLOOR_MIN_MPH), FLOOR_MAX_MPH)
    self.minus_press_enabled = bool(minus_press)

    self.target = 0       # the low speed held, 0 = none
    self.stored = 0       # the low speed RES comes back to, kept while the cruise is off
    self.active = False   # target is in force: the cruise is active with a low speed held

    self.frame = b""           # the car's latest 0x361 frame
    self.frame_age = AGE_MAX   # updates since it arrived (0 = in this update)
    self.minus = False         # that frame's lever bits, as received
    self.plus = False

    self.minus_state = MinusPress.IDLE
    self.send_minus = False    # the car controller may send minus_frame in this update

    self._frames: list[bytes] = []
    self._minus = LeverPulse()
    self._plus = LeverPulse()
    self._cruise_prev = False
    self._normal_prev = False
    self._engaged = 0      # updates since the cruise went active
    self._set_held = False  # the SET press that gave the low speed is still held
    self._engage_wait = 0  # updates left to see the lever that engaged the cruise (the kept speed holds meanwhile)
    self._rise = 0         # steps the car's number rose with no "+" seen yet,
    self._rise_wait = 0    # and the updates left to see one
    self._dash_prev = 0    # the car's last valid number, 0 = none yet
    self._dash_still = 0   # updates that number has stood still
    self._goal = 0         # the number the comma's own press should bring back
    self._timer = 0
    self._blank = 0

  @property
  def low_speed(self) -> float:
    """The ceiling as a true speed in m/s (like cruiseState.speed), 0 = none."""
    return dash_to_true_kph(self.target) * CV.KPH_TO_MS if self.active else 0.

  @property
  def low_speed_cluster(self) -> float:
    """The number to show, in m/s of the dash's unit (like cruiseState.speedCluster), 0 = none."""
    return self.target * CV.MPH_TO_MS if self.active else 0.

  @property
  def minus_frame(self) -> bytes | None:
    return minus_frame(self.frame)

  def feed_frames(self, can_packets) -> None:
    """Every frame of one update, [(nanos, [(address, dat, src), ...]), ...], before it is parsed: keeps the 0x361
    frames the car sent (bus 0; the comma's own sends come back with another source) in arrival order for update()."""
    for _, frames in can_packets:
      for address, dat, src in frames:
        if address == LEVER_ADDR and src == LEVER_BUS and len(dat) == LEVER_LEN:
          self._frames.append(bytes(dat))

  def update(self, main_on: bool, cruise_active: bool, pcm_state: int, dash_mph: int | None, v_ego: float,
             standstill: bool, gas_pressed: bool) -> None:
    """One carstate update. dash_mph is the dash's set speed number, None when the dash is metric."""
    frames, self._frames = self._frames, []
    usable = bool(main_on) and dash_mph is not None
    cruise_active = bool(cruise_active) and usable
    normal = cruise_active and pcm_state not in PCM_BLOCKED_STATES and not standstill
    dash = int(dash_mph) if usable and PCM_MIN_SET_MPH <= dash_mph <= DASH_MAX_MPH else self._dash_prev

    self.frame_age = min(self.frame_age + 1, AGE_MAX)
    self._minus.tick()
    self._plus.tick()
    self._dash_still = min(self._dash_still + 1, AGE_MAX) if dash == self._dash_prev else 0
    # a number that only just moved may be the answer to the very press whose first sample comes now: no entry from it
    dash_first = dash if self._dash_still >= LEVER_LATE_FRAMES else 0
    # the state before this update's frames: a pulse that begins in the update the cruise engages is the engaging one. And
    # a "-" that begins around the comma's own press is never the driver stepping the speed
    counts = normal and self._normal_prev
    # with the accelerator down and the car well over the speed held (the low speed, or else the car's own lowest), the
    # lever is SET, as on the car itself. At 18 or faster a SET is the car's own number, so not when that number is above
    # the speed driven
    number = dash_number(v_ego)
    is_set = (bool(gas_pressed) and number >= (self.target or PCM_MIN_SET_MPH) + SET_OVER_MPH
              and (number < PCM_MIN_SET_MPH or dash <= number))
    for dat in frames:
      self.frame, self.frame_age = dat, 0
      self.minus, self.plus = bool(dat[0] & LEVER_MINUS), bool(dat[0] & LEVER_PLUS)
      self._minus.sample(self.minus, dash_first, counts and not self._blank, is_set)
      self._plus.sample(self.plus, dash_first, counts)
    if self.frame_age > LEVER_TIMEOUT_FRAMES:
      self.minus = self.plus = False
      self._minus.reset()
      self._plus.reset()
    if self._minus.clear >= RELEASE_SAMPLES:
      self._set_held = False

    self._engaged = min(self._engaged + 1, AGE_MAX) if cruise_active else 0
    settled = self._engaged > ENGAGE_SETTLE_FRAMES and self._dash_prev > 0
    car_step = dash - self._dash_prev if settled else 0

    if not (cruise_active and self._cruise_prev):
      self._engage_wait = self._rise = self._rise_wait = 0  # the two waits live inside one stretch of active cruise
    if not usable:
      self.target = self.stored = 0
    elif cruise_active and not self._cruise_prev:
      self._engage(v_ego, standstill)
    elif not cruise_active and self._cruise_prev:
      self.stored, self.target = self.target, 0
    elif cruise_active:
      self._late_lever(v_ego, standstill, dash)
      self._car_step(car_step, dash)
      self._minus_pulse(dash, normal, v_ego)

    self.active = cruise_active and 0 < self.target < PCM_MIN_SET_MPH
    self._update_minus_press(dash, normal, gas_pressed)
    self._cruise_prev, self._normal_prev, self._dash_prev = cruise_active, normal, dash

  def _engage(self, v_ego: float, standstill: bool) -> None:
    """The cruise went active, by the lever with a sample down in the last LEVER_LATE_FRAMES: still down in 532 of the
    536 logged engages, let go as the car engaged in two (SET), and a click that ended earlier is not the one. SET while
    moving below 18 holds that speed, RES brings the kept low speed back, and anything else (SET at speed or standing,
    both levers) is the car's own number. With no such sample the kept speed holds until the first lever sample says which
    press it was (_late_lever: RES came after the engage in the other two)."""
    self._minus.first_counts = self._minus.first_set = False  # a pulse from before the engage never steps the speed
    minus, plus = self._minus.since <= LEVER_LATE_FRAMES, self._plus.since <= LEVER_LATE_FRAMES
    if not minus and not plus:
      self.target, self.stored = self.stored, 0
      self._engage_wait = LEVER_LATE_FRAMES
      return
    self._engaged_by(minus, plus, v_ego, standstill)

  def _engaged_by(self, minus: bool, plus: bool, v_ego: float, standstill: bool) -> None:
    if minus:
      self._minus.first_counts = self._minus.first_set = False  # nor does the engaging press, first seen after the engage
    if minus and not plus and not standstill:
      self._set(v_ego)
    else:
      self.target, self.stored = (self.target or self.stored if plus and not minus else 0), 0

  def _late_lever(self, v_ego: float, standstill: bool, dash: int) -> None:
    """The lever samples that were not there yet when they were needed (see the module docstring)."""
    if self._engage_wait:  # which press engaged the cruise: the first sample since says so, and no sample is no RES
      self._engage_wait -= 1
      minus, plus = self._minus.since == 0, self._plus.since == 0
      if minus or plus or not self._engage_wait:
        self._engage_wait = 0
        self._engaged_by(minus, plus, v_ego, standstill)
    if self._rise_wait:  # whether a "+" stands behind the car's higher number
      self._rise_wait -= 1
      if self._plus.since == 0:
        step, self._rise, self._rise_wait = self._rise, 0, 0
        if self.target:
          self._step(step)
          self._arm_minus_press(step, dash)
      elif not self._rise_wait:
        self._rise = 0
        self.target = self.stored = 0  # a higher set speed with no "+": the car's number is the speed again

  def _set(self, v_ego: float) -> None:
    """SET: the speed driven now if the dash would number it below 18, else the car's own number."""
    number = dash_number(v_ego)
    self.target, self.stored = (max(number, self.floor) if number < PCM_MIN_SET_MPH else 0), 0
    self._set_held = True
    self._rise = self._rise_wait = 0  # a higher number from just before the press was this SET's own, come early

  def _step(self, delta: int) -> None:
    self.target = max(self.target + delta, self.floor)
    if self.target >= PCM_MIN_SET_MPH:
      self.target = self.stored = 0  # "+" reached 18: the car's own number takes over

  def _car_step(self, step: int, dash: int) -> None:
    """The car's own number moved by step. It belongs to a lever only while that lever is down as of its latest sample
    (in the logs all but seven did: six rises were the car's own SET with the accelerator down, and one drop came an
    update ahead of its lever): a click's number that comes ahead of its lever is never given to the click before.
    A rise also belongs to a "+" let go within LEVER_LATE_FRAMES (in the logs the number came as little as two updates
    before the lever's clear sample): "+" is counted by the car's number alone, so nothing can be counted twice."""
    if step > 0:
      if not self._plus.run and self._plus.since > LEVER_LATE_FRAMES:
        if self.target and not self._set_held:  # under a held SET it is that SET's own number arriving
          self._rise += step  # no "+" seen: _late_lever decides, LEVER_LATE_FRAMES from the first such step
          self._rise_wait = self._rise_wait or LEVER_LATE_FRAMES
      elif self.target:
        self._step(step)
        self._arm_minus_press(step, dash)
    elif step < 0 and self.target and not self._blank and self._minus.run and self._minus.first_counts:
      self._minus.car_steps += -step  # under a "-" pulse that may step the speed: never the engaging press, never in the blank

  def _minus_pulse(self, dash: int, normal: bool, v_ego: float) -> None:
    """Steps down: what the "-" pulse is worth or what the car's number dropped under it, whichever is more. A pulse that
    began as a SET gives the speed driven instead, once."""
    lever = self._minus
    if self._blank:
      return
    if lever.first_set:
      if lever.pressed and not lever.applied:
        lever.applied = 1
        self._set(v_ego)
      return
    counts = lever.first_counts and normal
    if not self.target:  # entering: only a pulse that began with the car's number already on its floor
      counts = counts and lever.first_dash == PCM_MIN_SET_MPH and dash == PCM_MIN_SET_MPH
    wanted = max(lever.steps if counts else 0, lever.car_steps if self.target else 0)
    if wanted > lever.applied:
      steps, lever.applied = wanted - lever.applied, wanted
      if not self.target:
        self.target = PCM_MIN_SET_MPH  # entering: down from the car's own floor
      self._step(-steps)

  def _arm_minus_press(self, step: int, dash: int) -> None:
    """A "+" moved the car's number up. One up with nothing pending starts a try; anything else drops the pending one."""
    if not self.minus_press_enabled or self.minus_state == MinusPress.NO_EFFECT:
      return
    if step == 1 and self.target and self.minus_state in (MinusPress.IDLE, MinusPress.WORKED):
      self.minus_state, self._goal, self._timer = MinusPress.WAITING, dash - 1, 0
    elif self.minus_state in (MinusPress.WAITING, MinusPress.PRESSING, MinusPress.WATCHING):
      self.minus_state = MinusPress.IDLE

  def _update_minus_press(self, dash: int, normal: bool, gas_pressed: bool) -> None:
    self.send_minus = False
    self._blank = max(self._blank - 1, 0)
    if self.minus_state not in (MinusPress.WAITING, MinusPress.PRESSING, MinusPress.WATCHING):
      return
    self._timer += 1
    if not (normal and self.active) or gas_pressed:
      self.minus_state = MinusPress.IDLE  # not a verdict: the try is dropped
    elif self.minus_state == MinusPress.WAITING:
      if dash != self._goal + 1 or self._minus.since == 0 or self._timer > MINUS_PRESS_WAIT_FRAMES:
        self.minus_state = MinusPress.IDLE  # the number moved again, the driver's own "-", or the lever never settled
      elif self._plus.since >= MINUS_PRESS_SETTLE_FRAMES:
        self.minus_state, self._timer = MinusPress.PRESSING, 0
    else:
      self._blank = MINUS_PRESS_BLANK_FRAMES
      if self._plus.since == 0 or self._minus.since == 0:
        self.minus_state = MinusPress.IDLE  # the driver's own lever during the try: no verdict either way
      elif dash <= self._goal:
        self.minus_state = MinusPress.WORKED
      elif self._timer > MINUS_PRESS_WATCH_FRAMES:
        self.minus_state = MinusPress.NO_EFFECT
      elif self.minus_state == MinusPress.PRESSING and self._timer > MINUS_PRESS_FRAMES:
        self.minus_state = MinusPress.WATCHING
      elif self.minus_state == MinusPress.PRESSING:
        self.send_minus = self.frame_age <= MINUS_PRESS_SEND_AGE and self.minus_frame is not None
