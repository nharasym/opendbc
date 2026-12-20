"""
HL-FEAT(low-set-speed): "Cruise Below 18", the comma's own cruise ceiling under the car's own number.

The car's cruise takes no set speed below 18 mph: "-" stops at 18, and SET below that lands on 19. openpilot does the
speed control on this car (the PCM only holds the number, the planner uses it as its ceiling), so the comma can keep a
lower ceiling of its own under the car's number. This module is that rule: one pure state machine per drive. The Toyota
carstate feeds it the car's own reports and publishes the result (CarStateSP.cruiseLowSpeed*), and card lowers
carState.vCruise to it. The low speed is always below the car's own number, and nothing in the rule commands the car
but the dash number at the end of this text (dash_frame, its own switch, off by default).

Two of the car's reports say what the driver did with the lever:
  - the dash's set speed number (PCM_CRUISE_SM.UI_SET_SPEED, sent on every change): it moves once for each click the PCM
    took, and by more when the lever is held;
  - the lever itself in 0x361 (DBC name CLUTCH), the PCM's own report at ~15.5 Hz with no checksum or counter: byte0 bit4
    SET/"-", bit5 RES/"+", bit2 cruise main on, bit1 cruise active. The PCM reports a click as a pulse of seven or eight
    samples however short the click was, so quick clicks run into one longer pulse and read like a held lever.
So the rule follows the car's number wherever that number moves, and counts lever pulses only where it cannot move: "-"
with the number already on 18. The numbers below are the dash's whole mph.

Each "+" raises the car's number too, and the gap between the two numbers never closes by itself (SET at 11 leaves the
car on 19: a gap of 8 for as long as only "+" and "-" are used). So once the comma holds a number it keeps it for the rest
of that cruise session, above 18 as well, and the car's own number is a hidden upper limit it never reaches.
(Until r92 "+" up to 18 handed back to the car's own number: on the r92 drive 17 jumped to 26, 31 and 28.)

  ENTER  a) a "-" pulse that began with the car's number already on 18: 17.
         b) SET engages the cruise while moving below 18: the speed as the dash numbers it, not below the floor setting.
         c) RES engages the cruise and a low speed was held when the cruise last went off: that speed again (now also one
            of 18 or more).
  SET    with the accelerator down and the car SET_OVER_MPH or more faster than the low speed held, the lever is SET as on
         the car itself, not "-": the speed driven now as in b), and at 18 or faster the car's own number, unless that
         number is above the speed driven ("+" clicks ran it ahead: handing back to it would speed the car up). The
         number handed back to is whatever the car answers: the speed driven well over the car's number, or its number
         stepped down by one nearer to it (on 18 it stays 18). Either way it is not above the speed driven, with the
         driver's foot on the accelerator at that speed: the one hand-back that may raise the ceiling over the comma's
         number, never over the speed driven. Nearer to the low
         speed than that it is "-" with the accelerator down too, which is the car's own line: of the logged "-" clicks
         with the accelerator down it stepped its number down in every one that came less than 3 over that number and
         took the speed driven in every one that came more than 4 over with the pedal well in. With a light pedal it
         stepped down from 5 to 7 over as well (4 clicks); the rule reads only whether the accelerator is down, not how
         far, so it takes those as SET.
  STEP   with a low speed held: down by what the car's number drops under "-", and by one for a "-" pulse (whichever is
         more, so a click is never counted twice); up by what the car's number rises under "+" (one per click, the car's
         jump when "+" is held). Not below the floor, not above DASH_MAX_MPH, and never up to the car's own number (see
         LEAVE). A "-" pulse counts once when it begins and again from its REPEAT_START_SAMPLES-th sample, every
         REPEAT_EVERY_SAMPLES (about 4 mph per second): a held lever keeps going down, and so do quick clicks. Over the
         logged pulses above 18, where the car's own number gives the answer, that count matched the clicks in 9 of 10
         pulses and was otherwise more often one short than one over: a click too few only asks for another click.
  LEAVE  only to a car's number that is not above the low speed, so a hand-back never speeds the car up: the car's
         number at or below the low speed held (it got down to it some other way: a drop no "-" pulse of the rule's
         explains), SET at 18 or faster as above, SET standing, cruise main off, a metric dash. The car's number rising
         with no "+" (the car took a higher set speed some other way) no longer hands back: the low speed stays.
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
A drop of the car's number counts for the "-" pulse whose first sample came with it or before it; one that came ahead of
its lever sample (the 1 in 540) finds the car's number at the low speed and hands back there, one click short.

THE DASH NUMBER (dash_frame; its own switch, off by default; an experiment). The cluster's set speed comes from 0x399
(PCM_CRUISE_SM), which the PCM sends on bus 0 every 1.02-1.03 s in the logs and on every change, with no checksum or
counter: byte0 bit4 MAIN_ON, byte1 low nibble CRUISE_CONTROL_STATE, byte3 UI_SET_SPEED (mph on this car). The cluster
hides the number with the state armed (2). While a low speed is in force and the car's latest 0x399 says main on and an
active state (6, and 5, which the logs show only with the cruise active and at 18 mph or faster, and the standstill hold
states 10 and 11, so the number does not flip to the car's at every stop), the car controller sends
that frame back every DASH_SEND_EVERY frames with only byte3 changed to the low speed (dash_show, CarStateSP.cruiseLowDash).
Never above the car's own byte3, never from a frame older than DASH_FRAME_MAX_AGE, and the update the car's own frame
says anything else (armed after a brake or cancel, main off, a fault) it stops, so the dash goes blank as stock. The panda
allows that frame and nothing else on 0x399 (opendbc/safety/modes/toyota.h, toyota_dash_speed; lockstep test:
test_toyota_low_set_speed_lockstep.py). A frame of the car's that changes another byte (the state at a stop, the distance
lines, the fault bit) can reach the panda while a send built on the frame before is on its way: the panda refuses that one
send (pandaStates.safetyTxBlocked counts it, nothing acts on it), and the next send is built on the new frame. So a drive
with the dash number on may show a few refused sends, at stops and distance button presses.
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

# the dash number (see THE DASH NUMBER above): 0x399 PCM_CRUISE_SM, the PCM's own frame on bus 0
SM_ADDR = 0x399
SM_BUS = 0
SM_LEN = 8
SM_MAIN_ON = 0x10          # byte0 bit4: MAIN_ON
SM_STATE_MASK = 0x0F       # byte1 low nibble: CRUISE_CONTROL_STATE
SM_ACTIVE_STATES = (5, 6, 10, 11)  # cruise active (5, 6) and its standstill hold (10, 11); 2 = armed: no number
SM_SPEED_BYTE = 3          # UI_SET_SPEED, whole mph
DASH_FRAME_MAX_AGE = 120   # carstate updates (1.2 s): the car's frame comes every 1.02-1.03 s
DASH_SEND_EVERY = 5        # car controller frames between two sends: 20 Hz
DASH_SENDS_PER_FRAME = 30  # the panda's allowance per frame of the car's (toyota.h TOYOTA_DASH_SENDS_PER_FRAME): 1.5 s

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


def dash_number_shown(frame: bytes, low_mph: int) -> int:
  """The number the comma may show on the dash for the car's latest 0x399 frame: low_mph, if that frame says main on and an
  active state and its own number is not below low_mph; 0 = the car's own frame stands. toyota.h allows the frame back with
  any byte3 from 1 to the car's own, whatever the state: the state is the Python side's own, narrower test."""
  if len(frame) != SM_LEN or not frame[0] & SM_MAIN_ON or (frame[1] & SM_STATE_MASK) not in SM_ACTIVE_STATES:
    return 0
  return int(low_mph) if 1 <= low_mph <= frame[SM_SPEED_BYTE] else 0


def dash_frame(frame: bytes, shown: int) -> bytes | None:
  """The frame the comma sends for the car's latest 0x399 frame: the same bytes with only UI_SET_SPEED replaced. None for
  nothing shown."""
  if not shown or len(frame) != SM_LEN:
    return None
  return bytes(frame[:SM_SPEED_BYTE]) + bytes((shown,)) + bytes(frame[SM_SPEED_BYTE + 1:])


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

  def __init__(self, floor_mph: int = FLOOR_DEFAULT_MPH, dash: bool = False):
    self.floor = min(max(int(floor_mph), FLOOR_MIN_MPH), FLOOR_MAX_MPH)
    self.dash_enabled = bool(dash)

    self.target = 0       # the low speed held, 0 = none
    self.stored = 0       # the low speed RES comes back to, kept while the cruise is off
    self.active = False   # target is in force: the cruise is active with a low speed held

    self.frame_age = AGE_MAX   # updates since the car's latest 0x361 frame arrived (0 = in this update)
    self.minus = False         # that frame's lever bits, as received
    self.plus = False

    self.sm_frame = b""            # the car's latest 0x399 frame,
    self.sm_age = AGE_MAX          # updates since it arrived (0 = in this update)
    self.dash_show = 0             # the number the car controller shows on the dash in this update, 0 = the car's own

    self._frames: list[bytes] = []
    self._sm_frames: list[bytes] = []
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

  @property
  def low_speed(self) -> float:
    """The ceiling as a true speed in m/s (like cruiseState.speed), 0 = none."""
    return dash_to_true_kph(self.target) * CV.KPH_TO_MS if self.active else 0.

  @property
  def low_speed_cluster(self) -> float:
    """The number to show, in m/s of the dash's unit (like cruiseState.speedCluster), 0 = none."""
    return self.target * CV.MPH_TO_MS if self.active else 0.

  @property
  def dash_frame(self) -> bytes | None:
    """The 0x399 frame the car controller sends in this update (dash_show in the car's latest frame), None = none."""
    return dash_frame(self.sm_frame, self.dash_show)

  def feed_frames(self, can_packets) -> None:
    """Every frame of one update, [(nanos, [(address, dat, src), ...]), ...], before it is parsed: keeps the 0x361 and
    0x399 frames the car sent (bus 0; the comma's own sends come back with another source) in arrival order for update()."""
    for _, frames in can_packets:
      for address, dat, src in frames:
        if address == LEVER_ADDR and src == LEVER_BUS and len(dat) == LEVER_LEN:
          self._frames.append(bytes(dat))
        elif address == SM_ADDR and src == SM_BUS and len(dat) == SM_LEN:
          self._sm_frames.append(bytes(dat))

  def update(self, main_on: bool, cruise_active: bool, pcm_state: int, dash_mph: int | None, v_ego: float,
             standstill: bool, gas_pressed: bool) -> None:
    """One carstate update. dash_mph is the dash's set speed number, None when the dash is metric."""
    frames, self._frames = self._frames, []
    sm_frames, self._sm_frames = self._sm_frames, []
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
    # the state before this update's frames: a pulse that begins in the update the cruise engages is the engaging one
    counts = normal and self._normal_prev
    # with the accelerator down and the car well over the speed held (the low speed, or else the car's own lowest), the
    # lever is SET, as on the car itself. At 18 or faster a SET hands back to the car's own number, so not when that number is
    # above the speed driven
    number = dash_number(v_ego)
    is_set = (bool(gas_pressed) and number >= (self.target or PCM_MIN_SET_MPH) + SET_OVER_MPH
              and (number < PCM_MIN_SET_MPH or dash <= number))
    for dat in frames:
      self.frame_age = 0
      self.minus, self.plus = bool(dat[0] & LEVER_MINUS), bool(dat[0] & LEVER_PLUS)
      self._minus.sample(self.minus, dash_first, counts, is_set)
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
      self._late_lever(v_ego, standstill)
      self._car_step(car_step)
      self._minus_pulse(dash, normal, v_ego)

    if cruise_active and self.target and PCM_MIN_SET_MPH <= dash <= self.target:
      self.target = self.stored = 0  # the car's number is not above the low speed: handing back cannot speed the car up

    self.active = cruise_active and self.target > 0
    self.sm_age = min(self.sm_age + 1, AGE_MAX)
    if sm_frames:
      self.sm_frame, self.sm_age = sm_frames[-1], 0
    fresh = self.dash_enabled and self.active and self.sm_age <= DASH_FRAME_MAX_AGE
    self.dash_show = dash_number_shown(self.sm_frame, self.target) if fresh else 0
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

  def _late_lever(self, v_ego: float, standstill: bool) -> None:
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
      elif not self._rise_wait:
        self._rise = 0  # a higher set speed with no "+": only the hidden limit rose, the low speed stays

  def _set(self, v_ego: float) -> None:
    """SET: the speed driven now if the dash would number it below 18, else the car's own number."""
    number = dash_number(v_ego)
    self.target, self.stored = (max(number, self.floor) if number < PCM_MIN_SET_MPH else 0), 0
    self._set_held = True
    self._rise = self._rise_wait = 0  # a higher number from just before the press was this SET's own, come early

  def _step(self, delta: int) -> None:
    """Above 18 as well: the car's own number is the hidden limit (update() hands back to it at the low speed)."""
    self.target = min(max(self.target + delta, self.floor), DASH_MAX_MPH)

  def _car_step(self, step: int) -> None:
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
    elif step < 0 and self.target and self._minus.run and self._minus.first_counts:
      self._minus.car_steps += -step  # under a "-" pulse that may step the speed: never the engaging press

  def _minus_pulse(self, dash: int, normal: bool, v_ego: float) -> None:
    """Steps down: what the "-" pulse is worth or what the car's number dropped under it, whichever is more. A pulse that
    began as a SET gives the speed driven instead, once."""
    lever = self._minus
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
