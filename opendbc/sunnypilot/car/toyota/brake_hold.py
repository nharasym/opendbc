"""
HL-FEAT(brake-hold): the hand-back rule for Toyota's standstill hold, shared by every Python layer.

When openpilot has stopped the car and the driver presses the brake, openpilot longitudinal disengages as always, and
the PCM keeps the car in its own standstill hold (PCM_CRUISE.CRUISE_STATE 7, CRUISE_ACTIVE stays 1). The PCM leaves the
hold (7 -> 11 -> 8 in ~30-40 ms) only on driver input: the accelerator (GAS_RELEASED=0 in the exit frame itself, 13 of
13 logged accelerator exits) or RES (the 0x361 RES sample lands 0-20 ms around the exit frame, 4 of 4 logged RES exits).

GRANT, on the exit frame or on a RES sample shortly after it:
  - the previous PCM_CRUISE frame was HOLD (CRUISE_ACTIVE 1 and CRUISE_STATE 7),
  - this PCM_CRUISE frame has CRUISE_ACTIVE 1 and CRUISE_STATE != 7,
  - the brake is up (latest BRAKE_MODULE),
  - and either GAS_RELEASED=0 in that same frame (accelerator), or, with the RES path on, a brake-free RES rising edge
    in one of the last RES_PRE_SAMPLES 0x361 samples before the exit frame or in one of the first RES_POST_SAMPLES
    samples after it (a pending exit, canceled by a brake press, cruise off or a return to the hold). Both RES windows
    also close after RES_PCM_FRAMES PCM_CRUISE frames, so a 0x361 stall cannot hold one open.
The PCM's own checksummed exit is always required, so a RES bit (0x361 has no checksum or counter) can never grant on
its own, a RES press with the brake held never counts, and nothing grants while the brake is pressed.

The panda applies the identical machine in opendbc/safety/modes/toyota.h (toyota_brake_hold_*): the two must stay in
lockstep (tests: opendbc/safety/tests/test_toyota_brake_hold_lockstep.py). openpilot additionally engages only after a
fresh pandaStates confirms the panda's grant, so the only disagreement left is 'panda granted, openpilot stayed off'.
"""

PCM_STANDSTILL_HOLD = 7

# windows in 0x361 samples (~15.5 Hz, 64.5 ms). Logged RES exits: first RES-high sample +10.3/+10.8/+19.9 ms after the
# exit frame, and once just before it; every RES press lasts >= 7 samples. One sample covers all four, two adds margin
# for 0x361's sampling phase. No accelerator or cruise-off exit had a RES sample within 300 ms.
RES_PRE_SAMPLES = 2
RES_POST_SAMPLES = 2
# and by time: 0x361 is exempt from the liveness check, so a stall would freeze a sample-counted window. Five PCM_CRUISE
# frames (33 Hz, 30.2 ms median over the corpus) = ~150 ms: every logged RES sample sits within one frame of its exit,
# and two 0x361 samples (<= 129 ms) always fit
RES_PCM_FRAMES = 5
RES_AGE_MAX = 255  # saturating counters, uint8 in the panda

# carstate publishes CarStateSP.brakeHoldExitGrant for this many 10 ms updates after a grant (withdrawn by any brake press):
# selfdrived reads carStateSP through a conflating SubMaster that can drop a one-update pulse. The car controller uses the
# raw one-update grant.
BRAKE_HOLD_GRANT_PUBLISH_FRAMES = 10


class BrakeHoldExitRule:
  """One instance per layer and drive. Feed every message in arrival order; each feed returns True on a GRANT."""

  def __init__(self, res_enabled: bool):
    self.res_enabled = res_enabled
    self.reset()

  def reset(self) -> None:
    # same values as toyota_init: the first PCM_CRUISE frame after an init can never be an exit, and the first 0x361
    # sample only sets the baseline (it can never be a rising edge)
    self.hold_prev = False
    self.res_prev = True
    self.res_edge_age = RES_AGE_MAX
    self.res_edge_pcm_age = RES_AGE_MAX
    self.exit_pending = 0
    self.exit_pcm_left = 0
    self.brake_pressed = False

  def brake(self, pressed: bool) -> None:
    """BRAKE_MODULE.BRAKE_PRESSED. A press cancels a pending exit (any press, however short, closes the window)."""
    self.brake_pressed = bool(pressed)
    if self.brake_pressed:
      self.exit_pending = 0

  def pcm_cruise(self, cruise_active: bool, cruise_state: int, gas_pressed: bool) -> bool:
    """PCM_CRUISE: CRUISE_ACTIVE, CRUISE_STATE and gas_pressed = (GAS_RELEASED == 0)."""
    hold = bool(cruise_active) and cruise_state == PCM_STANDSTILL_HOLD
    hold_exit = self.hold_prev and bool(cruise_active) and cruise_state != PCM_STANDSTILL_HOLD
    self.exit_pcm_left = max(self.exit_pcm_left - 1, 0)
    if not cruise_active or hold or self.exit_pcm_left == 0:
      self.exit_pending = 0

    brake_free_exit = hold_exit and not self.brake_pressed
    res_recent = self.res_enabled and self.res_edge_age < RES_PRE_SAMPLES and self.res_edge_pcm_age < RES_PCM_FRAMES
    grant = brake_free_exit and (bool(gas_pressed) or res_recent)
    if brake_free_exit and not gas_pressed and not res_recent and self.res_enabled:
      self.exit_pending = RES_POST_SAMPLES
      self.exit_pcm_left = RES_PCM_FRAMES

    self.res_edge_pcm_age = min(self.res_edge_pcm_age + 1, RES_AGE_MAX)
    self.hold_prev = hold
    return grant

  def res_sample(self, res: bool) -> bool:
    """0x361 byte0 bit5 (RES). Only fed with the RES path on."""
    if not self.res_enabled:
      return False
    res_edge = bool(res) and not self.res_prev and not self.brake_pressed
    self.res_edge_age = 0 if res_edge else min(self.res_edge_age + 1, RES_AGE_MAX)
    if res_edge:
      self.res_edge_pcm_age = 0
    self.res_prev = bool(res)

    grant = self.exit_pending > 0 and res_edge and not self.brake_pressed
    if grant:
      self.exit_pending = 0
    if self.exit_pending > 0:
      self.exit_pending -= 1
    return grant
