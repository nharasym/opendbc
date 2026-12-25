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
lockstep (tests: opendbc/safety/tests/test_toyota_brake_hold_lockstep.py). The carstate feeds the raw frames of each
update in arrival order through feed_frames(), with the panda's own filter (bus 0, length 8, PCM_CRUISE checksum), so
several frames in one 10 ms update are seen in the order the panda saw them. openpilot additionally engages only after a
fresh pandaStates confirms the panda's grant.
"""

from opendbc.car.toyota.values import ToyotaFlags, ToyotaSafetyFlags
from opendbc.sunnypilot.car.toyota.angle_steer import angle_steer_car  # HL-FEAT(angle-steer)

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

# the frames the panda's rx hook reads for the rule (toyota.h): all on bus 0 with length 8, the PCM_CRUISE checksum checked
# (BRAKE_MODULE at 0x226: the car start never sets the flag on an ALT_BRAKE (0x224) car, all of them pre-TSS2)
PCM_CRUISE_ADDR = 0x1D2
BRAKE_MODULE_ADDR = 0x226
RES_ADDR = 0x361  # DBC name CLUTCH: RES = byte0 bit5
RULE_BUS = 0
RULE_LEN = 8

# carstate publishes CarStateSP.brakeHoldExitGrant for this many 10 ms updates after a grant (withdrawn by any brake press):
# selfdrived reads carStateSP through a conflating SubMaster that can drop a one-update pulse. The car controller uses the
# raw one-update grant.
BRAKE_HOLD_GRANT_PUBLISH_FRAMES = 10

# after the PCM leaves its hold without a grant on the exit frame, the car controller and selfdrived both wait this many
# 10 ms frames for a late one (the RES pending path: the panda grants on a 0x361 sample up to RES_PCM_FRAMES PCM_CRUISE
# frames after the exit, <= ~16 frames with 0x1D2 jitter). Equal to the car controller's CRUISE_CANCEL_DELAY_FRAMES, so the
# wait never delays today's cancel, which counts from the exit.
BRAKE_HOLD_GRANT_WAIT_FRAMES = 20


def plain_torque_rx_set(CP) -> bool:
  """The panda's plain torque (LKA) RX set with 0x226 brake and PCM_CRUISE_2: no LTA, no alt brake, no DSU-less car.
  Read by the car start (dataclass or capnp CarParams). (HL-FEAT(angle-steer): res_hand_back_supported's rule until the
  Highlander steered by angle got an RX set with the 0x361 check of its own; the dash number still needs this one.)"""
  safety_param = CP.safetyConfigs[0].safetyParam if len(CP.safetyConfigs) else 0
  return not (safety_param & (ToyotaSafetyFlags.LTA | ToyotaSafetyFlags.ALT_BRAKE) or CP.flags & ToyotaFlags.UNSUPPORTED_DSU)


def res_hand_back_supported(CP) -> bool:
  """The RES path needs a panda RX set that carries the 0x361 check: the plain torque set, or, HL-FEAT(angle-steer), the
  LTA set of the Highlander that the ToyotaAngleSteering switch steers by angle (toyota.h has the 0x361 variant of that
  one too). Every other LTA car, alt brake and DSU-less cars have none. Read by the car start and by openpilot's hold
  cue (dataclass or capnp CarParams)."""
  return plain_torque_rx_set(CP) or angle_steer_car(CP)


def toyota_checksum_valid(address: int, dat: bytes) -> bool:
  """toyota_compute_checksum == toyota_get_checksum in the panda: address bytes + length + data bytes but the last."""
  return ((address & 0xFF) + (address >> 8) + len(dat) + sum(dat[:-1])) & 0xFF == dat[-1]


class BrakeHoldExitRule:
  """One instance per layer and drive. Feed every message in arrival order; each feed returns True on a GRANT."""

  def __init__(self, res_enabled: bool):
    self.res_enabled = res_enabled
    self.reset()

  def feed_frames(self, can_packets) -> bool:
    """Every frame of one update, [(nanos, [(address, dat, src), ...]), ...], in arrival order: the panda's rx hook sees
    them one by one in that order, so the rule does too. Frames the panda's rx checks would drop (another bus, another
    length, a bad PCM_CRUISE checksum) are skipped. True if a frame granted and no brake press followed it in this update
    (the panda's grant would already be revoked again)."""
    grant = False
    for _, frames in can_packets:
      for address, dat, src in frames:
        if src != RULE_BUS or len(dat) != RULE_LEN:
          continue
        if address == PCM_CRUISE_ADDR:
          if toyota_checksum_valid(address, dat):
            # CRUISE_ACTIVE byte0 bit5, GAS_RELEASED byte0 bit4, CRUISE_STATE 55|4
            grant = self.pcm_cruise(bool(dat[0] & 0x20), dat[6] >> 4, not dat[0] & 0x10) or grant
        elif address == BRAKE_MODULE_ADDR:
          self.brake(bool(dat[4] & 0x20))  # BRAKE_PRESSED, bit 37
          grant = grant and not self.brake_pressed
        elif address == RES_ADDR and self.res_enabled:
          grant = self.res_sample(bool(dat[0] & 0x20)) or grant
    return grant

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
