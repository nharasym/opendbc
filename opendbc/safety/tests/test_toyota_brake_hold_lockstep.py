#!/usr/bin/env python3
"""HL-FEAT(brake-hold): the panda's hand-back (opendbc/safety/modes/toyota.h) and its Python twin
(opendbc/sunnypilot/car/toyota/brake_hold.py, run by the Toyota carstate) must make the same decision on every frame.

1. Exhaustive single exit: every previous PCM_CRUISE frame (active x state 0-15) x every next frame (active x state 0-15)
   x accelerator x brake x RES timing (none, edge before, edge after, edge with the brake down), for the flag off, the
   accelerator path and the RES path: 49,152 sequences. The panda's "controls allowed after this message" (generic cruise
   rising edge included) must equal the Python rule's grant OR the same rising edge, message by message.
2. Random sequences at the logged rates (PCM_CRUISE 33 Hz, BRAKE_MODULE 40 Hz, 0x361 15.5 Hz) with random phase, brake
   taps, RES presses and hold exits, fed in arrival order to both.
3. The real carstate: the same frames, one per update, through a TOYOTA_HIGHLANDER_TSS2 CarInterface must raise
   CarStateSP.brakeHoldExitGrant exactly where the panda's rule granted (parse + feed + rule).
4. The real carstate with SEVERAL frames per 10 ms update, as card delivers them (review fix, panda F1): the review's
   ordering cases A-D, and random real-rate sequences with mixed packets, 0x361 stalls and frames the panda's rx checks
   drop (bad PCM_CRUISE checksum, another bus, another length): the update's grant must equal the panda's, both ways.
Invariants checked on the way: nothing grants with the flag off but the generic rising edge, a RES sample never grants
without the PCM's own exit, RES with the brake down never grants, and nothing grants while the brake is pressed.
"""
import itertools
import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarParams
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.toyota.brake_hold import BRAKE_HOLD_GRANT_PUBLISH_FRAMES, BrakeHoldExitRule, PCM_STANDSTILL_HOLD
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

DBC = "toyota_nodsu_pt_generated"
SAFETY_PARAM = 73  # EPS scale, torque (LKA), 0x226 brake: the Highlander's panda configuration
CONFIGS = {  # name: (safetyParam SP bits, CarParamsSP flags, RES path)
  "off": (0, 0, False),
  "accel": (ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD, ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD, False),
  "res": (ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES,
          ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaFlagsSP.STANDSTILL_BRAKE_HOLD_RES, True),
}
RES_MODES = ("none", "pre", "post", "pre_braked")


class Panda:
  def __init__(self):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety(DBC)
    self._cache: dict = {}

  def reset(self, param_sp: int):
    self.safety.init_tests()
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, SAFETY_PARAM)
    self.safety.set_current_safety_param_sp(0)

  def _msg(self, ev):
    if ev not in self._cache:
      kind, *v = ev
      if kind == "pcm":
        self._cache[ev] = self.packer.make_can_msg_safety("PCM_CRUISE", 0, {"CRUISE_ACTIVE": v[0], "CRUISE_STATE": v[1],
                                                                             "GAS_RELEASED": int(not v[2])})
      elif kind == "brake":
        self._cache[ev] = self.packer.make_can_msg_safety("BRAKE_MODULE", 0, {"BRAKE_PRESSED": v[0]})
      else:
        self._cache[ev] = self.packer.make_can_msg_safety("CLUTCH", 0, {"RES_BTN": v[0]})
    return self._cache[ev]

  def feed(self, ev) -> bool:
    """True when controls are allowed right after this message (controls forced off before it)."""
    self.safety.set_controls_allowed(False)
    self.safety.safety_rx_hook(self._msg(ev))
    return bool(self.safety.get_controls_allowed())


class PythonTwin:
  """The Python rule plus openpilot's own engage on a PCM cruise rising edge (car_events pcmEnable)."""

  def __init__(self, res_path: bool, enabled: bool):
    self.rule = BrakeHoldExitRule(res_path)
    self.enabled = enabled
    self.active_prev = False

  def feed(self, ev) -> tuple[bool, bool]:
    """(allowed after this message, the rule's own grant)"""
    kind, *v = ev
    grant = False
    edge = False
    if kind == "pcm":
      edge = bool(v[0]) and not self.active_prev
      self.active_prev = bool(v[0])
      if self.enabled:
        grant = self.rule.pcm_cruise(bool(v[0]), v[1], bool(v[2]))
    elif kind == "brake":
      if self.enabled:
        self.rule.brake(bool(v[0]))
    elif self.enabled:
      grant = self.rule.res_sample(bool(v[0]))
    return edge or grant, grant


def single_exit_sequence(prev_active, prev_state, active, state, gas, brake, res_mode):
  seq = [("res", 0), ("brake", int(res_mode == "pre_braked") or brake), ("pcm", prev_active, prev_state, 0)]
  if res_mode in ("pre", "pre_braked"):
    seq.append(("res", 1))
  if res_mode == "pre_braked":
    seq.append(("brake", brake))
  seq.append(("pcm", active, state, gas))
  if res_mode == "post":
    seq.append(("res", 1))
  return seq


def random_sequence(rng: random.Random, duration_s: float = 6.0) -> list:
  """Messages in arrival order at the logged rates with random phase. The PCM walks through the hold states the logs
  show (8 -> 11 -> 7 on a brake, 7 -> 11 -> 8 on an exit, cruise off now and then); the driver brakes, taps, presses RES
  and the accelerator at random."""
  t_pcm, t_brake, t_res = (rng.uniform(0, p) for p in (0.030, 0.025, 0.0645))
  t = 0.0
  pcm_state, active, gas, brake, res = 8, 1, 0, 0, 0
  out = []
  while t < duration_s:
    nxt = min(t_pcm, t_brake, t_res)
    t = nxt
    # the driver
    r = rng.random()
    if r < 0.02:
      brake = 1 - brake
    elif r < 0.035:
      gas = 1 - gas
    elif r < 0.05:
      res = 1 - res
    # the PCM
    r = rng.random()
    if active and pcm_state == 8 and brake and r < 0.3:
      pcm_state = 11
    elif pcm_state == 11 and r < 0.5:
      pcm_state = rng.choice((7, 8))
    elif active and pcm_state == 7 and not brake and (gas or res or r < 0.01) and r < 0.4:
      pcm_state = 11 if rng.random() < 0.8 else 8
    elif r < 0.004:
      active, pcm_state = (0, 0) if active else (1, 8)
    elif r < 0.006:
      pcm_state = rng.randrange(16)
    if nxt == t_pcm:
      out.append(("pcm", active, pcm_state, gas))
      t_pcm += 0.030 + rng.uniform(-0.003, 0.003)
    elif nxt == t_brake:
      out.append(("brake", brake))
      t_brake += 0.025 + rng.uniform(-0.002, 0.002)
    else:
      out.append(("res", res))
      t_res += 0.0645 + rng.uniform(-0.006, 0.010)
  return out


class TestToyotaBrakeHoldLockstep(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.panda = Panda()

  def _run(self, config: str, seq: list) -> list[bool]:
    param_sp, _, res_path = CONFIGS[config]
    self.panda.reset(param_sp)
    twin = PythonTwin(res_path, config != "off")
    grants = []
    for i, ev in enumerate(seq):
      allowed_panda = self.panda.feed(ev)
      allowed_py, grant = twin.feed(ev)
      if allowed_panda != allowed_py:
        self.fail(f"{config}: panda {allowed_panda} python {allowed_py} at #{i} {ev} in {seq}")
      grants.append(grant)
      if grant:
        # invariants, whatever the sequence
        self.assertNotEqual(config, "off")
        self.assertFalse(twin.rule.brake_pressed, f"grant with the brake down: {seq[:i + 1]}")
        if ev[0] == "res":
          self.assertTrue(res_path)
          pcm_frames = [e for e in seq[:i] if e[0] == "pcm"]
          self.assertTrue(pcm_frames and pcm_frames[-1][1] and pcm_frames[-1][2] != PCM_STANDSTILL_HOLD,
                          f"RES granted without the PCM's own exit: {seq[:i + 1]}")
    return grants

  def test_exhaustive_single_exit(self):
    n = 0
    grants = {c: 0 for c in CONFIGS}
    for config in CONFIGS:
      for prev_active, prev_state, active, state, gas, brake, res_mode in itertools.product(
          (0, 1), range(16), (0, 1), range(16), (0, 1), (0, 1), RES_MODES):
        seq = single_exit_sequence(prev_active, prev_state, active, state, gas, brake, res_mode)
        got = any(self._run(config, seq))
        expected = (config != "off" and prev_active and prev_state == 7 and active and state != 7 and not brake and
                    (gas or (CONFIGS[config][2] and res_mode in ("pre", "post"))))
        self.assertEqual(bool(expected), got, (config, prev_active, prev_state, active, state, gas, brake, res_mode))
        grants[config] += got
        n += 1
    self.assertEqual(3 * 2 * 16 * 2 * 16 * 2 * 2 * 4, n)
    # 15 exit states x (gas) for accel; x (gas or RES pre/post) for res
    self.assertEqual(0, grants["off"])
    self.assertEqual(15 * 4, grants["accel"])     # gas=1, brake=0, any RES mode
    self.assertEqual(15 * (4 + 2), grants["res"])  # + RES pre/post without gas

  def test_random_sequences(self):
    rng = random.Random(20261207)
    totals = {c: 0 for c in CONFIGS}
    for _ in range(300):
      seq = random_sequence(rng)
      for config in CONFIGS:
        totals[config] += sum(self._run(config, seq))
    # the generator must actually exercise the rule
    self.assertEqual(0, totals["off"])
    self.assertGreater(totals["accel"], 20)
    self.assertGreater(totals["res"], totals["accel"])


class TestToyotaBrakeHoldCarState(unittest.TestCase):
  """The real Highlander carstate (CarInterface.update -> brake_hold_feed -> update_brake_hold) against the panda, one frame
  per 10 ms update."""

  @classmethod
  def setUpClass(cls):
    cls.panda = Panda()
    cls.packer = CANPacker(DBC)
    cls.cis = cls.make_interfaces()

  @staticmethod
  def make_interfaces() -> dict:
    cis = {}
    for config, (_, flags_sp, _) in CONFIGS.items():
      CarInterface = interfaces["TOYOTA_HIGHLANDER_TSS2"]
      fingerprint = {i: {} for i in range(7)}
      CP = CarInterface.get_params("TOYOTA_HIGHLANDER_TSS2", fingerprint, [], alpha_long=True, is_release=False, docs=False)
      CP_SP = CarInterface.get_params_sp(CP, "TOYOTA_HIGHLANDER_TSS2", fingerprint, [], alpha_long=True, is_release_sp=False,
                                         docs=False)
      CP_SP.flags |= int(flags_sp)
      cis[config] = CarInterface(CP, CP_SP)
    return cis

  def _frame(self, ev):
    kind, *v = ev
    if kind == "pcm":
      return self.packer.make_can_msg("PCM_CRUISE", 0, {"CRUISE_ACTIVE": v[0], "CRUISE_STATE": v[1], "GAS_RELEASED": int(not v[2])})
    if kind == "brake":
      return self.packer.make_can_msg("BRAKE_MODULE", 0, {"BRAKE_PRESSED": v[0]})
    return self.packer.make_can_msg("CLUTCH", 0, {"RES_BTN": v[0]})

  def _run(self, config: str, seq: list):
    param_sp, _, res_path = CONFIGS[config]
    CI = self.cis[config]
    CI.CS.brake_hold_rule.reset()
    CI.CS.brake_hold_frames_grant = False
    self.panda.reset(param_sp)
    CI.CS.brake_hold_grant_publish = 0
    twin = PythonTwin(res_path, config != "off")
    publish = 0
    t = 0
    for i, ev in enumerate(seq):
      t += 10_000_000
      self.panda.feed(ev)
      _, grant = twin.feed(ev)
      CS, CS_SP = CI.update([(t, [self._frame(ev)])])
      self.assertIsInstance(CS_SP, structs.CarStateSP)
      self.assertEqual(grant, CI.CS.brake_hold_grant, f"{config} #{i} {ev} in {seq}")
      # published for BRAKE_HOLD_GRANT_PUBLISH_FRAMES updates, withdrawn by a brake press
      publish = BRAKE_HOLD_GRANT_PUBLISH_FRAMES if grant else (0 if twin.rule.brake_pressed else publish)
      self.assertEqual(publish > 0, CS_SP.brakeHoldExitGrant, f"{config} #{i} {ev} in {seq}")
      publish = max(publish - 1, 0)

  def test_carstate_single_exits(self):
    for config in CONFIGS:
      for prev_state, state, gas, brake, res_mode in itertools.product((7, 8), (0, 7, 8, 11), (0, 1), (0, 1), RES_MODES):
        self._run(config, single_exit_sequence(1, prev_state, 1, state, gas, brake, res_mode))

  def test_carstate_random_sequences(self):
    rng = random.Random(7)
    for _ in range(30):
      seq = random_sequence(rng, 4.0)
      for config in CONFIGS:
        self._run(config, seq)


if __name__ == "__main__":
  unittest.main()


# *** several frames per update (REVIEW FIXES item 4) ***

def update_sequence(rng: random.Random, duration_s: float = 6.0, noise: bool = True) -> list[list]:
  """random_sequence's driver and PCM, with arrival times, grouped into 10 ms updates (card drains the CAN socket every
  10 ms). 0x361 stalls now and then (it is liveness-exempt), and with noise, frames the panda's rx checks drop."""
  t_pcm, t_brake, t_res = (rng.uniform(0, p) for p in (0.030, 0.025, 0.0645))
  t = 0.0
  pcm_state, active, gas, brake, res = 8, 1, 0, 0, 0
  stall_until = -1.0
  timed = []
  while t < duration_s:
    nxt = min(t_pcm, t_brake, t_res)
    t = nxt
    r = rng.random()
    if r < 0.02:
      brake = 1 - brake
    elif r < 0.035:
      gas = 1 - gas
    elif r < 0.05:
      res = 1 - res
    r = rng.random()
    if active and pcm_state == 8 and brake and r < 0.3:
      pcm_state = 11
    elif pcm_state == 11 and r < 0.5:
      pcm_state = rng.choice((7, 8))
    elif active and pcm_state == 7 and not brake and (gas or res or r < 0.01) and r < 0.4:
      pcm_state = 11 if rng.random() < 0.8 else 8
    elif r < 0.004:
      active, pcm_state = (0, 0) if active else (1, 8)
    elif r < 0.006:
      pcm_state = rng.randrange(16)
    if nxt == t_pcm:
      timed.append((t, ("pcm", active, pcm_state, gas)))
      t_pcm += 0.030 + rng.uniform(-0.003, 0.003)
    elif nxt == t_brake:
      timed.append((t, ("brake", brake)))
      t_brake += 0.025 + rng.uniform(-0.002, 0.002)
    else:
      if t >= stall_until:
        timed.append((t, ("res", res)))
        if rng.random() < 0.02:
          stall_until = t + rng.uniform(0.2, 2.0)
      t_res += 0.0645 + rng.uniform(-0.006, 0.010)
    if noise and rng.random() < 0.02:
      kind = rng.choice(("pcm_bad_checksum", "pcm_bus2", "brake_bus1", "brake_short", "res_bus2", "res_short"))
      timed.append((t, (kind, rng.randrange(2), rng.choice((7, 8, 11)), rng.randrange(2))))
  updates: list[list] = [[] for _ in range(int(max(tt for tt, _ in timed) / 0.01) + 1)]
  for tt, ev in timed:
    updates[int(tt / 0.01)].append(ev)
  return updates


class TestToyotaBrakeHoldCarStateMultiFrame(unittest.TestCase):
  """The real Highlander carstate fed several frames per update in one CI.update call, against the panda fed the same
  bytes in the same order: per update, the carstate's grant must be the panda's (any rule grant not revoked by a later
  brake press in the update)."""

  @classmethod
  def setUpClass(cls):
    cls.panda = Panda()
    cls.packer = CANPacker(DBC)
    cls.cis = TestToyotaBrakeHoldCarState.make_interfaces()

  def _raw(self, ev) -> tuple[int, bytes, int]:
    kind, *v = ev
    base = kind.split("_")[0]
    if base == "pcm":
      addr, dat, bus = self.packer.make_can_msg("PCM_CRUISE", 0, {"CRUISE_ACTIVE": v[0], "CRUISE_STATE": v[1], "GAS_RELEASED": int(not v[2])})
    elif base == "brake":
      addr, dat, bus = self.packer.make_can_msg("BRAKE_MODULE", 0, {"BRAKE_PRESSED": v[0]})
    else:
      addr, dat, bus = self.packer.make_can_msg("CLUTCH", 0, {"RES_BTN": v[0]})
    if kind.endswith("bad_checksum"):
      dat = bytes(dat[:7]) + bytes([dat[7] ^ 0x5A])
    elif kind.endswith("short"):
      dat = bytes(dat[:7])
    elif "_bus" in kind:
      bus = int(kind[-1])
    return addr, bytes(dat), bus

  def _run(self, config: str, updates: list[list]) -> tuple[int, int]:
    """(updates where both granted, total frames). Fails on any update where they differ."""
    param_sp, _, _ = CONFIGS[config]
    CI = self.cis[config]
    CI.CS.brake_hold_rule.reset()
    CI.CS.brake_hold_frames_grant = False
    CI.CS.brake_hold_grant_publish = 0
    self.panda.reset(param_sp)
    active_prev = False
    both = frames = 0
    publish = 0
    t = 0
    for u, evs in enumerate(updates):
      t += 10_000_000
      raws = [self._raw(ev) for ev in evs]
      expected = False
      for ev, (addr, dat, bus) in zip(evs, raws, strict=True):
        self.panda.safety.set_controls_allowed(False)
        self.panda.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))
        allowed = bool(self.panda.safety.get_controls_allowed())
        edge = False
        if ev[0] == "pcm":
          edge = bool(ev[1]) and not active_prev
          active_prev = bool(ev[1])
        if allowed and not edge:
          expected = True
        if ev[0] == "brake" and ev[1]:
          expected = False  # a brake press after the grant revokes it (generic_rx_checks)
      frames += len(evs)
      CS, CS_SP = CI.update([(t, raws)])
      self.assertEqual(expected, CI.CS.brake_hold_grant, f"{config} update {u} {evs} after {updates[max(0, u - 6):u]}")
      self.assertNotEqual(config, "off" if expected else None)
      publish = BRAKE_HOLD_GRANT_PUBLISH_FRAMES if expected else (0 if CI.CS.brake_hold_rule.brake_pressed else publish)
      self.assertEqual(publish > 0, CS_SP.brakeHoldExitGrant, f"{config} update {u}")
      publish = max(publish - 1, 0)
      both += expected
    return both, frames

  @staticmethod
  def _hold_prefix() -> list[list]:
    # engaged at a stop, the brake, 8 -> 11 -> 7, sitting in the hold with the brake down
    ups = [[("res", 0)], [("pcm", 1, 8, 0)], [("brake", 1)], [("pcm", 1, 11, 0)], [("pcm", 1, 7, 0)]]
    return ups + [[("pcm", 1, 7, 0)], [("res", 0)], [("brake", 1)]] * 3

  def _cases(self) -> dict:
    released = self._hold_prefix() + [[("brake", 0)], [("pcm", 1, 7, 0)], [("res", 0)], [("pcm", 1, 7, 0)]]
    return {
      # the review's cases (twin_multiframe.py): the panda's arrival order decides
      "A brake release after the accelerator exit frame": ("accel", self._hold_prefix() + [[("pcm", 1, 11, 1), ("brake", 0)], [("pcm", 1, 8, 1)]], 0),
      "A2 brake release before it": ("accel", self._hold_prefix() + [[("brake", 0), ("pcm", 1, 11, 1)], [("pcm", 1, 8, 1)]], 1),
      "B third 0x361 sample after the exit": ("res", released + [[("pcm", 1, 11, 0), ("res", 0)], [("pcm", 1, 8, 0)], [("res", 0)],
                                                               [("pcm", 1, 8, 0)], [("res", 1)]], 0),
      "B2 second sample after the exit": ("res", released + [[("res", 0), ("pcm", 1, 11, 0)], [("pcm", 1, 8, 0)], [("res", 0)],
                                                           [("pcm", 1, 8, 0)], [("res", 1)]], 1),
      "C brake then RES in one update": ("res", released + [[("brake", 1), ("res", 1)], [("brake", 0)], [("pcm", 1, 11, 0)], [("res", 1)]], 0),
      # the RES edge came with the brake still up (arrival order), so it counts in the pre-exit window
      "C2 RES then brake in one update": ("res", released + [[("res", 0)], [("res", 1), ("brake", 1)], [("brake", 0)],
                                                           [("pcm", 1, 11, 0)], [("res", 1)]], 1),
      "D return to the hold, then RES, one update": ("res", released + [[("res", 0)], [("pcm", 1, 11, 0)], [("pcm", 1, 7, 0), ("res", 1)]], 0),
      "D2 RES, then the return to the hold": ("res", released + [[("res", 0)], [("pcm", 1, 11, 0)], [("res", 1), ("pcm", 1, 7, 0)]], 1),
      "grant then brake press in one update": ("accel", released + [[("pcm", 1, 11, 1), ("brake", 1)], [("pcm", 1, 8, 1)]], 0),
      "exit with a bad checksum is no exit": ("accel", released + [[("pcm_bad_checksum", 1, 11, 1)], [("pcm", 1, 7, 0)]], 0),
      "exit frame on another bus is no exit": ("accel", released + [[("pcm_bus2", 1, 11, 1)], [("pcm", 1, 7, 0)]], 0),
      "brake on another bus is ignored": ("accel", released + [[("brake_bus1", 1, 0, 0), ("pcm", 1, 11, 1)]], 1),
      "RES on another bus is ignored": ("res", released + [[("res", 0)], [("res_bus2", 1, 0, 0), ("pcm", 1, 11, 0)], [("res_short", 1, 0, 0)]], 0),
    }

  def test_ordering_cases(self):
    for name, (config, updates, grants) in self._cases().items():
      with self.subTest(name=name):
        both, _ = self._run(config, updates)
        self.assertEqual(grants, both)

  def test_random_multi_frame_updates(self):
    rng = random.Random(20261208)
    totals = {c: 0 for c in CONFIGS}
    multi = 0
    for _ in range(150):
      updates = update_sequence(rng)
      multi += sum(len(u) > 1 for u in updates)
      for config in CONFIGS:
        totals[config] += self._run(config, updates)[0]
    self.assertEqual(0, totals["off"])
    self.assertGreater(totals["accel"], 20)
    self.assertGreater(totals["res"], totals["accel"])
    self.assertGreater(multi, 10000)  # most updates hold several frames
