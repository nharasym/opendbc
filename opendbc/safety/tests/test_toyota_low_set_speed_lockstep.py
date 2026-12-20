#!/usr/bin/env python3
"""HL-FEAT(low-set-speed): the comma's number on the dash must be the same frame on both sides. Python builds it
(opendbc/sunnypilot/car/toyota/low_set_speed.py: dash_number_shown and dash_frame, the rule's dash_show, and the car
controller's send every DASH_SEND_EVERY frames) and the panda (opendbc/safety/modes/toyota.h) allows the car's latest 0x399
frame back with only byte3 lowered, DASH_SENDS_PER_FRAME times per frame of the car's.

1. Every frame: for car frames with every state, random other bytes and numbers, and every low speed, the panda allows
   every frame Python builds. The panda is the wider of the two (it does not read the state): what it allows beyond Python
   is only a lower number in a frame the car sent.
2. Every bit: all single-bit changes of a built frame are refused, but those to another number from 1 to the car's own.
3. The cadence: the rule next to the panda at several rates of the car's 0x399, with the car controller's 20 Hz sends.
   Every send is allowed, and when the car's frames stop, Python stops (after DASH_FRAME_MAX_AGE) before the panda's count
   runs out.
4. The real car: a TOYOTA_HIGHLANDER_TSS2 CarInterface with the dash switch on at car start, and a panda set up with the
   safetyParam that car start asked for. Every frame of the car goes to both in the same update, and every 0x399 frame
   the car controller makes goes to the panda at once. CarControl says what the panda allowed CC_LAG updates earlier (on
   the car it comes back through selfdrived and controlsd), so it is the car controller's own reading of the car's frames
   that has to hold a send back in time. While the car drives on undisturbed every send goes out. With the cruise going
   off (cancel), the accelerator, a brake, a stop, the driver's lever, the car's own frame saying armed or main off or
   going silent, in random order and timing, the panda refuses nothing the car controller makes. The brake is the edge
   to watch: the panda ends controls on the brake press itself and the cruise computer reports the cruise off a little
   later, so without the car controller's own brake check (it reads the same BRAKE_MODULE frame) about one brake in three
   had a send refused (pandaStates.safetyTxBlocked; nothing else follows).
"""
import random
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarParams
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.safety.tests.common import CANPackerSafety, state_buffer
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.interfaces import setup_interfaces
from opendbc.sunnypilot.car.toyota import low_set_speed as lss
from opendbc.sunnypilot.car.toyota.low_set_speed import LowSetSpeed, dash_frame, dash_number_shown
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

CAR = "TOYOTA_HIGHLANDER_TSS2"
SAFETY_DBC = "toyota_nodsu_pt_generated"
SAFETY_PARAM = 73  # EPS scale, torque (LKA), 0x226 brake: the Highlander's panda configuration
DASH_SPEED = ToyotaSafetyFlagsSP.DASH_SPEED
BRAKE_HOLD = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES
SM_PERIOD = 102.5  # carstate updates between two 0x399 frames of the car's (1.02-1.03 s in the logs)
LEVER_PERIOD = 6.4514  # carstate updates between two 0x361 frames of the car's (15.5 Hz)
CC_LAG = 3  # carstate updates by which CarControl trails what the panda allows (selfdrived -> controlsd -> card)


def sm(number=25, main=True, state=6, lines=3, rest=bytes(4)) -> bytes:
  """A 0x399 frame of the car's: byte0 bit4 main on, byte1 the state and distance lines, byte3 the number."""
  return bytes((0x10 if main else 0, state | (lines << 5), 0, number)) + rest


def lever(active=True, minus=False, plus=False) -> bytes:
  return bytes((0x84 | (0x02 if active else 0) | (0x10 if minus else 0) | (0x20 if plus else 0), 0x2A, 0, 0, 0x56, 28, 27, 0x64))


class Panda:
  def __init__(self, param_sp: int = DASH_SPEED, param: int = SAFETY_PARAM):
    self.safety = libsafety_py.libsafety
    self.packer = CANPackerSafety(SAFETY_DBC)
    self.safety.init_tests()
    self.safety.set_current_safety_param_sp(param_sp)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, param)
    self.safety.set_current_safety_param_sp(0)

  def rx(self, addr: int, dat: bytes, bus: int = 0) -> None:
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def rx_msg(self, name: str, values: dict) -> None:
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety(name, 0, values))

  def tx_dash(self, dat: bytes) -> bool:
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(lss.SM_ADDR, lss.SM_BUS, dat)))

  def ready(self) -> None:
    """openpilot engaged: moving, the cruise active, accelerator and brake up."""
    self.rx_msg("WHEEL_SPEEDS", {f"WHEEL_SPEED_{w}": 20. for w in ("FR", "FL", "RR", "RL")})
    self.rx_msg("BRAKE_MODULE", {"BRAKE_PRESSED": 0})
    self.rx_msg("PCM_CRUISE", {"CRUISE_ACTIVE": 1, "CRUISE_STATE": 8, "GAS_RELEASED": 1})
    assert self.safety.get_controls_allowed() and self.safety.get_vehicle_moving()

  def sound(self) -> bool:
    """Both redundant copies agree."""
    return not self.safety.safety_redundancy_fault and state_buffer("safety_a")[:] == state_buffer("safety_b")[:]


class TestFrameLockstep(unittest.TestCase):
  def setUp(self):
    self.panda = Panda()
    self.panda.ready()

  def test_constants(self):
    self.assertEqual((0x399, 0, 8, 3), (lss.SM_ADDR, lss.SM_BUS, lss.SM_LEN, lss.SM_SPEED_BYTE))
    self.assertEqual(0x40, DASH_SPEED)
    self.assertEqual(30, lss.DASH_SENDS_PER_FRAME)  # toyota.h TOYOTA_DASH_SENDS_PER_FRAME
    # Python stops on a frame older than DASH_FRAME_MAX_AGE, before the panda's sends for it run out
    self.assertLess(lss.DASH_FRAME_MAX_AGE // lss.DASH_SEND_EVERY + 1, lss.DASH_SENDS_PER_FRAME)

  def test_the_panda_allows_every_frame_python_builds(self):
    rng = random.Random(0x399)
    built_count = 0
    for state in range(16):
      for main in (False, True):
        for _ in range(4):
          byte0 = rng.randrange(256) | 0x10 if main else rng.randrange(256) & 0xEF
          car = bytes((byte0, (rng.randrange(16) << 4) | state, rng.randrange(256), rng.randrange(256))) + rng.randbytes(4)
          for low in range(0, 132, 3):
            built = dash_frame(car, dash_number_shown(car, low))
            if built is None:
              continue
            built_count += 1
            self.panda.rx(lss.SM_ADDR, car)  # a fresh count for each try
            self.assertTrue(self.panda.tx_dash(built), (car.hex(), low))
            self.assertEqual(car[:3] + car[4:], built[:3] + built[4:])
            self.assertTrue(1 <= built[3] <= car[3])
    self.assertGreater(built_count, 100)
    self.assertTrue(self.panda.sound())

  def test_python_builds_only_in_the_active_states_with_main_on(self):
    for state in range(16):
      for main in (False, True):
        car = sm(40, main, state)
        self.assertEqual(14 if main and state in (5, 6, 10, 11) else 0, dash_number_shown(car, 14), (state, main))

  def test_what_the_panda_allows_beyond_python_is_a_lower_number_in_the_cars_frame(self):
    rng = random.Random(9)
    for _ in range(40):
      car = rng.randbytes(8)
      for number in range(256):
        self.panda.rx(lss.SM_ADDR, car)
        sent = car[:3] + bytes((number,)) + car[4:]
        self.assertEqual(1 <= number <= car[3], self.panda.tx_dash(sent), (car.hex(), number))
    self.assertTrue(self.panda.sound())

  def test_every_single_bit_change_is_refused_but_a_number_still_in_range(self):
    rng = random.Random(7)
    for _ in range(40):
      car = sm(rng.randrange(19, 130), state=rng.choice((5, 6)), lines=rng.randrange(4), rest=rng.randbytes(4))
      built = dash_frame(car, dash_number_shown(car, rng.randrange(5, car[3])))
      for bit in range(64):
        changed = bytearray(built)
        changed[bit // 8] ^= 1 << (bit % 8)
        allowed = bit // 8 == lss.SM_SPEED_BYTE and 1 <= changed[3] <= car[3]
        self.panda.rx(lss.SM_ADDR, car)
        self.assertEqual(allowed, self.panda.tx_dash(bytes(changed)), (car.hex(), bit))
      self.assertTrue(self.panda.tx_dash(built), car.hex())
    self.assertTrue(self.panda.sound())

  def test_python_never_builds_on_a_frame_the_panda_did_not_get(self):
    # another bus, another length, the comma's own echo: neither side keeps it
    rule = LowSetSpeed(5, True)
    rule.feed_frames([(0, [(lss.SM_ADDR, sm(), 2), (lss.SM_ADDR, sm(), 128), (lss.SM_ADDR, sm()[:7], 0)])])
    rule.update(True, True, 8, 18, 9., False, False)
    self.assertEqual(b"", rule.sm_frame)
    self.assertIsNone(rule.dash_frame)
    self.panda.rx(lss.SM_ADDR, sm(), 2)
    self.panda.rx(lss.SM_ADDR, sm()[:7], 0)
    self.assertFalse(self.panda.tx_dash(dash_frame(sm(), 14)))
    self.assertTrue(self.panda.sound())


class TestCadenceLockstep(unittest.TestCase):
  """The rule itself next to the panda: the car's frames to both, the 20 Hz sends of the rule's frame to the panda."""

  def _run(self, sm_period: float, stop_at: int | None = None, numbers=None):
    panda = Panda()
    panda.ready()
    rule = LowSetSpeed(5, True)
    dash = 18
    asked = allowed = per_frame = most_per_frame = 0
    next_sm = next_lever = 0.
    last_frame = last_send = 0
    for now in range(3000):
      # three "-" clicks on the car's 18 (17, 16, 15), then the car's number moves on now and then
      minus = any(60 + 90 * k <= now < 105 + 90 * k for k in range(3))
      if numbers is not None and now and now % 400 == 0:
        dash = numbers[(now // 400) % len(numbers)]
      frames = []
      if now >= next_lever:
        next_lever += LEVER_PERIOD
        frames.append((lss.LEVER_ADDR, lever(minus=minus), lss.LEVER_BUS))
      if now >= next_sm and (stop_at is None or now < stop_at):
        next_sm += sm_period
        frames.append((lss.SM_ADDR, sm(dash), lss.SM_BUS))
        most_per_frame, per_frame, last_frame = max(most_per_frame, per_frame), 0, now
      for addr, dat, bus in frames:
        panda.rx(addr, dat, bus)
      rule.feed_frames([(now, frames)] if frames else [])
      rule.update(True, True, 8, dash, 9., False, False)
      if now % lss.DASH_SEND_EVERY == 0 and rule.dash_frame is not None:
        asked += 1
        ok = panda.tx_dash(rule.dash_frame)
        allowed += ok
        per_frame += ok
        last_send = now
    self.assertTrue(panda.sound())
    return rule, asked, allowed, max(most_per_frame, per_frame), last_send - last_frame

  def test_every_send_is_allowed_at_the_cars_rate(self):
    rule, asked, allowed, most, _ = self._run(SM_PERIOD)
    self.assertEqual((15, True), (rule.target, rule.active))
    self.assertGreater(asked, 500)
    self.assertEqual(asked, allowed)
    self.assertLessEqual(most, 21)

  def test_every_send_is_allowed_at_other_rates(self):
    for period in (20., 50., 99., 100.5, 105., 110., 119., 120.):
      _, asked, allowed, most, _ = self._run(period)
      self.assertGreater(asked, 300, period)
      self.assertEqual(asked, allowed, period)
      self.assertLessEqual(most, lss.DASH_SENDS_PER_FRAME, period)

  def test_the_cars_number_moving(self):
    _, asked, allowed, _, _ = self._run(SM_PERIOD, numbers=(19, 22, 30, 18, 25))
    self.assertGreater(asked, 300)
    self.assertEqual(asked, allowed)

  def test_python_stops_before_the_panda_when_the_cars_frames_stop(self):
    _, asked, allowed, _, last_send_after_frame = self._run(SM_PERIOD, stop_at=1500)
    self.assertEqual(asked, allowed)
    self.assertLessEqual(last_send_after_frame, lss.DASH_FRAME_MAX_AGE)


class Car:
  """The real car interface with the dash switch on, and the panda car start asked for: every frame goes to both."""

  def __init__(self, brake_hold: bool):
    CarInterface = interfaces[CAR]
    CP = CarInterface.get_params(CAR, {i: {} for i in range(7)}, [], alpha_long=True, is_release=False, docs=False)
    CP.flags |= ToyotaFlags.HYBRID.value
    CP_SP = CarInterface.get_params_sp(CP, CAR, {i: {} for i in range(7)}, [], alpha_long=True, is_release_sp=False, docs=False)
    params = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedDash": True,
              "ToyotaStandstillBrakeHold": brake_hold}
    setup_interfaces(CarInterface, CP, CP_SP, [{k: v} for k, v in params.items()])
    self.CP, self.CP_SP = CP, CP_SP
    self.CI = CarInterface(CP, CP_SP)
    self.CI.update([])
    self.panda = Panda(CP_SP.safetyParam, CP.safetyConfigs[0].safetyParam)
    self.packer = CANPacker(DBC[CAR][Bus.pt])
    self.CC_SP = structs.CarControlSP()
    self.rule = self.CI.CS.low_set_speed

    self.now = 0
    self.next_lever = self.next_sm = 0.
    self.sm_on = True
    self.sm_state = None  # None: as the cruise is (6 active, 2 armed)
    self.sm_last = b""
    self.active, self.state, self.gas, self.brake, self.kph, self.dash = False, 0, False, False, 20., 18
    self.minus = self.plus = False
    self.sent = self.refused = 0
    self.allowed = [False] * CC_LAG  # whether the panda allowed controls in the last updates, oldest first

  def sm_frame(self) -> bytes:
    state = self.sm_state if self.sm_state is not None else 6 if self.active else 2
    return sm(self.dash, True, state)

  def step(self, n=1) -> None:
    pack = self.packer.make_can_msg
    for _ in range(n):
      frames = []
      if self.now % 3 == 0:
        frames += [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": self.active, "CRUISE_STATE": self.state, "GAS_RELEASED": not self.gas}),
                   pack("BRAKE_MODULE", 0, {"BRAKE_PRESSED": self.brake}),
                   pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.kph for w in ("FL", "FR", "RL", "RR")})]
      if self.now % 10 == 0:
        frames += [pack("PCM_CRUISE_2", 0, {"MAIN_ON": 1, "SET_SPEED": 28}), pack("BODY_CONTROL_STATE_2", 0, {"UNITS": 3})]
      if self.now >= self.next_lever:
        self.next_lever = max(self.next_lever + LEVER_PERIOD, self.now)
        frames.append((lss.LEVER_ADDR, lever(self.active, self.minus, self.plus), 0))
      frame = self.sm_frame()
      if self.sm_on and (self.now >= self.next_sm or frame != self.sm_last):
        self.next_sm = self.now + SM_PERIOD
        self.sm_last = frame
        frames.append((lss.SM_ADDR, frame, 0))
      for addr, dat, bus in frames:
        self.panda.rx(addr, dat, bus)
      _, cs_sp = self.CI.update([(self.now * 10_000_000, frames)])

      # CarControl is older than what the panda knows (selfdrived -> controlsd -> card): for CC_LAG updates after the panda
      # stopped allowing, only the car controller's own reading of the car's frames holds a send back
      self.allowed.append(bool(self.panda.safety.get_controls_allowed()))
      CC = structs.CarControl()
      CC.enabled = CC.longActive = self.allowed.pop(0)
      _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now * 10_000_000)
      for addr, dat, bus in msgs:
        assert addr != lss.LEVER_ADDR
        if addr == lss.SM_ADDR:
          assert bus == lss.SM_BUS and bytes(dat)[3] == cs_sp.cruiseLowDash, (bytes(dat).hex(), cs_sp.cruiseLowDash)
          ok = self.panda.tx_dash(bytes(dat))
          self.sent += ok
          self.refused += not ok
      self.now += 1

  def click(self, name: str, dash=None) -> None:
    setattr(self, name, True)
    self.step(13)
    if dash is not None:
      self.dash = dash
    self.step(32)
    setattr(self, name, False)
    self.step(20)

  def to_a_number(self) -> None:
    """Engage, three "-" clicks on the car's 18 (15), then two "+" clicks the car takes (17 under 20)."""
    self.step(40)
    self.active, self.state = True, 8
    self.step(60)
    for _ in range(3):
      self.click("minus")
    for dash in (19, 20):
      self.click("plus", dash)
    assert self.rule.target == 17 and self.rule.active, self.rule.target


class TestRealCarLockstep(unittest.TestCase):
  def test_car_start_asks_the_panda_for_it(self):
    for brake_hold in (False, True):
      car = Car(brake_hold)
      self.assertTrue(car.CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED_DASH)
      self.assertEqual(DASH_SPEED | (BRAKE_HOLD if brake_hold else 0), car.CP_SP.safetyParam)
      self.assertEqual(SAFETY_PARAM, car.CP.safetyConfigs[0].safetyParam)
      self.assertTrue(car.panda.safety.safety_a.setup.toyota_dash_speed)

  def test_every_send_goes_out_while_the_car_drives_on(self):
    for brake_hold in (False, True):
      car = Car(brake_hold)
      car.to_a_number()
      car.step(1000)
      for dash in (21, 22, 23):  # past 18: the number goes with it
        car.click("plus", dash)
      self.assertEqual((20, True), (car.rule.target, car.rule.active))
      self.assertGreater(car.sent, 250)
      self.assertEqual(0, car.refused)
      self.assertTrue(car.panda.sound())

  def test_nothing_is_refused_but_at_a_brake(self):
    disturbances = ("cancel", "gas", "stop", "armed", "silence", "main_state", "plus", "minus", "brake")
    rng = random.Random(93)
    total = 0
    for n in range(72):
      car = Car(brake_hold=bool(n % 2))
      car.to_a_number()
      car.step(rng.randrange(0, 120))
      what = disturbances[n % len(disturbances)]
      if what == "cancel":
        car.active, car.state = False, 0
      elif what == "gas":
        car.gas = True
      elif what == "stop":
        car.kph = 0.
      elif what == "armed":
        car.sm_state = 2  # the car's frame says armed with the cruise still on, for whatever reason
      elif what == "silence":
        car.sm_on = False
      elif what == "main_state":
        car.sm_state = 0
      elif what in ("plus", "minus"):
        setattr(car, what, True)
      else:
        car.brake = True  # the panda ends controls now; the cruise computer reports the cruise off a little later
        car.step(rng.randrange(1, 6))
        car.active, car.state = False, 0
      car.step(rng.randrange(20, 300))
      car.brake = car.gas = car.minus = car.plus = False
      car.sm_on, car.sm_state, car.kph = True, None, 20.
      if what in ("cancel", "brake"):
        car.step(30)
        car.plus = True  # RES: back on, with the number
        car.step(20)
        car.active, car.state = True, 8
        car.step(30)
        car.plus = False
      car.step(300)
      self.assertEqual(0, car.refused, (n, what))
      self.assertTrue(car.panda.sound(), (n, what))
      self.assertTrue(car.rule.active, (n, what, car.rule.target))
      total += car.sent
    self.assertGreater(total, 5000)


if __name__ == "__main__":
  unittest.main()
