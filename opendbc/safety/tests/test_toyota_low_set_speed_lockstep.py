#!/usr/bin/env python3
"""HL-FEAT(low-set-speed): the comma's own "-" press must be the same frame on both sides. Python builds it
(opendbc/sunnypilot/car/toyota/low_set_speed.py: minus_frame, and the rule's three sends per frame of the car) and the panda
(opendbc/safety/modes/toyota.h) allows the car's latest 0x361 frame back with only SET/"-" added.

1. Every frame: for every byte0 of the car's frame with random other bytes, the panda allows exactly what minus_frame()
   builds, and nothing where it builds nothing.
2. Every bit: all 64 single-bit changes of an allowed frame are refused.
3. The cadence: the rule run through a "+" click with the car's frames going to both sides at several rates. Every send
   the rule asks for is allowed, and the panda allows no fourth one for the same frame.
4. The real car: a TOYOTA_HIGHLANDER_TSS2 CarInterface with the experiment switched on at car start, and a panda set up
   with the safetyParam that car start asked for. Every frame of the car goes to both in the same update, and every 0x361
   frame the car controller makes goes to the panda at once. CarControl says what the panda allowed CC_LAG updates
   earlier (on the car it comes back through selfdrived and controlsd), so it is the car controller's own reading of the
   car's frames that has to hold a send back in time. While the car drives on undisturbed the press goes out whole. With
   the brake, the accelerator, the cruise going off, a stop, the driver's own lever or the car's frames going silent in
   the middle of it, in random order and timing, the panda refuses nothing the car controller makes. And once the three
   sends for a frame are used, the panda is asked for one more in every update until the car's next frame: it allows
   none, whatever else it has received since.
   That holds with the same frames known to both sides and CarControl no more than CC_LAG updates old. On the car the
   car controller's view is a little older than the panda's: it reads the bus once per update, and its sends take time
   to reach the panda. A brake, accelerator, cancel or stop that begins during the press can then get a send refused,
   and so can a brake let go again before CarControl has caught up. The panda does not send it and counts it
   (pandaStates.safetyTxBlocked); nothing else follows.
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
from opendbc.sunnypilot.car.toyota.low_set_speed import LowSetSpeed, MinusPress, minus_frame
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP, ToyotaSafetyFlagsSP

CAR = "TOYOTA_HIGHLANDER_TSS2"
SAFETY_DBC = "toyota_nodsu_pt_generated"
SAFETY_PARAM = 73  # EPS scale, torque (LKA), 0x226 brake: the Highlander's panda configuration
LEVER_MINUS = ToyotaSafetyFlagsSP.LEVER_MINUS
BRAKE_HOLD = ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD | ToyotaSafetyFlagsSP.STANDSTILL_BRAKE_HOLD_RES
TAIL = bytes((0x2A, 0x00, 0x00, 0x56, 28, 27, 0x64))
LEVER_PERIOD = 6.4514  # carstate updates between two 0x361 frames of the car (15.5 Hz)
CC_LAG = 3  # carstate updates by which CarControl trails what the panda allows (selfdrived -> controlsd -> card)


def lever(main=True, active=True, minus=False, plus=False, tail=TAIL) -> bytes:
  return bytes((0x80 | (0x04 if main else 0) | (0x02 if active else 0) | (0x10 if minus else 0) | (0x20 if plus else 0),)) + tail


class Panda:
  def __init__(self, param_sp: int = LEVER_MINUS, param: int = SAFETY_PARAM):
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

  def tx_lever(self, dat: bytes) -> bool:
    return bool(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(lss.LEVER_ADDR, lss.LEVER_BUS, dat)))

  def ready(self) -> None:
    """openpilot engaged and holding the speed: moving, the cruise active, accelerator and brake up."""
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
    self.assertEqual((0x361, 0, 8), (lss.LEVER_ADDR, lss.LEVER_BUS, lss.LEVER_LEN))
    self.assertEqual((0x86, 0x96, 0x10, 0x20), (lss.LEVER_IDLE, lss.LEVER_IDLE_MINUS, lss.LEVER_MINUS, lss.LEVER_PLUS))
    self.assertEqual(0x40, LEVER_MINUS)

  def test_the_panda_allows_exactly_what_python_builds(self):
    rng = random.Random(0x361)
    built_count = 0
    for byte0 in range(256):
      for _ in range(6):
        tail = bytes(rng.randrange(256) for _ in range(7))
        frame = bytes((byte0,)) + tail
        built = minus_frame(frame)
        built_count += built is not None
        self.panda.rx(lss.LEVER_ADDR, frame)
        tries = {frame, bytes((byte0 | 0x10,)) + tail, bytes((byte0 & 0xEF,)) + tail, bytes((0x96,)) + tail, bytes((0x86,)) + tail}
        for sent in sorted(tries):
          self.assertEqual(sent == built, self.panda.tx_lever(sent), (frame.hex(), sent.hex()))
    self.assertEqual(6, built_count)  # only for byte0 0x86
    self.assertTrue(self.panda.sound())

  def test_every_single_bit_change_is_refused(self):
    rng = random.Random(7)
    for _ in range(40):
      frame = bytes((0x86,)) + bytes(rng.randrange(256) for _ in range(7))
      built = minus_frame(frame)
      self.panda.rx(lss.LEVER_ADDR, frame)
      for bit in range(64):
        changed = bytearray(built)
        changed[bit // 8] ^= 1 << (bit % 8)
        self.assertFalse(self.panda.tx_lever(bytes(changed)), (frame.hex(), bit))
      self.assertTrue(self.panda.tx_lever(built), frame.hex())
    self.assertTrue(self.panda.sound())

  def test_sends_per_frame_match(self):
    # the rule sends in the update a frame arrives and the MINUS_PRESS_SEND_AGE after it: as many as the panda allows
    self.panda.rx(lss.LEVER_ADDR, lever())
    sent = [self.panda.tx_lever(minus_frame(lever())) for _ in range(lss.MINUS_PRESS_SEND_AGE + 3)]
    self.assertEqual([True] * (lss.MINUS_PRESS_SEND_AGE + 1) + [False, False], sent)
    self.assertTrue(self.panda.sound())

  def test_python_never_builds_on_a_frame_the_panda_did_not_get(self):
    # another bus, another length: neither side keeps it
    rule = LowSetSpeed(5, True)
    rule.feed_frames([(0, [(lss.LEVER_ADDR, lever(), 2), (lss.LEVER_ADDR, lever(), 128), (lss.LEVER_ADDR, lever()[:7], 0)])])
    rule.update(True, True, 8, 18, 9., False, False)
    self.assertEqual(b"", rule.frame)
    self.assertIsNone(rule.minus_frame)
    self.panda.rx(lss.LEVER_ADDR, lever(), 2)
    self.panda.rx(lss.LEVER_ADDR, lever()[:7], 0)
    self.assertFalse(self.panda.tx_lever(minus_frame(lever())))
    self.assertTrue(self.panda.sound())


class TestCadenceLockstep(unittest.TestCase):
  """The rule itself next to the panda: the car's frames to both, the rule's sends to the panda."""

  def _run(self, period: float, tails=None):
    panda = Panda()
    panda.ready()
    rule = LowSetSpeed(5, True)
    script = {}  # update number -> (minus, plus, dash) from then on
    dash, minus, plus = 18, False, False
    asked = allowed = extra_allowed = frames_in_press = sends_for_frame = 0
    next_frame, n_frames = 0., 0

    def at(t, **change):
      script[t] = change

    # four "-" clicks on the car's 18 (17, 16, 15, 14), then one "+" the car takes: 15, and the try
    t = 60
    for _ in range(4):
      at(t, minus=True)
      at(t + 45, minus=False)
      t += 90
    at(t, plus=True)
    at(t + 10, dash=19)
    at(t + 45, plus=False)
    end = t + 45 + 500

    for now in range(end):
      for key, value in script.get(now, {}).items():
        if key == "minus":
          minus = value
        elif key == "plus":
          plus = value
        else:
          dash = value
      packets = []
      if now >= next_frame:
        next_frame += period
        tail = TAIL if tails is None else tails[n_frames % len(tails)]
        n_frames += 1
        frame = lever(minus=minus, plus=plus, tail=tail)
        panda.rx(lss.LEVER_ADDR, frame)
        packets = [(now, [(lss.LEVER_ADDR, frame, lss.LEVER_BUS)])]
        frames_in_press += rule.minus_state == MinusPress.PRESSING
        sends_for_frame = 0
      rule.feed_frames(packets)
      rule.update(True, True, 8, dash, 9., False, False)
      if rule.send_minus:
        asked += 1
        ok = panda.tx_lever(rule.minus_frame)
        allowed += ok
        sends_for_frame += ok
        if sends_for_frame == lss.MINUS_PRESS_SEND_AGE + 1:
          extra_allowed += panda.tx_lever(rule.minus_frame)  # one more for the same frame
    self.assertTrue(panda.sound())
    return rule, asked, allowed, extra_allowed, frames_in_press

  def test_every_send_is_allowed_at_the_cars_rate(self):
    rule, asked, allowed, extra_allowed, _ = self._run(LEVER_PERIOD)
    self.assertEqual(MinusPress.NO_EFFECT, rule.minus_state)  # the car's number did not come back
    self.assertEqual(15, rule.target)
    self.assertGreaterEqual(asked, 12)
    self.assertLessEqual(asked, 15)
    self.assertEqual(asked, allowed)
    self.assertEqual(0, extra_allowed)

  def test_every_send_is_allowed_at_other_rates(self):
    for period in (3.0, 4.2, 6.0, 7.0, 9.5, 13.0, 25.0):
      _, asked, allowed, extra_allowed, _ = self._run(period)
      self.assertGreater(asked, 0, period)
      self.assertEqual(asked, allowed, period)
      self.assertEqual(0, extra_allowed, period)

  def test_three_sends_per_frame_of_the_car(self):
    for period in (6.0, LEVER_PERIOD, 9.5):
      _, asked, _, _, frames_in_press = self._run(period)
      self.assertTrue(3 * (frames_in_press - 1) <= asked <= 3 * (frames_in_press + 1), (period, asked, frames_in_press))

  def test_the_cars_other_bytes_changing_every_frame(self):
    # pedal, speed and acceleration bytes move from frame to frame: each send is built on the frame the panda holds
    rng = random.Random(3)
    tails = [bytes(rng.randrange(256) for _ in range(7)) for _ in range(97)]
    _, asked, allowed, extra_allowed, _ = self._run(LEVER_PERIOD, tails)
    self.assertGreaterEqual(asked, 12)
    self.assertEqual(asked, allowed)
    self.assertEqual(0, extra_allowed)


class Car:
  """The real car interface with the experiment on, and the panda car start asked for: every frame goes to both."""

  def __init__(self, brake_hold: bool):
    CarInterface = interfaces[CAR]
    CP = CarInterface.get_params(CAR, {i: {} for i in range(7)}, [], alpha_long=True, is_release=False, docs=False)
    CP.flags |= ToyotaFlags.HYBRID.value
    CP_SP = CarInterface.get_params_sp(CP, CAR, {i: {} for i in range(7)}, [], alpha_long=True, is_release_sp=False, docs=False)
    params = {"ToyotaLowSetSpeed": True, "ToyotaLowSetSpeedFloor": 5, "ToyotaLowSetSpeedMinusPress": True,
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
    self.next_lever = 0.
    self.lever_on = True
    self.active, self.state, self.gas, self.brake, self.kph, self.dash = False, 0, False, False, 20., 18
    self.minus = self.plus = False
    self.sent = self.refused = 0
    self.states = set()
    self.allowed = [(False, False)] * CC_LAG  # (controls, longitudinal) the panda allowed in the last updates, oldest first
    self.frame_sends = 0  # sends the panda allowed for the car's latest 0x361 frame,
    self.last_send = b""  # and the last of them

  def step(self, n=1) -> None:
    pack = self.packer.make_can_msg
    for _ in range(n):
      frames = []
      if self.now % 3 == 0:
        frames += [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": self.active, "CRUISE_STATE": self.state, "GAS_RELEASED": not self.gas}),
                   pack("BRAKE_MODULE", 0, {"BRAKE_PRESSED": self.brake}),
                   pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": self.kph for w in ("FL", "FR", "RL", "RR")})]
      if self.now % 10 == 0:
        frames += [pack("PCM_CRUISE_2", 0, {"MAIN_ON": 1, "SET_SPEED": 28}), pack("PCM_CRUISE_SM", 0, {"UI_SET_SPEED": self.dash}),
                   pack("BODY_CONTROL_STATE_2", 0, {"UNITS": 3})]
      if self.lever_on and self.now >= self.next_lever:
        self.next_lever = max(self.next_lever + LEVER_PERIOD, self.now)
        frames.append((lss.LEVER_ADDR, lever(active=self.active, minus=self.minus, plus=self.plus,
                                             tail=bytes((0x2A, 0, 0, 0x56, 28, int(self.kph), self.now & 0xFF))), 0))
        self.frame_sends = 0
      for addr, dat, bus in frames:
        self.panda.rx(addr, dat, bus)
      if self.frame_sends == lss.MINUS_PRESS_SEND_AGE + 1:
        # the frame's three sends are used: the panda allows not one more for it, whatever else has come in since
        assert not self.panda.tx_lever(self.last_send), self.now
      self.CI.update([(self.now * 10_000_000, frames)])

      # CarControl is older than what the panda knows (selfdrived -> controlsd -> card): for CC_LAG updates after the panda
      # stopped allowing, only the car controller's own reading of the car's frames holds a send back
      self.allowed.append((bool(self.panda.safety.get_controls_allowed()), bool(self.panda.safety.get_longitudinal_allowed())))
      CC = structs.CarControl()
      CC.enabled, CC.longActive = self.allowed.pop(0)
      _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now * 10_000_000)
      for addr, dat, bus in msgs:
        if addr == lss.LEVER_ADDR:
          assert bus == lss.LEVER_BUS
          ok = self.panda.tx_lever(bytes(dat))
          self.sent += ok
          self.refused += not ok
          if ok:
            self.frame_sends += 1
            self.last_send = bytes(dat)
      self.states.add(self.rule.minus_state)
      self.now += 1

  def click(self, name: str, dash=None) -> None:
    setattr(self, name, True)
    self.step(13)
    if dash is not None:
      self.dash = dash
    self.step(32)
    setattr(self, name, False)
    self.step(20)

  def to_the_press(self) -> None:
    """Engage, three "-" clicks on the car's 18, one "+" the car takes, up to the first update of the comma's press."""
    self.step(40)
    self.active, self.state = True, 8
    self.step(60)
    for _ in range(3):
      self.click("minus")
    assert self.rule.target == 15, self.rule.target
    self.plus = True
    self.step(13)
    self.dash = 19
    self.step(32)
    self.plus = False
    for _ in range(120):
      if self.rule.minus_state == MinusPress.PRESSING:
        return
      self.step()
    raise AssertionError(f"no press: state {self.rule.minus_state}")


class TestRealCarLockstep(unittest.TestCase):
  def test_car_start_asks_the_panda_for_it(self):
    for brake_hold in (False, True):
      car = Car(brake_hold)
      self.assertTrue(car.CP_SP.flags & ToyotaFlagsSP.LOW_SET_SPEED_MINUS_PRESS)
      self.assertEqual(LEVER_MINUS | (BRAKE_HOLD if brake_hold else 0), car.CP_SP.safetyParam)
      self.assertEqual(SAFETY_PARAM, car.CP.safetyConfigs[0].safetyParam)
      self.assertTrue(car.panda.safety.safety_a.setup.toyota_lever_minus)

  def test_the_whole_press_goes_out(self):
    for brake_hold in (False, True):
      car = Car(brake_hold)
      car.to_the_press()
      self.assertEqual((0, 0), (car.sent, car.refused))
      car.step(lss.MINUS_PRESS_FRAMES + 5)
      self.assertEqual(MinusPress.WATCHING, car.rule.minus_state)
      self.assertGreaterEqual(car.sent, 12)
      self.assertLessEqual(car.sent, 15)
      self.assertEqual(0, car.refused)
      sent = car.sent
      car.step(lss.MINUS_PRESS_WATCH_FRAMES)
      self.assertEqual(MinusPress.NO_EFFECT, car.rule.minus_state)
      self.assertEqual((sent, 0), (car.sent, car.refused))
      self.assertTrue(car.panda.sound())

  def test_it_worked_and_the_next_plus_tries_again(self):
    car = Car(True)
    car.to_the_press()
    car.step(15)
    car.dash = 18  # the car took it
    car.step(30)
    self.assertEqual(MinusPress.WORKED, car.rule.minus_state)
    first = car.sent
    self.assertGreater(first, 0)
    car.step(60)
    self.assertEqual(first, car.sent)
    car.plus = True
    car.step(13)
    car.dash = 19
    car.step(32)
    car.plus = False
    car.step(200)
    self.assertGreater(car.sent, first)
    self.assertEqual(0, car.refused)
    self.assertTrue(car.panda.sound())

  def test_nothing_is_refused_whatever_happens_during_the_press(self):
    disturbances = ("brake", "gas", "cruise_off", "stop", "minus", "plus", "silence", "hold_state", "brake_then_off")
    rng = random.Random(90)
    total = 0
    seen = set()
    for n in range(72):
      car = Car(brake_hold=bool(n % 2))
      car.to_the_press()
      what = disturbances[n % len(disturbances)]
      car.step(rng.randrange(0, lss.MINUS_PRESS_FRAMES + 4))  # some way into the press, or just past it
      if what == "brake":
        car.brake = True
      elif what == "gas":
        car.gas = True
      elif what == "cruise_off":
        car.active, car.state = False, 0
      elif what == "stop":
        car.kph = 0.
      elif what in ("minus", "plus"):
        setattr(car, what, True)
      elif what == "silence":
        car.lever_on = False
      elif what == "hold_state":
        car.state = 7
      else:
        car.brake = True
        car.step(rng.randrange(1, 12))
        car.active, car.state = False, 0
      car.step(rng.randrange(20, 120))
      car.brake = car.gas = car.minus = car.plus = False
      car.lever_on = True
      car.kph = 20.
      if what in ("cruise_off", "brake_then_off"):
        car.step(30)
        car.plus = True  # RES: back on, with the low speed
        car.step(20)
        car.active, car.state = True, 8
        car.step(30)
        car.plus = False
      else:
        car.state = 8
      car.step(150)
      self.assertEqual(0, car.refused, (n, what))
      self.assertTrue(car.panda.sound(), (n, what))
      total += car.sent
      seen |= car.states
    self.assertGreater(total, 100)  # the presses did start
    self.assertTrue({MinusPress.WAITING, MinusPress.PRESSING, MinusPress.IDLE} <= seen, seen)


if __name__ == "__main__":
  unittest.main()
