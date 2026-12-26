#!/usr/bin/env python3
"""HL-FIX(lkas-button): the LDA/LKAS button rule in lockstep. openpilot's carstate (opendbc/car/toyota/carstate.py) and the
panda (opendbc/safety/modes/toyota.h) must count the same camera frames as presses, or the comma and the panda end a press
in different states.

A real Highlander CarInterface (its CANParser and carstate) and libsafety in Toyota mode get the same LKAS_HUD frames
(0x412, bus 2), one by one, and are compared after every frame, together with the rule written out here a third time:
  off look  = LKAS_STATUS 0, LEFT_LINE 0, RIGHT_LINE 0
  on-press  = the frame before was the off look, this one has LKAS_STATUS nonzero and LDA_ON_MESSAGE nonzero
  off-press = the frame before was not the off look, this one is
  the first frame after a (re)start is a baseline

1. Every ordered pair of the 64 looks (status and both lines), each second frame with every LDA_ON_MESSAGE value, the
   bars and LDA_UNAVAILABLE changing along.
2. Every value of byte 0 with every LDA_ON_MESSAGE value after the off look, before it, and as the first sample.
3. The car's own frames from logged drives, with the presses the driver made.
4. Random frames with random restarts of both sides.
5. Frames lost on one side only, and the panda alone starting over: the two agree again from the second common frame on.

Mac only, in opendbc's safety suite: never in the device gate.
"""
import random
import unittest

from opendbc.car import Bus, structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import CarParams
from opendbc.car.toyota.tests.test_toyota_lkas_button import DRIVES
from opendbc.safety.tests.libsafety import libsafety_py

HIGHLANDER = "TOYOTA_HIGHLANDER_TSS2"
LKAS_HUD = 0x412
EPS_SCALE = 73
ButtonType = structs.CarState.ButtonEvent.Type
BASE = bytes.fromhex("00040c0f102c0010")  # the camera's frame with byte 0, LDA_UNAVAILABLE and LDA_ON_MESSAGE cleared


def frame(byte0: int, pulse: int = 0, unavailable: int = 0) -> bytes:
  d = bytearray(BASE)
  d[0] = byte0
  d[2] = (d[2] & 0xFE) | unavailable
  d[3] = (d[3] & 0x3F) | (pulse << 6)
  return bytes(d)


def off_look(d: bytes) -> bool:
  return (d[0] >> 6) & 3 == 0 and (d[0] >> 4) & 3 == 0 and (d[0] >> 2) & 3 == 0


class Rule:
  """The rule, written out a third time."""
  def __init__(self):
    self.prev_off: bool | None = None

  def press(self, d: bytes) -> bool:
    off = off_look(d)
    if self.prev_off is None:
      pressed = False
    elif self.prev_off:
      pressed = (d[0] >> 6) & 3 != 0 and (d[3] >> 6) & 3 != 0
    else:
      pressed = off
    self.prev_off = off
    return pressed


class Both:
  """carstate and the panda, restarted together."""
  def __init__(self):
    self.safety = libsafety_py.libsafety
    self.t = 0
    self.restart()

  def restart(self):
    CarInterface = interfaces[HIGHLANDER]
    fp = {i: {} for i in range(7)}
    CP = CarInterface.get_params(HIGHLANDER, fp, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CarInterface.get_params_sp(CP, HIGHLANDER, fp, [], alpha_long=False, is_release_sp=False, docs=False)
    self.ci = CarInterface(CP, CP_SP)
    # the parser takes a message from carstate's first read of it on: name it, so the first frame is carstate's baseline
    # as it is the panda's (on the car, card's first update comes first and its baseline is the parser's zero values)
    self.ci.can_parsers[Bus.cam].vl["LKAS_HUD"]
    self.safety.set_current_safety_param_sp(0)
    self.safety.set_safety_hooks(CarParams.SafetyModel.toyota, EPS_SCALE)
    self.safety.init_tests()
    self.safety.set_mads_params(True, False, False)
    self.rule = Rule()

  def press(self, d: bytes, idle: bool = True) -> tuple[bool, bool, bool]:
    """One camera frame to carstate, the panda and the written-out rule: did each count a press? idle: also the
    cycle after it, without a new frame, on both sides."""
    self.t += 10_000_000
    cs, _ = self.ci.update([[self.t, [(LKAS_HUD, d, 2)]]])
    car = sum(1 for e in cs.buttonEvents if e.type == ButtonType.lkas and e.pressed)
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(LKAS_HUD, 2, d))
    panda = self.safety.get_mads_button_press()
    assert car in (0, 1) and panda in (0, 1)
    if idle:
      # the bus's next message ends the panda's one-message pulse; carstate's next cycle has no new frame
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(0xAA, 0, bytes([0x1a, 0x6f] * 4)))
      assert self.safety.get_mads_button_press() == 0
      self.t += 10_000_000
      cs, _ = self.ci.update([[self.t, []]])
      assert not cs.buttonEvents
    return bool(car), bool(panda), self.rule.press(d)


class TestToyotaLkasButtonLockstep(unittest.TestCase):
  def test_every_pair_of_looks(self):
    both = Both()
    presses = n = k = 0
    for a in range(64):
      for b in range(64):
        for pulse in range(4):
          for look in (a, b):
            k += 1
            d = frame((look << 2) | (k % 4), pulse=pulse if look == b else (k // 4) % 4, unavailable=(k // 16) % 2)
            car, panda, rule = both.press(d, idle=False)
            self.assertEqual(car, panda, (a, b, d.hex()))
            self.assertEqual(car, rule, (a, b, d.hex()))
            presses += car
            n += 1
    self.assertEqual(64 * 64 * 4 * 2, n)
    self.assertGreater(presses, 500)

  def test_every_look_after_the_off_look_before_it_and_first(self):
    both = Both()
    for byte0 in range(256):
      for pulse in range(4):
        d = frame(byte0, pulse, unavailable=(byte0 + pulse) % 2)
        both.press(frame(0))                                                         # the off look, however it got there
        self.assertEqual((False, False, False), both.press(frame(0, pulse)), d.hex())
        want = (byte0 >> 6) != 0 and pulse != 0
        self.assertEqual((want, want, want), both.press(d), d.hex())                 # out of the off look
        self.assertEqual((False, False, False), both.press(d), d.hex())              # its repeat
        want = not off_look(d)
        self.assertEqual((want, want, want), both.press(frame(0, 0, 1)), d.hex())    # and into the off look
    for byte0 in range(0, 256, 4):
      for pulse in (0, 1):
        d = frame(byte0, pulse)
        both.restart()
        self.assertEqual((False, False, False), both.press(d), d.hex())              # the first sample: a baseline
        want = not off_look(d)
        self.assertEqual((want, want, want), both.press(frame(0)), d.hex())

  def test_logged_drives(self):
    for name, frames in DRIVES.items():
      both = Both()
      for t, data, pressed in frames:
        self.assertEqual((pressed, pressed, pressed), both.press(bytes.fromhex(data)), (name, t))

  def test_random_frames_and_restarts(self):
    rng = random.Random(20261225)
    looks = [bytes.fromhex(data) for frames in DRIVES.values() for _, data, _ in frames]
    both = Both()
    presses = 0
    for _ in range(20_000):
      r = rng.random()
      if r < 0.002:
        both.restart()
      d = rng.choice(looks) if r < 0.6 else frame(rng.randrange(256), rng.randrange(4), rng.randrange(2))
      if rng.random() < 0.1:
        d = bytes(rng.randrange(256) for _ in range(8))
      car, panda, rule = both.press(d, idle=False)
      self.assertEqual(car, panda, d.hex())
      self.assertEqual(car, rule, d.hex())
      presses += car
    self.assertGreater(presses, 1500)

  def test_frames_lost_on_one_side_only(self):
    # what each side keeps is the look of its last frame, nothing older: a loss cannot leave them apart for longer
    rng = random.Random(1226)
    looks = [bytes.fromhex(data) for frames in DRIVES.values() for _, data, _ in frames]
    both = Both()
    apart = compared = presses = 0
    synced = False   # both sides had the frame before this one
    for _ in range(20_000):
      d = rng.choice(looks)
      r = rng.random()
      if r < 0.01:
        # the panda alone starts over (a reset, a new safety mode): its next frame is a baseline
        both.safety.set_safety_hooks(CarParams.SafetyModel.toyota, EPS_SCALE)
        both.safety.init_tests()
        both.safety.set_mads_params(True, False, False)
        synced = False
      if 0.01 <= r < 0.06:
        both.t += 10_000_000
        both.ci.update([[both.t, [(LKAS_HUD, d, 2)]]])
        synced = False
      elif 0.06 <= r < 0.11:
        both.safety.safety_rx_hook(libsafety_py.make_CANPacket(LKAS_HUD, 2, d))
        synced = False
      else:
        car, panda, _ = both.press(d, idle=False)
        if synced:
          self.assertEqual(car, panda, d.hex())
          compared += 1
          presses += car
        apart += car != panda
        synced = True
    self.assertGreater(compared, 15_000)
    self.assertGreater(presses, 1500)
    self.assertGreater(apart, 50)        # the losses did pull them apart, for that one frame


if __name__ == "__main__":
  unittest.main()
