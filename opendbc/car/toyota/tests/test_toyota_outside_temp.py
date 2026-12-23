"""HL-FEAT(weather-caution): the car's own outside temperature. The reading (opendbc/sunnypilot/car/toyota/outside_temp.py)
on its numbers, the two fields through the real DBC from payload bytes as the car sent them, and the wiring into the
Toyota carstate: the Highlander TSS2 only, registered with no alive check.

The rule tests drive it the way the car port does: one carstate update every 10 ms, with the message's samples of that
update (none on most: the car sends it once a second).
"""
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import Bus
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.values import DBC, ToyotaFlags
from opendbc.sunnypilot.car.toyota import outside_temp as ot
from opendbc.sunnypilot.car.toyota.outside_temp import OutsideTemp

CAR = "TOYOTA_HIGHLANDER_TSS2"
OTHER_CAR = "TOYOTA_RAV4_TSS2"
FINGERPRINT = {i: {} for i in range(7)}
ADDR = 0x3B0
EVERY = 100  # updates between two 0x3B0 frames at the car's rate

# payloads as the car sent them: byte 3 is the whole part, byte 5 bit 4 the half
FRAME_52_5 = bytes.fromhex("0042003400180000")
FRAME_52_0 = bytes.fromhex("c04b003400080000")
FRAME_51_5 = bytes.fromhex("c04c003300180000")


def frames(seconds: float) -> int:
  return int(round(seconds * 100))


def payload(whole: int, half: int) -> bytes:
  d = bytearray(8)
  d[3] = whole
  d[5] = 0x08 | (0x10 if half else 0)
  return bytes(d)


class TestOutsideTempNumbers(unittest.TestCase):
  def test_the_numbers(self):
    self.assertEqual(ot.ZERO_C, -50.0)
    self.assertEqual((ot.MIN_C, ot.MAX_C), (-40.0, 60.0))
    self.assertEqual(ot.STALE_S, 5.0)
    self.assertEqual(ot.STALE_FRAMES, 500)
    self.assertEqual(ot.MESSAGE, "AIR_CONDITIONER_2")

  def test_decode(self):
    self.assertEqual(ot.decode(50, 0), 0.0)
    self.assertEqual(ot.decode(52, 1), 2.5)
    self.assertEqual(ot.decode(53, 0), 3.0)
    self.assertEqual(ot.decode(87, 1), 37.5)
    self.assertEqual(ot.decode(49, 1), -0.5)

  def test_starts_with_nothing(self):
    r = OutsideTemp()
    self.assertEqual((r.temp_c, r.valid), (0.0, False))
    r.update([], [])
    self.assertEqual((r.temp_c, r.valid), (0.0, False))


class TestOutsideTempDbc(unittest.TestCase):
  """The two fields through the real DBC, from payload bytes."""

  def setUp(self):
    self.parser = CANParser(DBC[CAR][Bus.pt], [(ot.MESSAGE, float('nan'))], 0)
    self.nanos = 0

  def _read(self, dat: bytes):
    self.nanos += 1_000_000_000
    self.parser.update([(self.nanos, [(ADDR, dat, 0)])])
    vl = self.parser.vl[ot.MESSAGE]
    return vl["OUTSIDE_TEMP_RAW"], vl["OUTSIDE_TEMP_HALF"]

  def test_the_cars_own_frames(self):
    self.assertEqual(self._read(FRAME_52_5), (52, 1))
    self.assertEqual(self._read(FRAME_52_0), (52, 0))
    self.assertEqual(self._read(FRAME_51_5), (51, 1))

  def test_the_frames_decode_to_degrees(self):
    self.assertEqual(ot.decode(*self._read(FRAME_52_5)), 2.5)
    self.assertEqual(ot.decode(*self._read(FRAME_52_0)), 2.0)
    self.assertEqual(ot.decode(*self._read(FRAME_51_5)), 1.5)

  def test_the_half_is_one_bit(self):
    for bit in range(8):
      d = bytearray(8)
      d[3] = 60
      d[5] = 1 << bit
      self.assertEqual(self._read(bytes(d)), (60, 1 if bit == 4 else 0), bit)

  def test_the_whole_part_is_byte_3_alone(self):
    for i in range(8):
      d = bytearray(8)
      d[i] = 0xFF
      d[5] &= 0xEF
      self.assertEqual(self._read(bytes(d))[0], 255 if i == 3 else 0, i)

  def test_the_message_is_in_the_other_toyota_dbcs_unread(self):
    # the fields exist wherever the shared Toyota file is used; only the measured car registers and reads them
    parser = CANParser(DBC[OTHER_CAR][Bus.pt], [(ot.MESSAGE, float('nan'))], 0)
    self.assertIn("OUTSIDE_TEMP_RAW", parser.vl[ot.MESSAGE])


class TestOutsideTempRule(unittest.TestCase):
  def setUp(self):
    self.r = OutsideTemp()

  def _quiet(self, n: int):
    for _ in range(n):
      self.r.update([], [])

  def test_a_frame_is_a_reading(self):
    self.r.update([52], [1])
    self.assertEqual((self.r.temp_c, self.r.valid), (2.5, True))

  def test_held_between_the_cars_frames(self):
    self.r.update([52], [1])
    self._quiet(EVERY - 1)
    self.assertEqual((self.r.temp_c, self.r.valid), (2.5, True))
    self.r.update([53], [0])
    self.assertEqual((self.r.temp_c, self.r.valid), (3.0, True))

  def test_no_frame_for_5_s_is_no_reading(self):
    self.r.update([52], [1])
    self._quiet(frames(5.0))
    self.assertEqual((self.r.temp_c, self.r.valid), (2.5, True))
    self.r.update([], [])
    self.assertEqual((self.r.temp_c, self.r.valid), (0.0, False))

  def test_a_frame_after_a_gap_is_a_reading_again(self):
    self.r.update([52], [1])
    self._quiet(frames(8.0))
    self.assertFalse(self.r.valid)
    self.r.update([60], [0])
    self.assertEqual((self.r.temp_c, self.r.valid), (10.0, True))

  def test_the_last_sample_of_an_update_wins(self):
    self.r.update([52, 53], [1, 0])
    self.assertEqual(self.r.temp_c, 3.0)

  def test_lists_of_different_length_are_no_frame(self):
    self.r.update([52], [])
    self.assertEqual((self.r.temp_c, self.r.valid), (0.0, False))
    self.r.update([52], [1])
    self.r.update([53, 54], [0])
    self.assertEqual((self.r.temp_c, self.r.valid), (2.5, True))

  def test_the_range(self):
    for whole, half, valid in ((10, 0, True), (9, 1, False), (110, 0, True), (110, 1, False), (0, 0, False), (255, 1, False)):
      r = OutsideTemp()
      r.update([whole], [half])
      self.assertEqual(r.valid, valid, (whole, half))
      self.assertEqual(r.temp_c, ot.decode(whole, half) if valid else 0.0, (whole, half))

  def test_not_valid_is_never_a_temperature(self):
    self.r.update([0], [0])
    self.assertEqual((self.r.temp_c, self.r.valid), (0.0, False))
    self.r.update([52], [1])
    self.assertTrue(self.r.valid)
    self.r.update([255], [1])
    self.assertEqual((self.r.temp_c, self.r.valid), (0.0, False))

  def test_freezing_is_a_valid_reading(self):
    # 0.0 with the flag set is a temperature; 0.0 with it clear is "no reading"
    self.r.update([50], [0])
    self.assertEqual((self.r.temp_c, self.r.valid), (0.0, True))


def build_interface(car=CAR):
  CarInterface = interfaces[car]
  CP = CarInterface.get_params(car, FINGERPRINT, [], alpha_long=True, is_release=False, docs=False)
  CP.flags |= ToyotaFlags.HYBRID.value
  CP_SP = CarInterface.get_params_sp(CP, car, FINGERPRINT, [], alpha_long=True, is_release_sp=False, docs=False)
  return CarInterface(CP, CP_SP)


class CarRig:
  """The real Toyota car port: the car's frames in, CarStateSP out. Not a test case."""

  def __init__(self, car=CAR):
    self.CI = build_interface(car)
    self.packer = CANPacker(DBC[car][Bus.pt])
    self.CI.update([])
    self.nanos = 0
    self.n = 0
    self.temp_frame: bytes | None = FRAME_52_5

  def update(self):
    pack = self.packer.make_can_msg
    msgs = [pack("PCM_CRUISE", 0, {"CRUISE_ACTIVE": 0, "CRUISE_STATE": 0, "GAS_RELEASED": 1}),
            pack("PCM_CRUISE_2", 0, {"MAIN_ON": 1, "SET_SPEED": 100}),
            pack("WHEEL_SPEEDS", 0, {f"WHEEL_SPEED_{w}": 80. for w in ("FL", "FR", "RL", "RR")})]
    if self.temp_frame is not None and self.n % EVERY == 0:
      msgs.append((ADDR, self.temp_frame, 0))
    self.n += 1
    self.nanos += 10_000_000
    return self.CI.update([(self.nanos, msgs)])

  def run(self, seconds: float):
    out = None
    for _ in range(frames(seconds)):
      out = self.update()
    return out


class TestOutsideTempWiring(unittest.TestCase):
  def test_only_the_measured_car(self):
    self.assertEqual(ot.MEASURED_CAR, CAR)
    self.assertIsNotNone(build_interface(CAR).CS.outside_temp)
    self.assertIsNone(build_interface(OTHER_CAR).CS.outside_temp)

  def test_registered_with_no_alive_check(self):
    state = build_interface(CAR).can_parsers[Bus.pt].message_states[ADDR]
    self.assertTrue(state.ignore_alive)
    # never seen, and still not a reason for the bus to read invalid
    self.assertTrue(state.valid(10 ** 12, False))

  def test_the_alive_check_it_avoids(self):
    # what the registration protects against: the same message first met through vl[...] is checked, and times out
    parser = CANParser(DBC[CAR][Bus.pt], [], 0)
    self.assertEqual(parser.vl[ot.MESSAGE]["OUTSIDE_TEMP_RAW"], 0)
    state = parser.message_states[ADDR]
    self.assertFalse(state.ignore_alive)
    self.assertFalse(state.valid(10 ** 12, False))

  def test_other_cars_do_not_register_it(self):
    self.assertNotIn(ADDR, build_interface(OTHER_CAR).can_parsers[Bus.pt].addresses)

  def test_the_car_port_publishes_the_reading(self):
    rig = CarRig()
    _, cs_sp = rig.update()
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (2.5, True))
    _, cs_sp = rig.run(0.99)
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (2.5, True))
    rig.temp_frame = FRAME_51_5
    _, cs_sp = rig.update()
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (1.5, True))

  def test_a_silent_message_is_no_reading_and_changes_nothing_else(self):
    quiet, loud = CarRig(), CarRig()
    quiet.temp_frame = None
    (cs_q, sp_q), (cs_l, sp_l) = quiet.run(12.0), loud.run(12.0)
    self.assertEqual((sp_q.outsideTempC, sp_q.outsideTempValid), (0.0, False))
    self.assertTrue(sp_l.outsideTempValid)
    # the bus verdicts do not depend on this message being there
    self.assertEqual(cs_q.canValid, cs_l.canValid)
    self.assertEqual(cs_q.canTimeout, cs_l.canTimeout)
    self.assertEqual(quiet.CI.can_parsers[Bus.pt].can_valid, loud.CI.can_parsers[Bus.pt].can_valid)

  def test_a_message_that_stops_is_no_reading_after_5_s(self):
    rig = CarRig()
    rig.run(2.0)
    rig.temp_frame = None
    _, cs_sp = rig.run(4.0)
    self.assertTrue(cs_sp.outsideTempValid)
    _, cs_sp = rig.run(2.0)
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (0.0, False))

  def test_another_car_publishes_nothing(self):
    rig = CarRig(OTHER_CAR)
    _, cs_sp = rig.run(2.0)
    self.assertEqual((cs_sp.outsideTempC, cs_sp.outsideTempValid), (0.0, False))


if __name__ == "__main__":
  unittest.main()
