"""HL-FIX(lkas-button): the LDA/LKAS button as carstate sees it on the 2023 Highlander.

The button is wired to the camera. Every physical press switches the camera's own lane tracing on or off, and the
LKAS_HUD frame it sends at once (bus 2) shows which: off is LKAS_STATUS 0 with no lane lines, every other look is on.
An on-press leaves the off look for LKAS_STATUS 1 or 2 with the LDA_ON_MESSAGE pulse. The camera also moves between its
on looks by itself: it goes active (2) about 4 s after an on-press with cruise engaged, gives up 2 s later and then
stays in its fault look (LKAS_STATUS 0, lane lines kept, LDA_UNAVAILABLE) until the next press, which only clears it.
This pins the carstate rule; the panda applies the same one (safety/tests/test_toyota_lkas_button_lockstep.py).

The frames are the car's own bytes, from the logged drives named at each list.
"""
import unittest

from opendbc.car import Bus, structs
from opendbc.car.toyota.values import DBC, CAR
from opendbc.can import CANPacker
from opendbc.car.car_helpers import interfaces

ButtonType = structs.CarState.ButtonEvent.Type

# the camera's looks, as logged (the low bits of byte 3 change with the road and carry nothing here)
OFF = "00040c0f102c0010"            # LKAS_STATUS 0, no lane lines
STANDBY = "68040c0f102c0010"        # 1, lines 2 / 2
STANDBY_PULSE = "68040c4f102c0010"  # the same with LDA_ON_MESSAGE: the 6 s after an on-press
ACTIVE = "95040c07102c0010"         # 2, lines 1 / 1, bars 1
ACTIVE_PULSE = "95040c4f102c0010"
FAULT_BEEP = "28140d0d102c0010"     # the camera's own cancel: 0, lines 2 / 2, LDA_UNAVAILABLE, two beeps
FAULT = "28040d07102c0010"          # and how it stays until the next press
MALFUNCTION = "28840c0d102c0010"    # 0, lines 2 / 2, LDA_MALFUNCTION

# route 000001e2--aabb702880 (2026-12-25), 197 to 236 s, cruise engaged: (seconds, frame, a press?). Before this fix the presses at
# 207.73 and 227.36 did nothing, so each was followed by a second one about a second later
DRIVE_1E2 = [
  (197.06, "00040c0f102c0010", False),
  (198.64, "95040c4f102c0010", True),    # on-press, straight to active
  (200.88, "28140d0d102c0010", False),   # the camera gives up: fault look
  (201.89, "28040d07102c0010", False),
  (207.73, "00040c05102c0010", True),    # the press that only clears the fault look: off
  (209.03, "68040c4d102c0010", True),    # on-press
  (212.90, "95040c4d102c0010", False),   # the camera goes active by itself
  (213.04, "a9040c4d102c0010", False),
  (213.92, "68040c4f102c0010", False),   # and back to standby
  (214.26, "95040c47102c0010", False),   # and active again
  (215.03, "95040c07102c0010", False),   # the pulse ends 6.0 s after the on-press
  (216.13, "28140d07102c0010", False),   # gives up again
  (217.14, "28040d07102c0010", False),
  (227.36, "00040c0f102c0010", True),    # off, out of the fault look
  (228.21, "68040c4f102c0010", True),    # on
  (232.51, "95040c43102c0010", False),
  (234.21, "95040c05102c0010", False),
  (234.53, "28140d05102c0010", False),
  (235.54, "28040d05102c0010", False),
]

# route 000001e3--3ed48c42e6 (2026-12-25), 418 to 438 s: the camera's blip inside its active state. LKAS_STATUS drops to 0 for
# 0.6 s with the lane lines, the bars and the pulse kept, and comes back. The rule before this fix counted the return
# at 425.55 (0 -> 2 with the pulse still set from the 419.84 press) and switched steering assist off by itself
DRIVE_1E3 = [
  (418.46, "28040d03102c0010", False),
  (419.07, "00040c03102c0010", True),    # off, out of the fault look
  (419.84, "68040c43102c0010", True),    # on
  (424.23, "95040c43102c0010", False),   # active
  (424.44, "a9140c43102c0010", False),
  (424.63, "95140c43102c0010", False),
  (424.95, "15140c43102c0010", False),   # the blip: status 0, lines 1 / 1, bars 1, pulse 1
  (425.44, "15040c43102c0010", False),
  (425.55, "95040c43102c0010", False),   # its return, pulse still set: not a press
  (425.86, "95040c03102c0010", False),   # the pulse ends 6.0 s after the 419.84 press
  (426.44, "28140d03102c0010", False),   # the camera gives up
  (427.44, "28040d03102c0010", False),
  (429.94, "00040c00102c0010", True),    # off, out of the fault look
  (432.26, "68040c47102c0010", True),    # on
  (435.12, "95040c43102c0010", False),
  (437.14, "28140d00102c0010", False),
  (438.15, "28040d03102c0010", False),
]

# route 0000000f--43c31e4998 (July 2026), 1633 to 1647 s: eleven presses in twelve seconds, four of them off-presses while the
# camera was in its active state (status 2 -> the off look)
DRIVE_0F = [
  (1633.47, "28040d04102c0010", False),
  (1634.92, "00040c05102c0010", True),   # off, out of the fault look
  (1635.15, "68040c45102c0010", True),
  (1636.41, "00040c05102c0010", True),
  (1641.80, "95040c44102c0010", True),   # on-press, straight to active
  (1642.94, "00040c05102c0010", True),   # off-press out of active
  (1643.50, "95040c45102c0010", True),
  (1643.71, "00040c05102c0010", True),
  (1644.41, "95040c45102c0010", True),
  (1644.83, "00040c05102c0010", True),
  (1645.31, "95040c45102c0010", True),
  (1646.44, "00040c05102c0010", True),
]

# route 00000001--b26c5aed82 (July 2026), 856 to 864 s: the camera cancels itself out of its departure warning (status 3)
DRIVE_01 = [
  (856.82, "54040c41102c0010", False),
  (857.86, "54040c05102c0010", False),
  (858.55, "96040c05102c0010", False),   # active
  (859.84, "de040c09112c0010", False),   # departure warning
  (860.55, "28040d09102c0010", False),   # its own cancel: fault look
  (862.35, "00040c09102c0010", True),    # off, out of the fault look
  (863.51, "68040c49102c0010", True),    # on
]

# routes 00000004--be4fd7aa20 and 0000000e--3dd29726fe (July 2026): the blip with the pulse long gone, returning to standby and to active
DRIVE_04 = [
  (206.98, "68040c05102c0010", False),
  (207.83, "95040c07102c0010", False),
  (207.94, "a9140c0f102c0010", False),
  (208.45, "29140c0f102c0010", False),   # status 0, lines 2 / 2, bars 1
  (208.85, "28140c0f102c0010", False),   # status 0, lines 2 / 2
  (208.96, "68040c0f102c0010", False),   # standby again
  (209.07, "00040c0f102c0010", True),    # and the driver's off-press 0.1 s later
  (209.83, "68040c4f102c0010", True),
]
DRIVE_0E = [
  (1652.96, "58040c0c102c0010", False),
  (1654.16, "98040c0c502c0010", False),
  (1654.31, "98140c0c502c0010", False),
  (1654.82, "18140c0c502c0010", False),  # status 0, lines 1 / 2
  (1655.15, "14140c04502c0010", False),  # status 0, lines 1 / 1
  (1655.38, "95040c04102c0010", False),  # active again
  (1657.22, "28140d04102c0010", False),
  (1658.23, "28040d04102c0010", False),
]

# route 0000000a--fd69f63a1e (August 2026), 108 to 118 s: the blip returning to standby with the pulse still set
DRIVE_0A = [
  (108.45, "00040c00102c0010", False),
  (108.97, "68040c40102c0010", True),    # on
  (112.55, "95040c43102c0010", False),
  (112.89, "a9140c4f102c0010", False),
  (113.40, "29140c4f102c0010", False),   # status 0, lines 2 / 2, bars 1, pulse 1
  (113.57, "28140c4f102c0010", False),
  (113.89, "28040c4f102c0010", False),
  (114.01, "68040c4f102c0010", False),   # standby again, pulse still set: not a press
  (114.97, "68040c0f102c0010", False),
  (117.17, "95040c00102c0010", False),
]
DRIVES = {"1e2": DRIVE_1E2, "1e3": DRIVE_1E3, "0f": DRIVE_0F, "01": DRIVE_01, "04": DRIVE_04, "0e": DRIVE_0E, "0a": DRIVE_0A}


class LkasButtonHarness:
  """Feeds LKAS_HUD frames through a real CarInterface and counts the lkas button presses it emits.
  started: as on the car, card's first update came before the camera's next frame, so the parser's zero values (the
  off look) are carstate's baseline. Without it, carstate's first read is the first frame given."""

  def __init__(self, started=True):
    name = "TOYOTA_HIGHLANDER_TSS2"
    CI = interfaces[name]
    fp = {i: {} for i in range(7)}
    CP = CI.get_params(name, fp, [], alpha_long=False, is_release=False, docs=False)
    CP_SP = CI.get_params_sp(CP, name, fp, [], alpha_long=False, is_release_sp=False, docs=False)
    self.ci = CI(CP, CP_SP)
    self.packer = CANPacker(DBC[CAR.TOYOTA_HIGHLANDER_TSS2][Bus.pt])
    self.t = int(1e9)
    if started:
      self._update([])
    else:
      # the parser takes a message from carstate's first read of it on: name it, so the first frame is not dropped
      self.ci.can_parsers[Bus.cam].vl["LKAS_HUD"]

  def _update(self, msgs):
    cs, _ = self.ci.update([[self.t, msgs]])
    events = [e for e in cs.buttonEvents if e.type == ButtonType.lkas]
    presses = sum(1 for e in events if e.pressed)
    assert len(events) == 2 * presses  # every press comes with its release
    return presses

  def cycle(self, data: str | None = None):
    """One carstate cycle (10 ms), with or without a camera frame (hex) in it; the presses it counted."""
    self.t += int(1e7)
    return self._update([] if data is None else [(0x412, bytes.fromhex(data), 2)])

  def frame(self, data: str, dt_s=1.0):
    """One camera frame (hex), then carstate's next cycles without one: a look is read once."""
    self.t += int(dt_s * 1e9)
    presses = self._update([(0x412, bytes.fromhex(data), 2)])
    for _ in range(3):
      presses += self.cycle()
    return presses

  def look(self, status, left, right, pulse=0, unavailable=0, dt_s=1.0):
    values = {"LKAS_STATUS": status, "LEFT_LINE": left, "RIGHT_LINE": right, "LDA_ON_MESSAGE": pulse,
              "LDA_UNAVAILABLE": unavailable}
    _, dat, _ = self.packer.make_can_msg("LKAS_HUD", 2, values)
    return self.frame(bytes(dat).hex(), dt_s)

  def drive(self, frames):
    """A logged stretch with its own timing; returns the seconds of the frames counted as a press."""
    out, last = [], frames[0][0] - 1.0
    for t, data, _ in frames:
      if self.frame(data, dt_s=t - last):
        out.append(t)
      last = t
    return out


class TestLkasButton(unittest.TestCase):
  def test_on_and_off_presses_count_once_each_regardless_of_timing(self):
    h = LkasButtonHarness()
    assert h.frame(OFF) == 0
    assert h.frame(STANDBY_PULSE) == 1             # on-press
    assert h.frame(STANDBY_PULSE) == 0             # repeat: nothing new
    assert h.frame(STANDBY, dt_s=6.0) == 0         # the pulse times out: not a press
    assert h.frame(OFF, dt_s=20.0) == 1            # off-press 26 s later, no pulse: a press
    assert h.frame(OFF) == 0
    assert h.frame(ACTIVE_PULSE) == 1              # on-press with cruise engaged: straight to active
    assert h.frame(OFF, dt_s=0.2) == 1             # and off again 0.2 s later

  def test_camera_remembering_on_at_the_start_is_not_a_press(self):
    h = LkasButtonHarness()
    assert h.frame(STANDBY) == 0                   # lane tracing remembered on, no pulse
    assert h.frame(STANDBY) == 0
    assert h.frame(OFF) == 1                       # the driver presses it off

  def test_first_sample_is_a_baseline(self):
    # a carstate whose first read is a camera frame takes that frame as its baseline, whatever it shows
    for first in (OFF, STANDBY, STANDBY_PULSE, ACTIVE_PULSE, FAULT, MALFUNCTION):
      h = LkasButtonHarness(started=False)
      assert h.ci.CS.lkas_hud_off is None
      assert h.frame(first) == 0, first
      assert h.ci.CS.lkas_hud_off == (first == OFF), first
      assert h.frame(first) == 0, first
      assert h.frame(STANDBY_PULSE if first == OFF else OFF) == 1, first   # and the next press counts

  def test_becoming_ready_without_the_pulse_is_not_a_press(self):
    h = LkasButtonHarness()
    assert h.frame(OFF) == 0
    assert h.frame(STANDBY) == 0                   # out of the off look with no pulse: the camera becoming ready
    assert h.frame(OFF) == 1                       # then a real off-press

  def test_the_cameras_own_moves_are_not_presses(self):
    h = LkasButtonHarness()
    h.frame(OFF)
    assert h.frame(STANDBY_PULSE) == 1
    assert h.frame(ACTIVE_PULSE, dt_s=4.2) == 0    # it goes active by itself
    assert h.frame(STANDBY_PULSE) == 0             # back to standby
    assert h.frame(ACTIVE_PULSE, dt_s=0.3) == 0    # active again
    assert h.frame(ACTIVE, dt_s=0.8) == 0          # the pulse ends
    assert h.frame(FAULT_BEEP, dt_s=1.1) == 0      # it gives up: fault look, not a press
    assert h.frame(FAULT) == 0
    assert h.frame(FAULT, dt_s=600.0) == 0         # and stays so

  def test_the_press_out_of_the_fault_look_counts(self):
    h = LkasButtonHarness()
    h.frame(OFF)
    h.frame(ACTIVE_PULSE)
    assert h.frame(FAULT_BEEP, dt_s=2.2) == 0
    assert h.frame(FAULT) == 0
    assert h.frame(OFF, dt_s=5.0) == 1             # the press that clears the fault look: a press (off)
    assert h.frame(OFF) == 0
    assert h.frame(STANDBY_PULSE, dt_s=0.9) == 1   # the next one: on
    assert h.frame(ACTIVE_PULSE, dt_s=4.2) == 0
    assert h.frame(FAULT_BEEP, dt_s=2.0) == 0
    assert h.frame(OFF, dt_s=30.0) == 1

  def test_the_press_out_of_the_active_state_counts(self):
    h = LkasButtonHarness()
    h.frame(OFF)
    assert h.frame(ACTIVE_PULSE) == 1
    assert h.frame(OFF, dt_s=0.5) == 1             # off inside the pulse
    assert h.frame(STANDBY_PULSE) == 1
    assert h.frame(ACTIVE, dt_s=60.0) == 0
    assert h.frame(OFF, dt_s=60.0) == 1            # off long after it: status 2 -> the off look, nothing else changes

  def test_the_malfunction_look_is_not_a_press_and_the_press_out_of_it_counts(self):
    # route 0000001b--8a3c8d6f96: malfunction 5 s into the drive, held 10 minutes, then the driver's press
    h = LkasButtonHarness()
    assert h.frame(STANDBY) == 0
    assert h.frame(MALFUNCTION) == 0               # status 1 -> 0 with the lane lines kept: not a press
    assert h.frame(MALFUNCTION, dt_s=620.0) == 0
    assert h.frame(OFF) == 1
    assert h.frame(STANDBY_PULSE, dt_s=1.3) == 1

  def test_a_look_with_one_lane_line_is_on(self):
    # status 0 with either line drawn is not the off look: reaching it is no press, leaving it for the off look is
    for left, right in ((2, 0), (0, 2), (1, 0), (0, 1), (3, 0), (0, 3), (1, 2)):
      h = LkasButtonHarness()
      h.frame(STANDBY)
      assert h.look(0, left, right) == 0, (left, right)
      assert h.look(1, 2, 2, pulse=1) == 0, (left, right)           # back to standby, pulse or not: its own move
      assert h.look(0, left, right) == 0, (left, right)
      assert h.look(0, 0, 0) == 1, (left, right)
      assert h.look(0, left, right, pulse=1) == 0, (left, right)    # out of the off look with status still 0: no press
      assert h.look(0, 0, 0) == 1, (left, right)

  def test_the_on_press_needs_the_pulse_and_a_status(self):
    # any status with any pulse value; and a status makes a look "on" with or without lane lines
    for status in (1, 2, 3):
      for pulse in (1, 2, 3):
        for lines in (2, 0):
          h = LkasButtonHarness()
          h.frame(OFF)
          assert h.look(status, lines, lines, pulse=pulse) == 1, (status, pulse, lines)
          assert h.look(0, 0, 0) == 1, (status, pulse, lines)
          assert h.look(status, lines, lines, pulse=0) == 0, (status, pulse, lines)
          assert h.look(0, 0, 0) == 1, (status, pulse, lines)

  def test_lda_unavailable_alone_changes_nothing(self):
    # the flag is not part of the rule: the off look with it is still the off look, lane lines without it are still on
    h = LkasButtonHarness()
    h.frame(STANDBY)
    assert h.look(0, 2, 2, unavailable=1) == 0
    assert h.look(0, 2, 2, unavailable=0) == 0
    assert h.look(0, 0, 0, unavailable=1) == 1
    assert h.look(0, 0, 0, unavailable=0) == 0
    assert h.look(1, 2, 2, pulse=1, unavailable=1) == 1

  def test_logged_drives(self):
    for name, frames in DRIVES.items():
      h = LkasButtonHarness()
      h.frame(frames[0][1])
      self.assertEqual([t for t, _, press in frames if press], h.drive(frames), name)

  def test_logged_drives_with_the_first_frame_as_the_baseline(self):
    for name, frames in DRIVES.items():
      self.assertEqual([t for t, _, press in frames if press], LkasButtonHarness(started=False).drive(frames), name)


if __name__ == "__main__":
  unittest.main()
