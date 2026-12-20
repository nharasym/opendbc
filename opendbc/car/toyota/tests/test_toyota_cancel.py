"""Behavioral tests for the Toyota cancel path: the cancel_after_delay debounce and the
brake-clear gate that together decide when the fault-based CANCEL_REQ may be transmitted.

CANCEL_REQ forces the PCM to disengage by making it register a fault (audible chime), so
it must never be sent while the PCM is already canceling itself due to a driver brake
press — including the up-to-~1.5s window after the pedal is released in which a hybrid
PCM can still be holding CRUISE_ACTIVE through its brake-blending logic.
"""
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota.carcontroller import BRAKE_CLEAR_MIN_FRAMES, CRUISE_CANCEL_DELAY_FRAMES, MAIN_OFF_CLEAR_MIN_FRAMES

ACC_CONTROL_ADDR = 835  # 0x343; CANCEL_REQ = data[3] & 0x01 (SG_ CANCEL_REQ : 24|1@0+)
LKAS_HUD_ADDR = 1042  # 0x412; TWO_BEEPS = data[1] & 0x10 (SG_ TWO_BEEPS : 12|1@0+): the chime sent with a force-cancel
FINGERPRINT = {i: {} for i in range(7)}


def build_interface(car_name="TOYOTA_RAV4_TSS2"):
  CarInterface = interfaces[car_name]
  CP = CarInterface.get_params(car_name, FINGERPRINT, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CarInterface.get_params_sp(CP, car_name, FINGERPRINT, [], alpha_long=False, is_release_sp=False, docs=False)
  return CarInterface(CP, CP_SP)


class TestToyotaCancelPath(unittest.TestCase):
  def setUp(self):
    self.CI = build_interface()
    self.assertTrue(self.CI.CP.openpilotLongitudinalControl)
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.CI.update([])

  def _set_brake(self, pressed: bool):
    self.CI.CS.out.brakePressed = pressed

  def _step(self, cancel: bool):
    """Run one 10ms control frame; return whether a CANCEL_REQ went out on the bus."""
    CC = structs.CarControl()
    CC.cruiseControl.cancel = cancel
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += int(0.01 * 1e9)
    return any(addr == ACC_CONTROL_ADDR and len(dat) > 3 and (dat[3] & 0x01)
               for addr, dat, _ in msgs)

  def _run(self, n: int, cancel: bool = True):
    return [self._step(cancel) for _ in range(n)]

  def test_short_cancel_transient_is_debounced(self):
    # stalk presses assert cancel for only 1-3 frames: never transmitted
    for burst in (1, 3, CRUISE_CANCEL_DELAY_FRAMES):
      self.assertFalse(any(self._run(burst)), f"{burst}-frame transient must not emit CANCEL_REQ")
      self._run(5, cancel=False)  # release; counter must reset

  def test_sustained_cancel_fires_after_delay(self):
    fired = self._run(3 * CRUISE_CANCEL_DELAY_FRAMES)
    first = fired.index(True)
    # fires once the counter exceeds the delay (ACC_CONTROL is sent at 33Hz, so allow cadence slack)
    self.assertGreaterEqual(first, CRUISE_CANCEL_DELAY_FRAMES)
    self.assertLessEqual(first, CRUISE_CANCEL_DELAY_FRAMES + 3)

  def test_counter_resets_between_episodes(self):
    self._run(2 * CRUISE_CANCEL_DELAY_FRAMES)  # first episode fires
    self._run(5, cancel=False)
    fired = self._run(CRUISE_CANCEL_DELAY_FRAMES)  # second episode must wait the full delay again
    self.assertFalse(any(fired))

  def test_brake_press_suppresses_cancel_indefinitely(self):
    self._set_brake(True)
    self.assertFalse(any(self._run(3 * BRAKE_CLEAR_MIN_FRAMES)),
                     "no CANCEL_REQ may ever be sent while the driver brakes")

  def test_brake_release_cooldown_covers_pcm_hold(self):
    # brake press, then release while the PCM could still be holding CRUISE_ACTIVE:
    # the cancel stays suppressed for BRAKE_CLEAR_MIN_FRAMES after release, then debounces
    self._set_brake(True)
    self._run(10)
    self._set_brake(False)
    self.assertFalse(any(self._run(BRAKE_CLEAR_MIN_FRAMES)),
                     "cancel must stay suppressed during the post-release cooldown")
    fired = self._run(2 * CRUISE_CANCEL_DELAY_FRAMES)
    self.assertTrue(any(fired), "after cooldown + delay a persistent cancel must still fire")


class TestToyotaCancelMainOff(unittest.TestCase):
  """The main switch going off ends the cruise inside the PCM, which can hold CRUISE_ACTIVE for a while after it: no
  force-cancel (and so no chime) while the main switch is off and went off less than MAIN_OFF_CLEAR_MIN_FRAMES ago."""

  def setUp(self):
    self.CI = build_interface()
    self.CC_SP = structs.CarControlSP()
    self.now = 0
    self.CI.update([])
    self.chimes = 0

  def _main(self, on: bool):
    self.CI.CS.out.cruiseState.available = on

  def _step(self, cancel: bool = True):
    CC = structs.CarControl()
    CC.cruiseControl.cancel = cancel
    _, msgs = self.CI.apply(CC.as_reader(), self.CC_SP, self.now)
    self.now += int(0.01 * 1e9)
    self.chimes += sum(1 for addr, dat, _ in msgs if addr == LKAS_HUD_ADDR and len(dat) > 1 and (dat[1] & 0x10))
    return any(addr == ACC_CONTROL_ADDR and len(dat) > 3 and (dat[3] & 0x01) for addr, dat, _ in msgs)

  def _run(self, n: int, cancel: bool = True):
    return [self._step(cancel) for _ in range(n)]

  def _engaged_then_main_off(self):
    self._main(True)
    self._run(50, cancel=False)   # cruising, nothing to cancel
    self._main(False)

  def test_the_window_is_the_brake_rules(self):
    self.assertEqual(MAIN_OFF_CLEAR_MIN_FRAMES, 150)
    self.assertEqual(MAIN_OFF_CLEAR_MIN_FRAMES, BRAKE_CLEAR_MIN_FRAMES)

  def test_main_off_with_the_pcm_still_active_sends_no_cancel_and_no_chime(self):
    # the logged case: CRUISE_ACTIVE for 0.51 s after the main switch went off
    self._engaged_then_main_off()
    self.assertFalse(any(self._run(51)))
    self.assertEqual(self.chimes, 0)
    # and for the whole window
    self.assertFalse(any(self._run(MAIN_OFF_CLEAR_MIN_FRAMES - 51)))
    self.assertEqual(self.chimes, 0)

  def test_without_the_rule_that_case_would_cancel(self):
    # the same frames with the main switch left on: the delay alone does not cover 0.51 s
    self._main(True)
    self._run(50, cancel=False)
    self.assertTrue(any(self._run(51)))
    self.assertGreater(self.chimes, 0)

  def test_after_the_window_a_persistent_cancel_still_fires(self):
    self._engaged_then_main_off()
    self.assertFalse(any(self._run(MAIN_OFF_CLEAR_MIN_FRAMES)))
    fired = self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)
    self.assertTrue(any(fired))
    # the full delay again, not at once (one more held-back frame first, then the 33 Hz ACC_CONTROL cadence)
    self.assertGreaterEqual(fired.index(True), CRUISE_CANCEL_DELAY_FRAMES + 1)
    self.assertLessEqual(fired.index(True), CRUISE_CANCEL_DELAY_FRAMES + 4)
    self.assertGreater(self.chimes, 0)

  def test_main_on_again_inside_the_window_is_todays_cancel(self):
    self._engaged_then_main_off()
    self._run(30)
    self._main(True)
    fired = self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)
    first = fired.index(True)
    self.assertGreaterEqual(first, CRUISE_CANCEL_DELAY_FRAMES)
    self.assertLessEqual(first, CRUISE_CANCEL_DELAY_FRAMES + 3)

  def test_main_off_for_long_or_never_on_does_not_gate(self):
    # never on since the start (the first class runs every case like this)
    fired = self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)
    self.assertLessEqual(fired.index(True), CRUISE_CANCEL_DELAY_FRAMES + 3)
    # off long ago
    self._engaged_then_main_off()
    self._run(MAIN_OFF_CLEAR_MIN_FRAMES + 50, cancel=False)
    fired = self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)
    self.assertLessEqual(fired.index(True), CRUISE_CANCEL_DELAY_FRAMES + 3)

  def test_each_main_off_starts_its_own_window(self):
    self._engaged_then_main_off()
    self._run(MAIN_OFF_CLEAR_MIN_FRAMES + 50, cancel=False)
    self._main(True)
    self._run(20, cancel=False)
    self._main(False)
    self.assertFalse(any(self._run(MAIN_OFF_CLEAR_MIN_FRAMES)))
    self.assertEqual(self.chimes, 0)

  def test_the_window_ends_on_an_exact_frame(self):
    # the frame the main switch goes off and the MAIN_OFF_CLEAR_MIN_FRAMES after it are held back, the next one counts
    self._engaged_then_main_off()
    self._run(MAIN_OFF_CLEAR_MIN_FRAMES + 1)
    self.assertEqual(self.CI.CC.cancel_counter, 0)
    self._step()
    self.assertEqual(self.CI.CC.cancel_counter, 1)

  def test_main_off_inside_the_brake_window_waits_for_both(self):
    self._main(True)
    self._run(50, cancel=False)
    self.CI.CS.out.brakePressed = True
    self._run(10)
    self.CI.CS.out.brakePressed = False
    self._run(BRAKE_CLEAR_MIN_FRAMES - 1)                  # one frame before the brake rule lets go
    self._main(False)
    self.assertFalse(any(self._run(MAIN_OFF_CLEAR_MIN_FRAMES)))
    self.assertEqual(self.chimes, 0)
    self.assertTrue(any(self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)))

  def test_the_brake_rule_is_independent(self):
    self._main(True)
    self._run(50, cancel=False)
    self.CI.CS.out.brakePressed = True
    self._run(10)
    self.CI.CS.out.brakePressed = False
    self.assertFalse(any(self._run(BRAKE_CLEAR_MIN_FRAMES)))       # main on: the brake rule alone holds it back
    self.assertTrue(any(self._run(2 * CRUISE_CANCEL_DELAY_FRAMES + 3)))


if __name__ == "__main__":
  unittest.main()
