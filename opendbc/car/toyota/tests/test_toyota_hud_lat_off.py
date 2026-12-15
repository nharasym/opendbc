"""HL-FEAT(stock-hud-lat-off): what the Toyota cluster is told while openpilot is not steering.

Uses a recording packer so the assertions are on the signal VALUES, not on packed bytes --
no DBC needed and no chance of a bit-layout change masking a logic change.
"""
import unittest

from opendbc.car import structs
from opendbc.car.car_helpers import interfaces
from opendbc.car.toyota import toyotacan
from opendbc.sunnypilot.car.toyota.values import ToyotaFlagsSP


class _RecordingPacker:
  def __init__(self):
    self.values: dict = {}
    self.name = None

  def make_can_msg(self, name, bus, values):
    self.name = name
    self.values = dict(values)
    return (name, bus, values)


def _hud(enabled, flag, left_depart=False, right_depart=False, lat_enabled=None, visible=(True, True), stock_hud=None):
  p = _RecordingPacker()
  toyotacan.create_ui_command(p, steer=0, chime=0, left_line=visible[0], right_line=visible[1],
                              left_lane_depart=left_depart, right_lane_depart=right_depart,
                              enabled=enabled, stock_lkas_hud=stock_hud if stock_hud is not None else {},
                              stock_hud_when_lat_off=flag, lat_enabled=lat_enabled)
  return p.values


# what the camera's own LKAS_HUD looks like on bus 2 (only the keys the builder reads)
_CAMERA_HUD = {"LANE_SWAY_FLD": 7, "LANE_SWAY_BUZZER": 0, "LANE_SWAY_WARNING": 0,
               "LANE_SWAY_SENSITIVITY": 2, "LANE_SWAY_TOGGLE": 1, "LDA_ON_MESSAGE": 1}


class TestStockHudWhenLatOff(unittest.TestCase):
  def test_flag_off_is_upstream_even_when_not_steering(self):
    v = _hud(enabled=False, flag=False)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 1, 1, 0)

  def test_flag_on_and_steering_is_the_cameras_centering_state(self):
    # Toyota manual: green symbol (LKAS_STATUS 2) while steering assist is centering; barriers on
    v = _hud(enabled=True, flag=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 1, 2, 1)

  def test_flag_on_and_not_steering_is_the_cameras_lta_off_state(self):
    # measured by toggling the LTA button: OFF = lines 0, LKAS_STATUS 0, barriers 0
    v = _hud(enabled=False, flag=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (0, 0, 0, 0)

  def test_lkas_status_follows_lateral_only_with_the_flag(self):
    assert _hud(enabled=True, flag=True)["LKAS_STATUS"] == 2      # steering: green symbol
    assert _hud(enabled=False, flag=True)["LKAS_STATUS"] == 0     # not steering: symbol off
    assert _hud(enabled=False, flag=False)["LKAS_STATUS"] == 1    # flag off: upstream static 1
    assert _hud(enabled=True, flag=False)["LKAS_STATUS"] == 1     # flag off: never 2

  def test_lane_departure_still_draws_with_lateral_off(self):
    # openpilot's LDW keeps running with LKA off (the owner's call, 2026-10-02): orange line + orange symbol
    v = _hud(enabled=False, flag=True, left_depart=True)
    assert v["LEFT_LINE"] == 3 and v["RIGHT_LINE"] == 0 and v["LKAS_STATUS"] == 3

  def test_departure_symbol_is_orange_in_every_state(self):
    for enabled, lat_enabled in ((True, True), (False, True), (False, False)):
      assert _hud(enabled=enabled, flag=True, lat_enabled=lat_enabled, right_depart=True)["LKAS_STATUS"] == 3
    assert _hud(enabled=True, flag=False, right_depart=True)["LKAS_STATUS"] == 1   # flag off: static
    # the common real case, a departure while steering: orange line + orange symbol, bars stay
    v = _hud(enabled=True, flag=True, lat_enabled=True, right_depart=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 3, 3, 1)

  def test_bars_never_show_on_an_off_cluster(self):
    # latActive can lag a door/belt event by a frame: lat_enabled False must blank the bars too
    v = _hud(enabled=True, flag=True, lat_enabled=False)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (0, 0, 0, 0)
    assert _hud(enabled=True, flag=False, lat_enabled=False)["BARRIERS"] == 1   # flag off: upstream

  def test_lines_follow_model_visibility_like_the_cameras_markers(self):
    # manual: solid while a marker is seen, outline otherwise -- in standby and while steering
    for enabled in (False, True):
      v = _hud(enabled=enabled, flag=True, lat_enabled=True, visible=(True, False))
      assert (v["LEFT_LINE"], v["RIGHT_LINE"]) == (1, 2)
      v = _hud(enabled=enabled, flag=True, lat_enabled=True, visible=(False, False))
      assert (v["LEFT_LINE"], v["RIGHT_LINE"]) == (2, 2)
    # LKA off: nothing drawn whatever the model sees
    v = _hud(enabled=False, flag=True, lat_enabled=False, visible=(True, True))
    assert (v["LEFT_LINE"], v["RIGHT_LINE"]) == (0, 0)

  def test_lka_on_popup_is_never_raised(self):
    # the cluster's "Lane Keep Assist ON" text (LDA_ON_MESSAGE): never, in any state, camera value ignored
    for enabled, lat_enabled in ((True, True), (False, True), (False, False)):
      assert _hud(enabled=enabled, flag=True, lat_enabled=lat_enabled, stock_hud=_CAMERA_HUD)["LDA_ON_MESSAGE"] == 0
    assert _hud(enabled=False, flag=False, stock_hud=_CAMERA_HUD)["LDA_ON_MESSAGE"] == 0

  def test_lane_sway_passthrough_is_untouched(self):
    v = _hud(enabled=False, flag=True, lat_enabled=True, stock_hud=dict(_CAMERA_HUD, LANE_SWAY_WARNING=2))
    assert v["LANE_SWAY_WARNING"] == 2

  def test_default_kwarg_keeps_old_call_sites_working(self):
    p = _RecordingPacker()
    toyotacan.create_ui_command(p, 0, 0, True, True, False, False, False, {})
    assert p.values["LEFT_LINE"] == 1 and p.values["LKAS_STATUS"] == 1


def _acc(stock_idle, lead=True, permit=True, standstill_req=False, cancel=False, accel=0.0):
  p = _RecordingPacker()
  toyotacan.create_accel_command(p, accel, cancel, permit, standstill_req, lead, 1, False, 0, stock_idle=stock_idle)
  assert p.name == "ACC_CONTROL"
  return p.values


class TestLkaOnButNotSteering(unittest.TestCase):
  """Road test 2026-10-02: with LKA on, the symbol and lines vanished at a stop and during a turn
  signal, because CC.latActive drops there. Stock keeps them. lat_enabled carries 'switched on'."""

  def test_standstill_with_lka_on_is_the_cameras_standby_state(self):
    # parked capture: lines 2 / status 1 / bars 0 -- the 2 is "no marker seen", so model visibility off
    v = _hud(enabled=False, flag=True, lat_enabled=True, visible=(False, False))
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (2, 2, 1, 0)
    # rolling in standby with markers seen: solid lines, white symbol, no bars
    v = _hud(enabled=False, flag=True, lat_enabled=True, visible=(True, True))
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 1, 1, 0)

  def test_turn_signal_pause_keeps_the_symbol(self):
    # blinker-pause: latActive False, mads.enabled True -> same standby state, symbol stays
    assert _hud(enabled=False, flag=True, lat_enabled=True)["LKAS_STATUS"] == 1

  def test_lka_switched_off_is_still_the_off_state(self):
    v = _hud(enabled=False, flag=True, lat_enabled=False)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (0, 0, 0, 0)

  def test_steering_is_the_centering_state(self):
    v = _hud(enabled=True, flag=True, lat_enabled=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 1, 2, 1)

  def test_lat_enabled_none_means_same_as_enabled(self):
    # other call sites that never pass lat_enabled keep the two-state behavior
    assert _hud(enabled=False, flag=True)["LKAS_STATUS"] == 0
    assert _hud(enabled=True, flag=True)["LKAS_STATUS"] == 2

  def test_departure_still_wins_in_standby(self):
    v = _hud(enabled=False, flag=True, lat_enabled=True, left_depart=True, visible=(False, False))
    assert v["LEFT_LINE"] == 3 and v["RIGHT_LINE"] == 2 and v["LKAS_STATUS"] == 3

  def test_flag_off_ignores_lat_enabled(self):
    v = _hud(enabled=False, flag=False, lat_enabled=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (1, 1, 1, 0)

  def test_flag_off_is_upstream_for_departure_and_outline_lines(self):
    # upstream: departure line 3, not-visible line 2, symbol static 1
    v = _hud(enabled=True, flag=False, left_depart=True)
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (3, 1, 1, 1)
    v = _hud(enabled=False, flag=False, visible=(False, True))
    assert (v["LEFT_LINE"], v["RIGHT_LINE"], v["LKAS_STATUS"], v["BARRIERS"]) == (2, 1, 1, 0)


class TestStockIdleAccControl(unittest.TestCase):
  def test_default_is_upstream(self):
    v = _acc(stock_idle=False)
    assert (v["MINI_CAR"], v["PERMIT_BRAKING"], v["RELEASE_STANDSTILL"], v["ALLOW_LONG_PRESS"]) == (True, True, True, 1)

  def test_idle_matches_stock_no_lead_tuple(self):
    # stock ADAS module's dominant idle frame: ACC_TYPE=1 ALLOW_LONG_PRESS=3, state bits 0
    v = _acc(stock_idle=True)
    assert (v["PERMIT_BRAKING"], v["RELEASE_STANDSTILL"], v["ALLOW_LONG_PRESS"], v["ACC_CUT_IN"], v["DISTANCE"]) == (0, 0, 3, 0, 0)
    assert v["ACC_TYPE"] == 1

  def test_idle_keeps_mini_car_so_low_speed_set_still_engages(self):
    # upstream's lead = leadVisible or vEgo < 12 exists so ACC can be engaged; never zero it
    assert _acc(stock_idle=True, lead=True)["MINI_CAR"] is True
    assert _acc(stock_idle=True, lead=False)["MINI_CAR"] is False

  def test_idle_never_touches_accel_or_cancel(self):
    # a non-zero accel so a regression that zeroes ACCEL_CMD cannot hide behind 0.0
    v = _acc(stock_idle=True, cancel=True, accel=1.234)
    assert v["CANCEL_REQ"] is True and v["ACCEL_CMD"] == 1.234


# ---- CarController-level: the call-site gating on the real Highlander interface ----

ACC_CONTROL_ADDR = 0x343
_FP = {i: {} for i in range(7)}


def _sig(dat, s, L):
  # DBC Motorola start bit s (MSB) -> value; same formula as the log decoder
  D = int.from_bytes(bytes(dat).ljust(8, b"\0")[:8], "big")
  p = 8 * (s // 8) + 7 - (s % 8)
  return (D >> (64 - p - L)) & ((1 << L) - 1)


def _build(flag: bool):
  name = "TOYOTA_HIGHLANDER_TSS2"
  CI = interfaces[name]
  CP = CI.get_params(name, _FP, [], alpha_long=False, is_release=False, docs=False)
  CP_SP = CI.get_params_sp(CP, name, _FP, [], alpha_long=False, is_release_sp=False, docs=False)
  if flag:
    CP_SP.flags |= ToyotaFlagsSP.STOCK_HUD_LAT_OFF.value
  ci = CI(CP, CP_SP)
  assert ci.CP.openpilotLongitudinalControl
  ci.update([])
  return ci


def _acc_bits(ci, enabled: bool, pcm_cruise: bool, frames: int = 8):
  """Drive a few 10 ms frames; return (PERMIT_BRAKING, RELEASE_STANDSTILL, ALLOW_LONG_PRESS) of the last ACC_CONTROL."""
  ci.CS.out.cruiseState.enabled = pcm_cruise
  last = None
  for i in range(frames):
    CC = structs.CarControl()
    CC.enabled = enabled
    CC.longActive = enabled
    _, msgs = ci.apply(CC.as_reader(), structs.CarControlSP(), int(i * 0.01 * 1e9))
    for addr, dat, _ in msgs:
      if addr == ACC_CONTROL_ADDR:
        last = (_sig(dat, 30, 1), _sig(dat, 31, 1), _sig(dat, 17, 2))
  assert last is not None, "ACC_CONTROL was never sent"
  return last


class TestStockIdleCallSite(unittest.TestCase):
  def test_flag_off_is_upstream_when_idle(self):
    assert _acc_bits(_build(False), enabled=False, pcm_cruise=False) == (1, 1, 1)

  def test_flag_on_idle_sends_stock_bits(self):
    assert _acc_bits(_build(True), enabled=False, pcm_cruise=False) == (0, 0, 3)

  def test_flag_on_but_pcm_cruise_engaged_is_upstream(self):
    # brake-blend window / cancel frames: PCM still has cruise, openpilot does not -> upstream bits
    assert _acc_bits(_build(True), enabled=False, pcm_cruise=True) == (1, 1, 1)

  def test_flag_on_and_openpilot_engaged_is_upstream(self):
    assert _acc_bits(_build(True), enabled=True, pcm_cruise=True) == (1, 1, 1)


def _hud_sends(ci, mads_enabled: bool, gear, belt_ok=True, door_closed=True, pbrake=False, frames: int = 25,
               lat_active=False, depart=False, visible=(True, True), mads_available=True, cc_enabled=False):
  """Drive frames; return every LKAS_HUD sent as (controller frame, (LEFT_LINE, RIGHT_LINE, LKAS_STATUS, BARRIERS,
  LDA_ON_MESSAGE)). Bit positions per the DBC: LEFT 5|2, RIGHT 3|2, STATUS 7|2, BARRIERS 1|2, LDA_ON_MESSAGE 31|2."""
  ci.CS.out.gearShifter = gear
  ci.CS.out.seatbeltUnlatched = not belt_ok
  ci.CS.out.doorOpen = not door_closed
  ci.CS.out.parkingBrake = pbrake
  sends = []
  for i in range(frames):
    CC = structs.CarControl()
    CC.enabled = cc_enabled
    CC.latActive = lat_active
    CC.hudControl.leftLaneDepart = depart
    CC.hudControl.leftLaneVisible = visible[0]
    CC.hudControl.rightLaneVisible = visible[1]
    CC_SP = structs.CarControlSP()
    CC_SP.mads.available = mads_available
    CC_SP.mads.enabled = mads_enabled
    frame = ci.CC.frame
    _, msgs = ci.apply(CC.as_reader(), CC_SP, int(i * 0.01 * 1e9))
    for addr, dat, _ in msgs:
      if addr == 0x412:
        sends.append((frame, (_sig(dat, 5, 2), _sig(dat, 3, 2), _sig(dat, 7, 2), _sig(dat, 1, 2), _sig(dat, 31, 2))))
  return sends


def _hud_bits(ci, *args, **kwargs):
  """The last LKAS_HUD's bits over the driven frames (sent every 20 frames, plus at once when the symbol changes)."""
  sends = _hud_sends(ci, *args, **kwargs)
  assert sends, "LKAS_HUD was never sent"
  return sends[-1][1]


def _hud_status(ci, *args, **kwargs):
  return _hud_bits(ci, *args, **kwargs)[2]


class TestHalfWayStateInParkOrUnbuckled(unittest.TestCase):
  """Road test 2026-10-02 photos: LKA button pressed in Park / unbuckled drew the symbol and road
  scene (standby bytes) although nothing could engage. Stock shows OFF there. The symbol must
  follow 'LKA on AND car drivable'."""
  GS = structs.CarState.GearShifter

  def test_park_with_lka_on_shows_off(self):
    assert _hud_status(_build(True), True, self.GS.park) == 0

  def test_reverse_and_neutral_show_off(self):
    assert _hud_status(_build(True), True, self.GS.reverse) == 0
    assert _hud_status(_build(True), True, self.GS.neutral) == 0

  def test_unbuckled_in_drive_shows_off(self):
    assert _hud_status(_build(True), True, self.GS.drive, belt_ok=False) == 0

  def test_door_open_or_park_brake_show_off(self):
    assert _hud_status(_build(True), True, self.GS.drive, door_closed=False) == 0
    assert _hud_status(_build(True), True, self.GS.drive, pbrake=True) == 0

  def test_drive_buckled_with_lka_on_shows_standby_symbol(self):
    # latActive False (not steering) but LKA on and drivable -> standby: symbol stays
    assert _hud_status(_build(True), True, self.GS.drive) == 1

  def test_lka_off_in_drive_shows_off(self):
    assert _hud_status(_build(True), False, self.GS.drive) == 0

  def test_flag_off_is_upstream_static_1_regardless(self):
    assert _hud_status(_build(False), True, self.GS.park) == 1
    assert _hud_status(_build(False), True, self.GS.drive, lat_active=True) == 1
    assert _hud_status(_build(False), True, self.GS.drive, depart=True) == 1


class TestSymbolColourThroughTheCarController(unittest.TestCase):
  """The green/orange symbol states reach the wire from CC.latActive and the LDW flags."""
  GS = structs.CarState.GearShifter

  def test_steering_in_drive_is_green(self):
    assert _hud_status(_build(True), True, self.GS.drive, lat_active=True) == 2

  def test_departure_is_orange_even_with_lka_off(self):
    assert _hud_status(_build(True), True, self.GS.drive, depart=True) == 3
    assert _hud_status(_build(True), False, self.GS.drive, depart=True) == 3


class TestLinesThroughTheCarController(unittest.TestCase):
  """hudControl.left/rightLaneVisible reach the wire on the right sides (the call site passes them
  positionally; a swap used to be invisible because both were always True)."""
  GS = structs.CarState.GearShifter

  def test_left_seen_only_in_standby(self):
    assert _hud_bits(_build(True), True, self.GS.drive, visible=(True, False))[:4] == (1, 2, 1, 0)

  def test_right_seen_only_while_steering(self):
    assert _hud_bits(_build(True), True, self.GS.drive, lat_active=True, visible=(False, True))[:4] == (2, 1, 2, 1)

  def test_lka_off_draws_nothing_whatever_is_seen(self):
    assert _hud_bits(_build(True), False, self.GS.drive, visible=(True, True))[:4] == (0, 0, 0, 0)

  def test_flag_off_keeps_upstream_solid_lines_whatever_the_model_sees(self):
    # controlsd's visibility feed is fork-wide; with the flag off the Toyota call site ignores it
    assert _hud_bits(_build(False), True, self.GS.drive, visible=(False, False))[:4] == (1, 1, 1, 0)
    assert _hud_bits(_build(False), True, self.GS.drive, lat_active=True, visible=(False, True))[:4] == (1, 1, 1, 1)

  def test_symbol_changes_are_sent_at_once_like_the_camera(self):
    GS = self.GS
    ci = _build(True)
    _hud_bits(ci, False, GS.drive, frames=5)                           # last cadence send at frame 0
    sends = _hud_sends(ci, True, GS.drive, frames=1)                   # the on-edge is frame 5
    assert sends and sends[0][0] == 5 and sends[0][1][2] == 1
    sends = _hud_sends(ci, False, GS.drive, frames=1)                  # the off-edge is frame 6
    assert sends and sends[0][0] == 6 and sends[0][1][2] == 0
    sends = _hud_sends(ci, True, GS.park, frames=1)                    # LKA on but Park: symbol stays off, no send
    assert sends == []
    ci = _build(False)                                                 # flag off: cadence only, like upstream
    _hud_bits(ci, False, GS.drive, frames=5)
    assert _hud_sends(ci, True, GS.drive, frames=1) == []

  def test_lka_on_popup_never_reaches_the_wire(self):
    GS = self.GS
    for flag in (True, False):
      ci = _build(flag)
      ci.CS.lkas_hud["LDA_ON_MESSAGE"] = 1                               # camera pulsing: ignored
      _hud_bits(ci, False, GS.drive, frames=5)
      for _, bits in _hud_sends(ci, True, GS.drive, frames=700):       # on-edge and 7 s after it
        assert bits[4] == 0


# ---- HL-FIX(hud-alert-debounce): the cluster's 'hold the wheel' pictogram ignores sub-0.5 s blips ----

LKAS_HUD_ADDR = 0x412
VisualAlert = structs.CarControl.HUDControl.VisualAlert
DEBOUNCE = 50  # frames at 100 Hz == 0.5 s (carcontroller.HUD_STEER_ALERT_DEBOUNCE_FRAMES)


def _alert_sends(ci, pattern):
  """pattern: [(VisualAlert, frames), ...] driven in order. Returns every LKAS_HUD sent as
  (controller frame, LDA_ALERT). The controller sends LKAS_HUD at 5 Hz and asap on an alert edge,
  so the frame of the first send carrying a new value IS the frame the controller changed its mind."""
  sends = []
  i = 0
  for visual, n in pattern:
    for _ in range(n):
      CC = structs.CarControl()
      CC.hudControl.visualAlert = visual
      frame = ci.CC.frame
      _, msgs = ci.apply(CC.as_reader(), structs.CarControlSP(), int(i * 0.01 * 1e9))
      for addr, dat, _ in msgs:
        if addr == LKAS_HUD_ADDR:
          sends.append((frame, _sig(dat, 9, 2)))
      i += 1
  assert sends, "LKAS_HUD was never sent"
  return sends


def _first(sends, value, after=-1):
  return min(f for f, a in sends if a == value and f > after)


class TestSteerAlertDebounce(unittest.TestCase):
  def test_the_measured_dm_flicker_never_reaches_the_cluster(self):
    # 0.2 s on / 0.15 s off, eight times: the trip's 'Touch Steering Wheel' blips
    sends = _alert_sends(_build(False), [(VisualAlert.steerRequired, 20), (VisualAlert.none, 15)] * 8)
    assert all(a == 0 for _, a in sends)

  def test_a_steady_alert_shows_after_half_a_second_and_asap(self):
    sends = _alert_sends(_build(False), [(VisualAlert.steerRequired, 120)])
    assert _first(sends, 1) == DEBOUNCE - 1  # the frame the debounce completes, not the next 5 Hz slot
    assert all(a == 1 for f, a in sends if f >= DEBOUNCE - 1)

  def test_the_release_is_debounced_too(self):
    sends = _alert_sends(_build(False), [(VisualAlert.steerRequired, 100), (VisualAlert.none, 100)])
    on = _first(sends, 1)
    assert _first(sends, 0, after=on) == 100 + DEBOUNCE - 1
    assert all(a == 0 for f, a in sends if f >= 100 + DEBOUNCE - 1)

  def test_a_burst_with_short_gaps_is_one_steady_pictogram(self):
    # on 0.6 s, off 0.15 s, three times, then off for good: raw edges at 60/75/135/150/210
    pattern = [(VisualAlert.steerRequired, 60), (VisualAlert.none, 15)] * 3 + [(VisualAlert.none, 100)]
    sends = _alert_sends(_build(False), pattern)
    on = _first(sends, 1)
    assert on == DEBOUNCE - 1
    assert _first(sends, 0, after=on) == 210 + DEBOUNCE - 1  # the gaps never went out; only the final off did

  def test_a_blip_just_under_the_threshold_is_dropped_and_just_over_shows(self):
    assert all(a == 0 for _, a in _alert_sends(_build(False), [(VisualAlert.steerRequired, DEBOUNCE - 1), (VisualAlert.none, 100)]))
    sends = _alert_sends(_build(False), [(VisualAlert.steerRequired, DEBOUNCE), (VisualAlert.none, 100)])
    assert _first(sends, 1) == DEBOUNCE - 1

  def test_lane_departure_visual_is_immediate(self):
    sends = _alert_sends(_build(False), [(VisualAlert.none, 7), (VisualAlert.ldw, 10)])
    assert _first(sends, 1) == 7

  def test_fcw_still_sends_asap_and_never_draws_the_pictogram(self):
    sends = _alert_sends(_build(False), [(VisualAlert.none, 7), (VisualAlert.fcw, 10)])
    assert any(f == 7 for f, _ in sends)  # the asap UI send on the FCW edge
    assert all(a == 0 for _, a in sends)


class TestToyotaFlagsSPBits(unittest.TestCase):
  """HL-FEAT(stock-hud-lat-off): upstream has twice taken the bit this fork used for STOCK_HUD_LAT_OFF: 32 for
  TSS2_SMOOTH (opendbc #440), then 64 for ENHANCED_BSM (#502). IntFlag turns a duplicate value into a silent alias,
  so the two features would share one bit: the HUD flag would also switch on the smooth-tune PID, or the blind-spot
  polling on 0x750. Pin every member to its own bit, and the fork's flag to a high bit far from upstream's next ones."""

  def test_every_flag_is_a_distinct_power_of_two(self):
    values = {name: member.value for name, member in ToyotaFlagsSP.__members__.items()}  # aliases included
    self.assertEqual(len(set(values.values())), len(values), f"duplicate flag bits: {values}")
    for name, value in values.items():
      self.assertTrue(value > 0 and value & (value - 1) == 0, f"{name} = {value} is not a single bit")
      self.assertLess(value, 2 ** 32, f"{name} = {value} does not fit CarParamsSP.flags (UInt32)")

  def test_stock_hud_lat_off_keeps_its_own_bit(self):
    self.assertNotEqual(ToyotaFlagsSP.STOCK_HUD_LAT_OFF.value, ToyotaFlagsSP.TSS2_SMOOTH.value)
    self.assertNotEqual(ToyotaFlagsSP.STOCK_HUD_LAT_OFF.value, ToyotaFlagsSP.ENHANCED_BSM.value)
    self.assertEqual(ToyotaFlagsSP.STOCK_HUD_LAT_OFF.value, 2 ** 23)
