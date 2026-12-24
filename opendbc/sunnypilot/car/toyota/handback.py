"""
HL-FIX(handback-permit): "No Brake Tap After Gas", no brake permission at the hand-back after the accelerator.

ACC_CONTROL (0x343) carries PERMIT_BRAKING: while it is set the car's cruise computer (PCM) may use the brakes to reach
the acceleration it is sent. The car controller sets it whenever openpilot is not controlling the speed, which is the
whole time the driver's foot is on the accelerator with cruise engaged, and after the foot lifts the command restarts at
0 and climbs 0.12 m/s^2 per frame. So the foot always lifts onto "brakes permitted, command about 0", and at low speed
the hybrid's PCM answers with the brake: measured, the first brake force comes a median 0.03 s after the lift, 360 to
2,240 N for 0.07 to 0.3 s even when the bit clears within 0.08 to 0.25 s. After a tap on the accelerator at a stop sign
that is the brake coming back as the car pulls away. Under the foot the PCM never starts braking, with the bit set or
not, and the car's own camera keeps the bit clear there.

The rule, one step per ACC_CONTROL frame (33 Hz), after the car controller's own rule has decided the bit:

  armed    cruise engaged (CarControl.enabled) and no cancel request in this frame
           and the PCM in its plain active cruise state (PCM_CRUISE.CRUISE_STATE 8) for PCM_ACTIVE_FRAMES without a
             break: not in or just out of its standstill hold (7, then 11), not just engaged, not just after a cancel
           and the car below MAX_V
           and the road not steeper downhill than MIN_PITCH_ACCEL (there the bit would come back after the grace
             anyway: a free roll and then a firmer correction is worse than the brake the car gives today)
  not armed:   the car controller's bit, untouched; nothing is kept. (That bit is the car controller's own decision for
               the frame. Inside its 0.2 to 0.3 band it keeps the last value sent, which can be this rule's "clear".)
  armed, the accelerator pressed and openpilot not controlling the speed:
               bit clear; GRACE_FRAMES are counted from the last such frame
  armed, within the grace:
               bit set only while long control is stopping, or openpilot controls the speed and asks for less than
               BRAKE_REQ; clear otherwise (the frames before long control is back included). A milder request to
               slow, between BRAKE_REQ and the car controller's 0.2, gets its brake permission when the grace ends
  armed, after the grace:
               the car controller's bit, untouched. Its rule keeps the bit as it was inside its 0.2 to 0.3 band, and
               it now enters that band from "clear", so a request that stays in the band keeps the bit clear, also
               once the car is above MAX_V (the request is to speed up for as long as that lasts)

What it costs: when openpilot wants to stop or slow hard at the hand-back, the bit rises in the frame that request
reaches the car controller, but the PCM then has to act on a bit that has just risen instead of one that was already
set. Three examples exist (0.06, 0.10 and 0.16 s from the bit to brake force), so brake force may start about a tenth
of a second later than today. That is why the rule is limited to low speed and sits behind a switch.

Every input that is not a number reads as "not armed" or "permit", never as "clear": the comparisons are written so that
NaN falls on the car controller's side.

Latched at car start: ToyotaFlagsSP.HANDBACK_PERMIT, from the setting ToyotaGasReleaseNoBrake (sunnypilot/car/interfaces.py
_initialize_toyota_handback), only on the car class it was measured on. Without the flag the car controller has no rule
object and sends exactly what it sent before.
"""

GRACE_FRAMES = 8           # ACC_CONTROL frames (0.24 s) after the last frame with the foot down. On a 2 degree downgrade
                           # the command needs 1 frame of lag, 2 of the plan made under the foot and 5 of wind-up to pass 0.3
BRAKE_REQ = -0.3           # m/s^2: within the grace, a request below this is openpilot asking to slow. The plan made under
                           # the foot can read -0.11 standing (the model's own value) and is used for the first frames
MAX_V = 6.7                # m/s (15 mph): every measured brake tap was at 14 mph or less, and a late brake costs distance with speed
MIN_PITCH_ACCEL = -0.4     # m/s^2 of the car controller's downhill term (about 2.3 degrees): steeper stands the rule down
PCM_ACTIVE = 8             # PCM_CRUISE.CRUISE_STATE: cruise active, no standstill hold
PCM_ACTIVE_FRAMES = 66     # ACC_CONTROL frames (2 s) in that state without a break before the rule arms


class HandbackPermit:
  """One per drive, owned by the Toyota car controller. update() once per ACC_CONTROL frame."""

  def __init__(self):
    self.grace = 0
    self.pcm_active_frames = 0

  def update(self, permit: bool, enabled: bool, gas_pressed: bool, long_active: bool, stopping: bool, accel: float,
             v_ego: float, accel_due_to_pitch: float, pcm_acc_status: int) -> bool:
    """permit: the car controller's own decision for this frame. Returns the bit to send."""
    if enabled and pcm_acc_status == PCM_ACTIVE:
      self.pcm_active_frames = min(self.pcm_active_frames + 1, PCM_ACTIVE_FRAMES)
    else:
      self.pcm_active_frames = 0
    armed = (bool(enabled) and self.pcm_active_frames >= PCM_ACTIVE_FRAMES and
             v_ego < MAX_V and accel_due_to_pitch >= MIN_PITCH_ACCEL)
    if not armed:
      self.grace = 0
      return bool(permit)
    if gas_pressed and not long_active:
      self.grace = GRACE_FRAMES
      return False
    if self.grace > 0:
      self.grace -= 1
      return bool(stopping or (long_active and not accel >= BRAKE_REQ))
    return bool(permit)
