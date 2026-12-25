"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class ToyotaFlagsSP(IntFlag):
  SMART_DSU = 1
  RADAR_CAN_FILTER = 2
  ZSS = 4
  STOCK_LONGITUDINAL = 8
  STOP_AND_GO_HACK = 16
  TSS2_SMOOTH = 32
  ENHANCED_BSM = 64
  # HL-FEAT(stock-hud-lat-off): a high bit, far from upstream's next ones (flags is UInt32). It sat on 32, then on 64:
  # upstream took 32 for TSS2_SMOOTH (#440) and 64 for ENHANCED_BSM (#502).
  STOCK_HUD_LAT_OFF = 2 ** 23
  # HL-FEAT(brake-hold): high bits, far from upstream's next ones (flags is UInt32). See brake_hold.py.
  STANDSTILL_BRAKE_HOLD = 2 ** 20      # accelerator hand-back from Toyota's standstill hold
  STANDSTILL_BRAKE_HOLD_RES = 2 ** 21  # RES hand-back as well (only together with STANDSTILL_BRAKE_HOLD)
  # 2**22: retired in r83 (brake-hold dash prompt), never reuse
  # HL-FEAT(low-set-speed): high bits again, see low_set_speed.py. Bits 24-27 above them carry the floor setting as a code
  # and are not members (low_set_speed.FLOOR_FLAGS_MASK): a member is a single bit
  LOW_SET_SPEED = 2 ** 19              # the comma's own cruise ceiling below the car's lowest set speed
  LOW_SET_SPEED_DASH = 2 ** 18         # the dash shows the comma's number (only together with LOW_SET_SPEED)
  # HL-FIX(handback-permit): the next high bit down, see handback.py
  HANDBACK_PERMIT = 2 ** 17            # no brake permission at the hand-back after the accelerator
  # HL-FEAT(angle-steer): the next high bits down, see angle_steer.py
  ANGLE_STEERING = 2 ** 16             # steered by angle (STEERING_LTA) instead of torque (STEERING_LKA)
  ANGLE_STEERING_TORQUE_FEEL = 2 ** 15 # the torque-like hand rule (only together with ANGLE_STEERING)


# kiBP, kiV for the PCM accel PID with TSS2_SMOOTH
TSS2_SMOOTH_KI = ([0., 3., 5., 10., 25., 36.], [0.46, 0.46, 0.31, 0.22, 0.20, 0.19])


class ToyotaSafetyFlagsSP:
  DEFAULT = 0
  UNSUPPORTED_DSU = 1
  GAS_INTERCEPTOR = 2
  ENHANCED_BSM = 4
  # HL-FEAT(brake-hold): CarParamsSP.safetyParam is Int16, so 0x8000 raises in pycapnp and would crash card at car
  # start: 0x4000 is the highest usable bit. The RES path has its own bit so it can be switched off on its own.
  STANDSTILL_BRAKE_HOLD = 0x4000
  STANDSTILL_BRAKE_HOLD_RES = 0x2000
  # HL-FEAT(low-set-speed): the panda lets the comma send the car's own 0x399 frame back with only the dash number lowered
  # (0x40 was the r90 "-" press on 0x361, removed in r93)
  DASH_SPEED = 0x40
  # HL-FEAT(angle-steer): the panda's rules for the Highlander steered by angle, and the torque-like hand rule in place of
  # comma's "no force while the driver pushes 150 or more" (only together with ANGLE_STEERING). 0x08 is left for upstream.
  ANGLE_STEERING = 0x20
  ANGLE_STEERING_TORQUE_FEEL = 0x10
