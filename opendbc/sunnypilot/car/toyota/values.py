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


# kiBP, kiV for the PCM accel PID with TSS2_SMOOTH
TSS2_SMOOTH_KI = ([0., 3., 5., 10., 25., 36.], [0.46, 0.46, 0.31, 0.22, 0.20, 0.19])


class ToyotaSafetyFlagsSP:
  DEFAULT = 0
  UNSUPPORTED_DSU = 1
  GAS_INTERCEPTOR = 2
  ENHANCED_BSM = 4
