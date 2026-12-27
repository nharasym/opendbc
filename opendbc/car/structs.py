from dataclasses import dataclass as _dataclass, field, is_dataclass
from enum import Enum, StrEnum as _StrEnum, auto
from typing import dataclass_transform, get_origin

import os
import capnp
from opendbc.car.common.basedir import BASEDIR

capnp.remove_import_hook()
car = capnp.load(os.path.join(BASEDIR, "car.capnp"), imports=[BASEDIR])

CarState = car.CarState
RadarData = car.RadarData
CarControl = car.CarControl
CarParams = car.CarParams

CarStateT = capnp.lib.capnp._StructModule
RadarDataT = capnp.lib.capnp._StructModule
CarControlT = capnp.lib.capnp._StructModule
CarParamsT = capnp.lib.capnp._StructModule

# sunnypilot structs

AUTO_OBJ = object()


def auto_field():
  return AUTO_OBJ


@dataclass_transform()
def auto_dataclass(cls=None, /, **kwargs):
  cls_annotations = cls.__dict__.get('__annotations__', {})
  for name, typ in cls_annotations.items():
    current_value = getattr(cls, name)
    if current_value is AUTO_OBJ:
      origin_typ = get_origin(typ) or typ
      if isinstance(origin_typ, str):
        raise TypeError(f"Forward references are not supported for auto_field: '{origin_typ}'. Use a default_factory with lambda instead.")
      elif origin_typ in (int, float, str, bytes, list, tuple, bool) or is_dataclass(origin_typ):
        setattr(cls, name, field(default_factory=origin_typ))
      elif issubclass(origin_typ, Enum):  # first enum is the default
        setattr(cls, name, field(default=next(iter(origin_typ))))
      else:
        raise TypeError(f"Unsupported type for auto_field: {origin_typ}")

  # TODO: use slots, this prevents accidentally setting attributes that don't exist
  return _dataclass(cls, **kwargs)


class StrEnum(_StrEnum):
  @staticmethod
  def _generate_next_value_(name, start, count, last_values):
    # auto() defaults to name.lower()
    return name


@auto_dataclass
class CarParamsSP:
  flags: int = auto_field()        # flags for car specific quirks
  safetyParam: int = auto_field()  # flags for custom safety flags
  pcmCruiseSpeed: bool = auto_field()
  intelligentCruiseButtonManagementAvailable: bool = auto_field()
  enableGasInterceptor: bool = auto_field()

  neuralNetworkLateralControl: 'CarParamsSP.NeuralNetworkLateralControl' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl())

  @auto_dataclass
  class NeuralNetworkLateralControl:
    model: 'CarParamsSP.NeuralNetworkLateralControl.Model' = field(default_factory=lambda: CarParamsSP.NeuralNetworkLateralControl.Model())
    fuzzyFingerprint: bool = auto_field()

    @auto_dataclass
    class Model:
      path: str = auto_field()
      name: str = auto_field()


@auto_dataclass
class ModularAssistiveDrivingSystem:
  state: 'ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState' = field(
    default_factory=lambda: ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState.disabled
  )
  enabled: bool = auto_field()
  active: bool = auto_field()
  available: bool = auto_field()

  class ModularAssistiveDrivingSystemState(StrEnum):
    disabled = auto()
    paused = auto()
    enabled = auto()
    softDisabling = auto()
    overriding = auto()


@auto_dataclass
class IntelligentCruiseButtonManagement:
  state: 'IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState.inactive
  )
  sendButton: 'IntelligentCruiseButtonManagement.SendButtonState' = field(
    default_factory=lambda: IntelligentCruiseButtonManagement.SendButtonState.none
  )
  vTarget: float = auto_field()

  class IntelligentCruiseButtonManagementState(StrEnum):
    inactive = auto()
    preActive = auto()
    increasing = auto()
    decreasing = auto()
    holding = auto()

  class SendButtonState(StrEnum):
    none = auto()
    increase = auto()
    decrease = auto()


@auto_dataclass
class LeadData:
  dRel: float = auto_field()
  yRel: float = auto_field()
  vRel: float = auto_field()
  aRel: float = auto_field()
  vLead: float = auto_field()
  dPath: float = auto_field()
  vLat: float = auto_field()
  vLeadK: float = auto_field()
  aLeadK: float = auto_field()
  fcw: bool = auto_field()
  status: bool = auto_field()
  aLeadTau: float = auto_field()
  modelProb: float = auto_field()
  radar: bool = auto_field()
  radarTrackId: int = auto_field()

  aLeadDEPRECATED: float = auto_field()


@auto_dataclass
class CarControlSP:
  mads: 'ModularAssistiveDrivingSystem' = field(default_factory=lambda: ModularAssistiveDrivingSystem())
  params: list['CarControlSP.Param'] = auto_field()
  leadOne: 'LeadData' = field(default_factory=lambda: LeadData())
  leadTwo: 'LeadData' = field(default_factory=lambda: LeadData())
  intelligentCruiseButtonManagement: 'IntelligentCruiseButtonManagement' = field(default_factory=lambda: IntelligentCruiseButtonManagement())
  speedLimitResolved: float = auto_field()
  # HL-FEAT(brake-hold): selfdrived's hand-back is armed, or its re-engage window is open with nothing blocking the engage
  # (sunnypilot/selfdrive/car/brake_hold_resume.py). The Toyota car controller holds back its cancel only while this is
  # set; missing or unpublished reads False, which is today's cancel
  brakeHoldReady: bool = auto_field()
  # HL-FEAT(torque-cap): cap 1's limit state (openpilot sunnypilot/selfdrive/controls/lib/torque_cap.py), every frame. The
  # Toyota car controller reads it for the standby trip; a missing or unpublished state reads inert, which is today
  torqueCap: 'CarControlSP.TorqueCap' = field(default_factory=lambda: CarControlSP.TorqueCap())

  class TorqueCapState(StrEnum):
    inert = auto()  # the setting is at 1500 or not for this car: cap 1 sets nothing
    raised = auto()  # both sides at L / 1500
    eased = auto()  # at least one side lowered to 1.0 by the opposing driver
    heldTune = auto()  # the setting is active but the tune is not v0 or NNLC is on: cap 1 stays at 1.0
    endedFault = auto()  # a latch tripped this drive: both sides at 1.0 and the setting stored back to 1500
    endedStandby = auto()
    endedCollapse = auto()

  @auto_dataclass
  class TorqueCap:
    state: 'CarControlSP.TorqueCapState' = field(default_factory=lambda: CarControlSP.TorqueCapState.inert)
    limit: int = auto_field()  # L latched at this start (1500 when the setting is not active; 0 = never published)
    left: float = auto_field()  # cap 1's left-side limit in units of 1500 (1.0 = today's limit)
    right: float = auto_field()  # cap 1's right-side limit in units of 1500
    wheel: int = auto_field()  # HL-FEAT(wheel-limit): the wheel limit latched at this start, deg (0 on a torque-steered drive)
    wheelEnded: bool = auto_field()  # HL-FEAT(wheel-limit): a raised wheel limit has ended for this drive, 95 again

  @auto_dataclass
  class Param:
    key: str = auto_field()
    value: bytes = auto_field()
    type: 'CarControlSP.ParamType' = field(
      default_factory=lambda: CarControlSP.ParamType.string
    )

  class ParamType(StrEnum):
    string = auto()
    bool = auto()
    int = auto()
    float = auto()
    time = auto()
    json = auto()
    bytes = auto()


@auto_dataclass
class CarStateSP:
  speedLimit: float = auto_field()
  # factory BSM fast-approaching bits, kept distinct from left/rightBlindspot (which upstream
  # ORs both ADJACENT and APPROACHING into) so consumers can key on closing traffic alone
  leftBlindspotApproaching: bool = auto_field()
  rightBlindspotApproaching: bool = auto_field()
  # HL-FEAT(brake-hold): the PCM left its standstill hold under the hand-back rule (opendbc/sunnypilot/car/toyota/brake_hold.py,
  # the panda's twin) in this update or the last BRAKE_HOLD_GRANT_PUBLISH_FRAMES - 1, with no brake press since;
  # selfdrived opens its re-engage window on it
  brakeHoldExitGrant: bool = auto_field()
  # HL-FEAT(torque-cap): Toyota EPS_STATUS LKA_STATE as received (1 = standby, which is not a fault flag), for controlsd's
  # standby latch and the drive analysis
  epsLkaState: int = auto_field()
  # HL-FEAT(low-set-speed): Toyota 0x361 (DBC CLUTCH) byte0 bit4 SET/- and bit5 RES/+ as received: the cruise computer's own
  # report of the lever (it also carries main-on and cruise-active), no checksum or counter, ~15.5 Hz. Filled only while
  # Cruise Below 18 is latched on (False otherwise, and 0.3 s after the last 0x361 frame)
  cruiseLeverMinus: bool = auto_field()
  cruiseLeverPlus: bool = auto_field()
  # HL-FEAT(low-set-speed): the comma's own cruise ceiling while it holds a speed under the car's own number (below 18 mph,
  # and since r93 above it too): as the true speed (m/s, like cruiseState.speed) and as the number to show (m/s in the
  # dash's units, like cruiseState.speedCluster). Both are 0 unless a low speed is held with the car's cruise active
  cruiseLowSpeed: float = auto_field()
  cruiseLowSpeedCluster: float = auto_field()
  # HL-FEAT(low-set-speed): the number the comma shows on the dash in this update, whole mph, 0 = the car's own number
  # stands (opendbc/sunnypilot/car/toyota/low_set_speed.py, THE DASH NUMBER; the car controller sends exactly this one).
  # 0 unless the dash switch is latched on. (cruiseLowMinusPress, the r90 "-" press, was removed in r93)
  cruiseLowDash: int = auto_field()
  # HL-FEAT(stop-sign): the car camera reports a stop sign (0x36D byte 3 == 0x71, frame under 2.5 s old;
  # opendbc/sunnypilot/car/toyota/road_sign.py), and that byte as received while fresh (0 otherwise), for the logs
  stopSignCam: bool = auto_field()
  roadSignCode: int = auto_field()
  # HL-FEAT(slip-pause): the car's slip indicator rule (opendbc/sunnypilot/car/toyota/slip_pause.py), filled on the measured
  # car only. As received, on every drive whatever the SlipPause setting: the 3-bit slip indicator value of 0x3B7 (0 = light
  # off, and 0 once that message is stale) and the two reference bits of 0x226 (bit 36 "stability control active", bit 59
  # "ABS active": both unproven on this car)
  slipLamp: int = auto_field()
  slipVscBit: bool = auto_field()
  slipAbsBit: bool = auto_field()
  # HL-FEAT(slip-pause): the rule's two results, False with the SlipPause setting off: controlsd stops steering while
  # slipPause, the Toyota car controller asks the car to cancel cruise while slipCancel, selfdrived shows the alerts
  slipPause: bool = auto_field()
  slipCancel: bool = auto_field()
  # HL-FEAT(weather-caution): the car's own outside temperature in degrees C, the number the dash shows (0x3B0, half-degree
  # steps, held by the car while stopped; opendbc/sunnypilot/car/toyota/outside_temp.py), filled on the measured car only.
  # outsideTempC is a temperature only while outsideTempValid; otherwise it is 0.0. Read only: nothing acts on it yet
  outsideTempC: float = auto_field()
  outsideTempValid: bool = auto_field()
  # HL-FEAT(angle-limit): why the car controller ended a raised angle force limit in this drive (opendbc/sunnypilot/car/toyota/
  # angle_steer.py RAISE_ENDED_*: 1 = EPS fault, 2 = the EPS went to standby from the raised force, 3 = controlsd), 0 = it did
  # not. controlsd stores the setting back to 1500 on it
  angleLimitEnded: int = auto_field()
  # HL-FEAT(wheel-limit): the same for a raised wheel limit, with 4 = the pre-collision system reported a fault (2 is the EPS's
  # own quit only if the panda refused no frame just before: a refused one looks the same from here). controlsd stores
  # the setting back to 95 on it
  angleWheelEnded: int = auto_field()
