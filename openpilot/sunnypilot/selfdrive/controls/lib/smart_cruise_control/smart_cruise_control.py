"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import SmartCruiseControlLong, inputs_from_sm
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import CameraGate


class SmartCruiseControl:
  def __init__(self, camera_gate: bool = False, long_available: bool = False):
    """camera_gate: stock ACC driven by ICBM, where the map's targets become the car's set speed (camera_gate.py).
    long_available: the same cars may run SCC-L (long_controller.py) when its toggle is on."""
    self.vision = SmartCruiseControlVision()
    self.map = SmartCruiseControlMap()
    if camera_gate:
      self.map.camera_gate = CameraGate()
    self.long = SmartCruiseControlLong() if long_available else None
    self.long_on = False
    self.long_coarse = False
    self.params = Params() if long_available else None
    self.frame = 0

  def _read_long_params(self, long_enabled: bool) -> None:
    # SCC-L needs Hold Set Speed (ICBM following the limiters, not the MPC); latched only while disengaged, so a drive
    # never switches between SCC-L and SCC-Vision while either is in control
    if not long_enabled and self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.long_on = bool(self.params.get_bool("SmartCruiseControlLong") and self.params.get("IcbmHoldSetSpeed", return_default=True))
      self.long_coarse = self.params.get_bool("SccLongCoarseSteps")
    self.frame += 1

  @property
  def long_active_mode(self) -> bool:
    return self.long is not None and self.long_on

  @staticmethod
  def camera(sm: messaging.SubMaster):
    model = sm['modelV2']
    model_ok = bool(sm.alive['modelV2'] and sm.valid['modelV2'])
    return model_ok, bool(model.big), model.orientationRate.z, model.velocity.x, model.orientationRate.t

  def update(self, sm: messaging.SubMaster, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float, v_cruise: float) -> None:
    if self.long is not None:
      self._read_long_params(long_enabled)
    camera = self.camera(sm) if self.map.camera_gate is not None else None
    self.map.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise, camera)
    if self.long_active_mode:
      # SCC-L replaces vision; the map (camera-gated) still starts slowdowns for bends beyond the camera's range
      self.vision.disable()
      self.long.update(inputs_from_sm(sm, long_enabled, long_override, self.long_coarse))
      return
    self.vision.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)
