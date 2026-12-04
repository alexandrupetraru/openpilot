"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import SmartCruiseControlLong, inputs_from_sm, \
  model_swaps
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.vision_controller import SmartCruiseControlVision
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_controller import SmartCruiseControlMap
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import CameraGate
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import MapBends, fix_from_gps, parse_curvatures
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.car_map_bends import CarMapBends, route_from_sm
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET

MAP_READ_S = 0.5  # s between reads of mapd's MapCurvatures (mapd writes it about once a fix)


class SmartCruiseControl:
  def __init__(self, camera_gate: bool = False, long_available: bool = False):
    """camera_gate: stock ACC driven by ICBM, where the map's targets become the car's set speed (camera_gate.py).
    long_available: the same cars may run SCC-L (long_controller.py) when its toggle is on."""
    self.vision = SmartCruiseControlVision()
    self.map = SmartCruiseControlMap()
    if camera_gate:
      self.map.camera_gate = CameraGate()
    self.long = SmartCruiseControlLong() if long_available else None
    self.map_bends = MapBends() if long_available else None
    self.car_map_bends = CarMapBends() if long_available else None
    self.map_pts: list = []
    self.long_on = False
    self.long_coarse = False
    self.long_crest = False
    self.params = Params() if long_available else None
    self.frame = 0

  def _read_long_params(self, long_enabled: bool) -> None:
    # SCC-L needs Hold Set Speed (ICBM following the limiters, not the MPC); latched only while disengaged, so a drive
    # never switches between SCC-L and SCC-Vision while either is in control
    if not long_enabled and self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.long_on = bool(self.params.get_bool("SmartCruiseControlLong") and self.params.get("IcbmHoldSetSpeed", return_default=True))
      self.long_coarse = self.params.get_bool("SccLongCoarseSteps")
      self.long_crest = self.params.get_bool("SccLongCrestBothMaps")
    self.frame += 1

  @property
  def long_active_mode(self) -> bool:
    return self.long is not None and self.long_on

  @staticmethod
  def camera(sm: messaging.SubMaster):
    model = sm['modelV2']
    model_ok = bool(sm.alive['modelV2'] and sm.valid['modelV2'])
    return model_ok, bool(model.big), model.orientationRate.z, model.velocity.x, model.orientationRate.t, model_swaps(sm)

  def _map_points(self, sm: messaging.SubMaster, v_ego: float) -> list:
    """The maps' bends ahead for SCC-L, with SCC-Map on: mapd's (MapCurvatures placed from the fused fix, map_bends.py)
    and the car's own (its route on CAN, car_map_bends.py), both kept: a bend both show is two sets of points at the
    same place, the lower speed binding."""
    if not self.map.enabled:
      self.map_bends.set_curvatures([])
      self.car_map_bends.ahead(False, [], [], v_ego, DT_MDL)
      self.map_pts = []
      return []
    if self.frame % max(1, int(MAP_READ_S / DT_MDL)) == 0:
      self.map_bends.set_curvatures(parse_curvatures(self.map.mem_params.get("MapCurvatures")))
    gps = sm['gpsLocationSP']
    osm = self.map_bends.ahead(fix_from_gps(gps), v_ego, DT_MDL)
    car = self.car_map_bends.ahead(*route_from_sm(sm), v_ego, DT_MDL)
    self.map_pts = sorted(osm + car, key=lambda p: p[0])
    return self.map_pts

  def update(self, sm: messaging.SubMaster, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float, v_cruise: float) -> None:
    # plain floats: plannerd's speed is a numpy scalar once it has run engaged, and carried into the maps' distances it
    # made SCC-L's flags numpy, which capnp refuses (2026-12-04: plannerd died at the first map bend of two drives)
    v_ego, a_ego, v_cruise = float(v_ego), float(a_ego), float(v_cruise)
    if self.long is not None:
      self._read_long_params(long_enabled)
    camera = self.camera(sm) if self.map.camera_gate is not None else None
    self.map.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise, camera)
    if self.long_active_mode:
      # SCC-L replaces vision, and with SCC-Map on it takes the map's bends too (map_bends.py), timed on the stock ACC
      # it drives and confirmed by the camera: SCC-Map's own target (timed for 1.2 m/s^2 with no lag, then straight to
      # the bend's speed) no longer sets the speed; its state shows whether SCC-L is slowing for a map bend
      self.vision.disable()
      map_pts = self._map_points(sm, v_ego)
      self.long.update(inputs_from_sm(sm, long_enabled, long_override, self.long_coarse, map_pts, self.long_crest))
      self.map.output_v_target = V_CRUISE_UNSET
      self.map.is_active = bool(self.map.is_enabled and self.long.map_bend)
      return
    self.vision.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)
