"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import math
import time

import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP, EventNameSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource

# The sunnypilot features plannerd runs on top of openpilot's planner. One that raises is paused (its targets dropped,
# the driver alerted) for the rest of the engagement and built afresh once disengaged, so it never takes plannerd down
# with it: on 2026-12-04 a numpy bool from SCC-L reaching a capnp field killed plannerd for the rest of two drives.
FEATURES = ('scc', 'resolver', 'sla', 'e2e')
SPEED_FEATURES = frozenset(('scc', 'resolver', 'sla'))  # those that set the speed: the driver is told when one pauses
FAULT_REBUILD_S = 1.0  # s between attempts to build a paused feature afresh while disengaged
FAULT_LOG_S = 10.      # s between logs of the same failure


def num(v, default: float = 0.) -> float:
  """A finite Python float for a capnp Float32 field: numpy scalars and ints included, default for anything else."""
  try:
    f = float(v)
  except (TypeError, ValueError):
    return default
  return f if math.isfinite(f) else default


def plain(v):
  """A numpy scalar as its Python value (capnp refuses numpy.bool and numpy ints); anything else unchanged."""
  return v.item() if isinstance(v, np.generic) else v


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc):
    self.car_params = (CP, CP_SP)  # to build a paused feature afresh
    self.events_sp = EventsSP()
    # stock ACC driven by ICBM: the camera may veto a map target its near field sees as a straight road, and a lower
    # speed limit ahead is taken over before its sign (the stock ACC brakes gently and late)
    self.icbm = not CP.openpilotLongitudinalControl and CP.pcmCruise and not CP_SP.pcmCruiseSpeed
    for name in FEATURES:
      self._build(name)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.accel_boost_sp = AccelBoostSP()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl

    self.output_v_target = 0.
    self.output_a_target = 0.

    self.faulted: set[str] = set()
    self.fault_log_t: dict[str, float] = {}
    self.rebuild_wait = 0
    self.engaged = False

  def _build(self, name: str) -> None:
    CP, CP_SP = self.car_params
    if name == 'scc':
      self.scc = SmartCruiseControl(camera_gate=self.icbm, long_available=self.icbm)
    elif name == 'resolver':
      self.resolver = SpeedLimitResolver(icbm=self.icbm)
    elif name == 'sla':
      self.sla = SpeedLimitAssist(CP, CP_SP)
    elif name == 'e2e':
      self.e2e_alerts_helper = E2EAlertsHelper()

  def _log_failure(self, what: str) -> None:
    """In an except block: the traceback, at most once per FAULT_LOG_S for the same failure."""
    now = time.monotonic()
    if now - self.fault_log_t.get(what, -math.inf) >= FAULT_LOG_S:
      self.fault_log_t[what] = now
      cloudlog.exception(f"longitudinal_planner_sp: {what} failed")

  def _run(self, name: str, fn, *args) -> bool:
    """fn(*args) for a feature: False, and the feature paused, when it raises (or is already paused)."""
    if name in self.faulted:
      return False
    try:
      fn(*args)
      return True
    except Exception:
      self.faulted.add(name)
      self._log_failure(name)
      return False

  def _recover(self, engaged: bool) -> None:
    """While disengaged, a paused feature is built afresh (at most every FAULT_REBUILD_S): the next engagement starts
    with it clean. While engaged it stays paused."""
    self.engaged = engaged
    if not self.faulted or engaged:
      self.rebuild_wait = 0
      return
    if self.rebuild_wait > 0:
      self.rebuild_wait -= 1
      return
    self.rebuild_wait = int(FAULT_REBUILD_S / DT_MDL)
    for name in sorted(self.faulted):
      try:
        self._build(name)
      except Exception:
        self._log_failure(f"{name} rebuild")
        continue
      self.faulted.discard(name)
      cloudlog.warning(f"longitudinal_planner_sp: {name} built afresh after a failure")

  @property
  def speed_fault(self) -> bool:
    return bool(self.faulted & SPEED_FEATURES)

  def update_sla_buttons(self, buttons_release_toggle) -> None:
    self._run('sla', self.sla.update_buttons, buttons_release_toggle)

  def _scc_targets(self, targets: dict) -> None:
    # all of SCC's targets or none: they go in only once every one of them has been read
    scc = self.scc
    mine = {
      LongitudinalPlanSource.sccVision: (num(scc.vision.output_v_target, V_CRUISE_UNSET), num(scc.vision.output_a_target)),
      LongitudinalPlanSource.sccMap: (num(scc.map.output_v_target, V_CRUISE_UNSET), num(scc.map.output_a_target)),
    }
    if scc.long_active_mode:
      mine[LongitudinalPlanSource.sccLong] = (num(scc.long.output_v_target, V_CRUISE_UNSET), num(scc.long.output_a_target))
      scc.long.add_events(self.events_sp)
    targets.update(mine)

  def _sla_update(self, long_enabled: bool, long_override: bool, v_ego: float, a_ego: float, v_cruise_cluster: float,
                  targets: dict) -> None:
    if 'resolver' in self.faulted:  # no speed limit to work with: the assist winds down as with none known
      limit, final_last, has_limit, distance = 0., 0., False, 0.
    else:
      r = self.resolver
      limit, final_last, has_limit, distance = r.speed_limit, r.speed_limit_final_last, \
        bool(r.speed_limit_valid or r.speed_limit_last_valid), r.distance
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, limit, final_last, has_limit, distance,
                    self.events_sp)
    targets[LongitudinalPlanSource.speedLimitAssist] = (num(self.sla.output_v_target, V_CRUISE_UNSET), num(self.sla.output_a_target))

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    # plain floats: the main planner's speed and acceleration are numpy scalars once it has run engaged (np.clip), and a
    # numpy value reaching a capnp field raises
    v_ego, a_ego, v_cruise = num(v_ego), num(a_ego), num(v_cruise, V_CRUISE_UNSET * CV.KPH_TO_MS)
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = bool(sm['carControl'].enabled)
    long_override = bool(sm['carControl'].cruiseControl.override)
    self._recover(long_enabled)

    targets = {LongitudinalPlanSource.cruise: (v_cruise, a_ego)}

    # Smart Cruise Control
    if self._run('scc', self.scc.update, sm, long_enabled, long_override, v_ego, a_ego, v_cruise):
      self._run('scc', self._scc_targets, targets)

    # Speed Limit Resolver, then Speed Limit Assist
    self._run('resolver', self.resolver.update, v_ego, sm)
    self._run('sla', self._sla_update, long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, targets)

    if self.speed_fault and long_enabled:
      self.events_sp.add(EventNameSP.sccFault)

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = 'scc' not in self.faulted and self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    try:
      if self.accel_boost_sp.update_params():
        self.accel_boost = self.accel_boost_sp if self.accel_boost_sp.enabled and self.openpilot_longitudinal else AccelBoost()
      self._update_curve_speed()
    except Exception:
      self._log_failure("accel boost / curve speed")

    self.events_sp.clear()
    self._run('e2e', self.e2e_alerts_helper.update, sm, self.events_sp)

  def _fill_scc(self, smartCruiseControl, sm: messaging.SubMaster) -> None:
    # Vision Control
    vision = self.scc.vision
    sccVision = smartCruiseControl.vision
    sccVision.state = plain(vision.state)
    sccVision.vTarget = num(vision.output_v_target, V_CRUISE_UNSET)
    sccVision.aTarget = num(vision.output_a_target)
    sccVision.currentLateralAccel = num(vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = num(vision.max_pred_lat_acc)
    sccVision.enabled = bool(vision.is_enabled)
    sccVision.active = bool(vision.is_active)
    # Map Control
    mp = self.scc.map
    sccMap = smartCruiseControl.map
    sccMap.state = plain(mp.state)
    sccMap.vTarget = num(mp.output_v_target, V_CRUISE_UNSET)
    sccMap.aTarget = num(mp.output_a_target)
    sccMap.enabled = bool(mp.is_enabled)
    sccMap.active = bool(mp.is_active)
    sccMap.cameraVeto = bool(mp.camera_veto)
    sccMap.targetDistance = num(mp.target_distance)
    # SCC-L (stock ACC + ICBM, toggle on): unset and unavailable otherwise
    if not self.scc.long_active_mode:
      return
    long = self.scc.long
    sccLong = smartCruiseControl.longControl
    sccLong.state = plain(long.state)
    sccLong.enabled = bool(long.enabled)
    sccLong.active = bool(long.active)
    sccLong.aTarget = num(long.output_a_target)
    sccLong.reason = plain(long.reason)
    sccLong.vModel = num(long.v_model, V_CRUISE_UNSET)
    sccLong.vCurve = num(long.v_curve, V_CRUISE_UNSET)
    sccLong.leadFloor = num(long.lead_floor)
    sccLong.requiredDecel = num(long.required_decel)
    sccLong.targetDistance = num(long.target_distance)
    sccLong.maxPredLatAccel = num(long.max_pred_lat_accel)
    sccLong.trusted = bool(long.trusted)
    sccLong.suppressed = bool(long.suppressed)
    sccLong.eventId = int(long.event_id) % (2 ** 32)
    sccLong.stopAhead = bool(long.stop_ahead)
    sccLong.coarseSteps = bool(long.coarse_steps)
    sccLong.profile = int(long.profile_raw)
    sccLong.bendHold = bool(long.bend_hold)
    sccLong.inTown = bool(long.in_town)
    sccLong.carMapState = int(self.scc.car_map_bends.state) if self.scc.car_map_bends is not None else 0
    sccLong.crestBothMaps = bool(self.scc.long_crest)
    sccLong.vHold = num(long.hold_v, V_CRUISE_UNSET)
    sccLong.mapBend = bool(long.map_bend)
    sccLong.mapBends = min(int(long.map_used), 255)
    sccLong.mapState = int(self.scc.map_bends.state) if self.scc.map_bends is not None else 0
    sccLong.mapPhantoms = min(len(long.map_phantoms), 65535)
    sccLong.mapOff = bool(long.map_off)
    sccLong.mapDropHold = bool(long.drop_hold)
    sccLong.mapBendDist = [num(p[0]) for p in self.scc.map_pts[:64]]
    sccLong.mapBendCurv = [num(p[1]) for p in self.scc.map_pts[:64]]
    # the set speed ICBM lowers to: last, and only once everything above went in, so a half-filled message never asks
    # for a slowdown. available last of all: ICBM applies SCC-L's rules only to a complete one
    sccLong.vTarget = num(long.output_v_target, V_CRUISE_UNSET)
    sccLong.available = True

  @staticmethod
  def _unset_scc(smartCruiseControl) -> None:
    smartCruiseControl.vision.vTarget = float(V_CRUISE_UNSET)
    smartCruiseControl.map.vTarget = float(V_CRUISE_UNSET)
    sccLong = smartCruiseControl.longControl
    sccLong.vTarget = sccLong.vModel = sccLong.vCurve = sccLong.vHold = float(V_CRUISE_UNSET)

  def _fill_speed_limit(self, speedLimit) -> None:
    resolver = speedLimit.resolver
    r = self.resolver
    resolver.speedLimit = num(r.speed_limit)
    resolver.speedLimitLast = num(r.speed_limit_last)
    resolver.speedLimitFinal = num(r.speed_limit_final)
    resolver.speedLimitFinalLast = num(r.speed_limit_final_last)
    resolver.speedLimitValid = bool(r.speed_limit_valid)
    resolver.speedLimitLastValid = bool(r.speed_limit_last_valid)
    resolver.speedLimitOffset = num(r.speed_limit_offset)
    resolver.distToSpeedLimit = num(r.distance)
    resolver.source = plain(r.source)

  def _fill_assist(self, speedLimit) -> None:
    assist = speedLimit.assist
    assist.state = plain(self.sla.state)
    assist.enabled = bool(self.sla.is_enabled)
    assist.active = bool(self.sla.is_active)
    assist.aTarget = num(self.sla.output_a_target)
    assist.vTarget = num(self.sla.output_v_target, V_CRUISE_UNSET)

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    """Always sends: a section that cannot be filled is sent with its targets unset (ICBM then asks nothing of it) and
    its feature paused, never an exception out of plannerd."""
    plan_sp_send = messaging.new_message('longitudinalPlanSP')
    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.vTarget = num(self.output_v_target)
    longitudinalPlanSP.aTarget = num(self.output_a_target)
    try:
      longitudinalPlanSP.longitudinalPlanSource = plain(self.source)
    except Exception:
      self._log_failure("plan source")
    try:
      longitudinalPlanSP.events = self.events_sp.to_msg()
    except Exception:
      self._log_failure("plan events")

    # Smart Cruise Control
    self._unset_scc(longitudinalPlanSP.smartCruiseControl)
    if 'scc' not in self.faulted:
      try:
        self._fill_scc(longitudinalPlanSP.smartCruiseControl, sm)
      except Exception:
        self.faulted.add('scc')
        self._log_failure("scc publish")
        self._unset_scc(longitudinalPlanSP.init('smartCruiseControl'))
    if self.icbm and self.engaged and self.speed_fault:
      # paused while engaged: ICBM holds the car's set speed where it is (never raising it into a bend a paused SCC-L
      # was slowing for); the driver's + / - still move it, and it follows them
      sccLong = longitudinalPlanSP.smartCruiseControl.longControl
      cluster = num(sm['carState'].cruiseState.speedCluster, V_CRUISE_UNSET)
      if 0. < cluster < sccLong.vTarget:
        sccLong.vTarget = cluster

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    speedLimit.assist.vTarget = float(V_CRUISE_UNSET)
    if 'resolver' not in self.faulted:
      try:
        self._fill_speed_limit(speedLimit)
      except Exception:
        self.faulted.add('resolver')
        self._log_failure("resolver publish")
    if 'sla' not in self.faulted:
      try:
        self._fill_assist(speedLimit)
      except Exception:
        self.faulted.add('sla')
        self._log_failure("sla publish")
        speedLimit.assist.vTarget = float(V_CRUISE_UNSET)

    # E2E Alerts
    if 'e2e' not in self.faulted:
      try:
        e2eAlerts = longitudinalPlanSP.e2eAlerts
        e2eAlerts.greenLightAlert = bool(self.e2e_alerts_helper.green_light_alert)
        e2eAlerts.leadDepartAlert = bool(self.e2e_alerts_helper.lead_depart_alert)
      except Exception:
        self.faulted.add('e2e')
        self._log_failure("e2e publish")

    pm.send('longitudinalPlanSP', plan_sp_send)
