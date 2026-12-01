"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import time

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.gps import get_gps_location_service
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD, get_sanitize_int_param
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE, LIMIT_ADAPT_ACC
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy, OffsetType

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source

ALL_SOURCES = tuple(SpeedLimitSource.schema.enumerants.values())

# Stock ACC driven by ICBM (icbm=True): a lower limit ahead is taken over before its sign, so the car is at the limit
# plus the offset at the sign, not 80-600 m after it (the owner's Bucharest drive, 2026-11-30, on the fitted ACC). The
# source's limit becomes the lower one once reaching limit + offset there needs AHEAD_DECEL from the ACC, counting its
# lag, the presses still to make and a margin; the ACC's braking for a lowered set speed tops out at ~0.8 m/s^2
AHEAD_DECEL = 0.6            # m/s^2
AHEAD_MARGIN_S = 1.0         # s over the ACC's lag and the presses still needed
AHEAD_APPROACH_S = 1.0       # the point must stay where it is on the road (come closer as the car drives) this long
AHEAD_APPROACH_TOL_M = 15.   # ... within this, plus AHEAD_APPROACH_TOL_FRAC of its distance (the maps' own jitter)
AHEAD_APPROACH_TOL_FRAC = 0.2
AHEAD_PAST_M = 150.          # held at most this far past its point when the source has not switched by then
AHEAD_LOST_M = 30.           # the announcement gone this far before its point: the car took another way, let go ...
AHEAD_LOST_S = 2.            # ... once gone this long (the car's map drops it for a moment while it re-matches the car:
                             # let go at once, the A3's 60 zone was taken and dropped three times on the way to it)


class SpeedLimitResolver:
  limit_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  distance_solutions: dict[custom.LongitudinalPlanSP.SpeedLimit.Source, float]
  v_ego: float
  speed_limit: float
  speed_limit_last: float
  speed_limit_final: float
  speed_limit_final_last: float
  distance: float
  source: custom.LongitudinalPlanSP.SpeedLimit.Source
  speed_limit_offset: float

  def __init__(self, icbm: bool = False):
    self.params = Params()
    self.frame = -1
    self.icbm = icbm
    self.v_cluster = 0.
    self._odometer = 0.  # m driven, for where on the road a point ahead is
    self._ahead = {source: self._ahead_reset() for source in ALL_SOURCES}

    self._gps_location_service = get_gps_location_service(self.params)
    self.limit_solutions = {}  # Store for speed limit solutions from different sources
    self.distance_solutions = {}  # Store for distance to current speed limit start for different sources

    self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
    self.policy = get_sanitize_int_param(
      "SpeedLimitPolicy",
      Policy.min().value,
      Policy.max().value,
      self.params
    )
    self._policy_to_sources_map = {
      Policy.car_state_only: [SpeedLimitSource.car],
      Policy.map_data_only: [SpeedLimitSource.map],
      Policy.car_state_priority: [SpeedLimitSource.car, SpeedLimitSource.map],
      Policy.map_data_priority: [SpeedLimitSource.map, SpeedLimitSource.car],
      Policy.combined: [SpeedLimitSource.car, SpeedLimitSource.map],
    }
    self.source = SpeedLimitSource.none
    for source in ALL_SOURCES:
      self._reset_limit_sources(source)

    self.is_metric = self.params.get_bool("IsMetric")
    self.offset_type = get_sanitize_int_param(
      "SpeedLimitOffsetType",
      OffsetType.min().value,
      OffsetType.max().value,
      self.params
    )
    self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

    self.speed_limit = 0.
    self.speed_limit_last = 0.
    self.speed_limit_final = 0.
    self.speed_limit_final_last = 0.
    self.speed_limit_offset = 0.

  def update_speed_limit_states(self) -> None:
    self.speed_limit_final = self.speed_limit + self.speed_limit_offset

    if self.speed_limit > 0.:
      self.speed_limit_last = self.speed_limit
      self.speed_limit_final_last = self.speed_limit_final

  @property
  def speed_limit_valid(self) -> bool:
    return self.speed_limit > 0.

  @property
  def speed_limit_last_valid(self) -> bool:
    return self.speed_limit_last > 0.

  def update_params(self):
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.policy = self.params.get("SpeedLimitPolicy", return_default=True)
      self.is_metric = self.params.get_bool("IsMetric")
      self.offset_type = self.params.get("SpeedLimitOffsetType", return_default=True)
      self.offset_value = self.params.get("SpeedLimitValueOffset", return_default=True)

  def _get_speed_limit_offset(self) -> float:
    return self._offset_for(self.speed_limit)

  def _offset_for(self, speed_limit: float) -> float:
    if self.offset_type == OffsetType.off:
      return 0
    elif self.offset_type == OffsetType.fixed:
      return float(self.offset_value * (CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS))
    elif self.offset_type == OffsetType.percentage:
      return float(self.offset_value * 0.01 * speed_limit)
    else:
      raise NotImplementedError("Offset not supported")

  @staticmethod
  def _message_age(sm: messaging.SubMaster, service: str) -> float:
    try:
      return max(0., time.monotonic() - sm.logMonoTime[service] * 1e-9)
    except (AttributeError, KeyError, TypeError):
      return 0.

  @staticmethod
  def _ahead_reset() -> dict:
    return {'limit': 0., 'point': 0., 'frames': 0, 'unseen': 0, 'held_limit': 0., 'held_point': 0.}

  def _apply_ahead(self, source, current: float, ahead: float, ahead_distance: float) -> None:
    """ICBM: take over a source's lower limit ahead early enough for the stock ACC. Sets limit_solutions[source] to it
    while held; holds until the source switches (its own limit at or under it), AHEAD_PAST_M past the point, or the
    announcement vanishing well before the point."""
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import (
      ACC_LAG, PRESS_RATE_KPH, acc_gap, required_decel)
    st = self._ahead[source]
    seen = ahead > 0. and ahead_distance > 0. and (current <= 0. or ahead < current - 0.1)
    st['unseen'] = 0 if seen else st['unseen'] + 1
    if seen:
      point = self._odometer + ahead_distance
      tol = AHEAD_APPROACH_TOL_M + AHEAD_APPROACH_TOL_FRAC * ahead_distance
      if st['frames'] > 0 and abs(ahead - st['limit']) < 0.1 and abs(point - st['point']) <= tol:
        st['frames'] += 1
      else:
        st['frames'] = 1
        st['limit'] = ahead
      st['point'] = point
      # the same point, seen long enough, and now is when the ACC has to start: take it over
      if st['frames'] >= int(AHEAD_APPROACH_S / DT_MDL) and (st['held_limit'] <= 0. or ahead < st['held_limit'] - 0.1):
        target = ahead + self._offset_for(ahead)
        if target < self.v_ego:
          lag = ACC_LAG + max(0., self.v_cluster - (self.v_ego - acc_gap(AHEAD_DECEL))) / (PRESS_RATE_KPH * CV.KPH_TO_MS)
          if required_decel(self.v_ego, target, ahead_distance, lag + AHEAD_MARGIN_S) >= AHEAD_DECEL:
            st['held_limit'], st['held_point'] = ahead, point
    else:
      st['frames'] = 0
    if st['held_limit'] > 0.:
      switched = 0. < current <= st['held_limit'] + 0.1
      passed = self._odometer > st['held_point'] + AHEAD_PAST_M
      lost = st['unseen'] >= int(AHEAD_LOST_S / DT_MDL) and self._odometer < st['held_point'] - AHEAD_LOST_M
      if switched or passed or lost:
        st['held_limit'] = st['held_point'] = 0.
      else:
        self.limit_solutions[source] = min(current, st['held_limit']) if current > 0. else st['held_limit']
        self.distance_solutions[source] = max(0., st['held_point'] - self._odometer)

  def _reset_limit_sources(self, source: custom.LongitudinalPlanSP.SpeedLimit.Source) -> None:
    self.limit_solutions[source] = 0.
    self.distance_solutions[source] = 0.

  def _get_from_car_state(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.car)
    car = sm['carStateSP']
    self.limit_solutions[SpeedLimitSource.car] = car.speedLimit
    self.distance_solutions[SpeedLimitSource.car] = 0.
    if self.icbm:
      self._apply_ahead(SpeedLimitSource.car, car.speedLimit, car.speedLimitAhead, car.speedLimitAheadDistance)

  def _get_from_map_data(self, sm: messaging.SubMaster) -> None:
    self._reset_limit_sources(SpeedLimitSource.map)
    self._process_map_data(sm)

  def _process_map_data(self, sm: messaging.SubMaster) -> None:
    map_data = sm['liveMapDataSP']

    # ages from when the messages were sent, on the monotonic clock. The GPS fix's own time is GPS (wall clock) time:
    # taken against the monotonic clock it gave an age of about -1.7e9 s, so stale map data was never dropped and the
    # distance to the limit ahead never came within reach
    if self._message_age(sm, self._gps_location_service) > LIMIT_MAX_MAP_DATA_AGE:
      return

    speed_limit = map_data.speedLimit if map_data.speedLimitValid else 0.
    next_speed_limit = map_data.speedLimitAhead if map_data.speedLimitAheadValid else 0.

    self._calculate_map_data_limits(sm, speed_limit, next_speed_limit)

  def _calculate_map_data_limits(self, sm: messaging.SubMaster, speed_limit: float, next_speed_limit: float) -> None:
    map_data = sm['liveMapDataSP']

    distance_since_fix = self.v_ego * self._message_age(sm, 'liveMapDataSP')
    distance_to_speed_limit_ahead = max(0., map_data.speedLimitAheadDistance - distance_since_fix)

    self.limit_solutions[SpeedLimitSource.map] = speed_limit
    self.distance_solutions[SpeedLimitSource.map] = 0.

    if self.icbm:
      self._apply_ahead(SpeedLimitSource.map, speed_limit, next_speed_limit, distance_to_speed_limit_ahead)
      return
    if 0. < next_speed_limit < self.v_ego:
      adapt_time = (next_speed_limit - self.v_ego) / LIMIT_ADAPT_ACC
      adapt_distance = self.v_ego * adapt_time + 0.5 * LIMIT_ADAPT_ACC * adapt_time ** 2

      if distance_to_speed_limit_ahead <= adapt_distance:
        self.limit_solutions[SpeedLimitSource.map] = next_speed_limit
        self.distance_solutions[SpeedLimitSource.map] = distance_to_speed_limit_ahead

  def _get_source_solution_according_to_policy(self) -> custom.LongitudinalPlanSP.SpeedLimit.Source:
    sources_for_policy = self._policy_to_sources_map[Policy(self.policy)]

    if Policy(self.policy) != Policy.combined:
      # They are ordered in the order of preference, so we pick the first that's non-zero
      for source in sources_for_policy:
        if self.limit_solutions[source] > 0.:
          return source
      return SpeedLimitSource.none

    sources_with_limits = [(s, limit) for s, limit in [(s, self.limit_solutions[s]) for s in sources_for_policy] if limit > 0.]
    if sources_with_limits:
      return min(sources_with_limits, key=lambda x: x[1])[0]

    return SpeedLimitSource.none

  def _resolve_limit_sources(self, sm: messaging.SubMaster) -> tuple[float, float, custom.LongitudinalPlanSP.SpeedLimit.Source]:
    """Get limit solutions from each data source"""
    self._get_from_car_state(sm)
    self._get_from_map_data(sm)

    source = self._get_source_solution_according_to_policy()
    speed_limit = self.limit_solutions[source] if source else 0.
    distance = self.distance_solutions[source] if source else 0.

    return speed_limit, distance, source

  def update(self, v_ego: float, sm: messaging.SubMaster) -> None:
    self.v_ego = v_ego
    self._odometer += max(v_ego, 0.) * DT_MDL
    if self.icbm:
      try:
        self.v_cluster = float(sm['carState'].cruiseState.speedCluster)
      except (KeyError, AttributeError, TypeError, ValueError):
        self.v_cluster = 0.
    self.update_params()

    self.speed_limit, self.distance, self.source = self._resolve_limit_sources(sm)
    self.speed_limit_offset = self._get_speed_limit_offset()

    self.update_speed_limit_states()

    self.frame += 1
