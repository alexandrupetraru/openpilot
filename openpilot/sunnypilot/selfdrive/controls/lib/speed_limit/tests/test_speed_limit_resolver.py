"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import random
import time

from openpilot.common.parameterized import parameterized

from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import LIMIT_MAX_MAP_DATA_AGE

from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver, ALL_SOURCES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Policy
from openpilot.common.test import OpenpilotTestCase

SpeedLimitSource = custom.LongitudinalPlanSP.SpeedLimit.Source


def create_mock(properties, mocker):
  mock = mocker.MagicMock()
  for _property, value in properties.items():
    setattr(mock, _property, value)
  return mock


def setup_sm_mock(mocker):
  cruise_speed_limit = random.uniform(0, 120)
  live_map_data_limit = random.uniform(0, 120)

  car_state = create_mock({
    'gasPressed': False,
    'brakePressed': False,
    'standstill': False,
  }, mocker)
  car_state_sp = create_mock({
    'speedLimit': cruise_speed_limit,
  }, mocker)
  live_map_data = create_mock({
    'speedLimit': live_map_data_limit,
    'speedLimitValid': True,
    'speedLimitAhead': 0.,
    'speedLimitAheadValid': 0.,
    'speedLimitAheadDistance': 0.,
  }, mocker)
  gps_data = create_mock({
    'unixTimestampMillis': 0.,
  }, mocker)
  sm_mock = mocker.MagicMock()
  now_ns = time.monotonic() * 1e9
  sm_mock.logMonoTime = {'gpsLocation': now_ns, 'gpsLocationExternal': now_ns, 'liveMapDataSP': now_ns}
  sm_mock.__getitem__.side_effect = lambda key: {
    'carState': car_state,
    'liveMapDataSP': live_map_data,
    'carStateSP': car_state_sp,
    'gpsLocation': gps_data,
  }[key]
  return sm_mock


parametrized_policies = parameterized.expand(
  [
    (Policy.car_state_only, 'carStateSP', SpeedLimitSource.car),
    (Policy.car_state_priority, 'carStateSP', SpeedLimitSource.car),
    (Policy.map_data_only, 'liveMapDataSP', SpeedLimitSource.map),
    (Policy.map_data_priority, 'liveMapDataSP', SpeedLimitSource.map),
  ],
  names=["policy", "sm_key", "function_key"]
)


def resolver_class():
  return SpeedLimitResolver


class TestSpeedLimitResolverValidation(OpenpilotTestCase):

  @parameterized.expand(list(Policy), names=["policy"])
  def test_initial_state(self, resolver_class, policy):
    resolver = resolver_class()
    resolver.policy = policy
    for source in ALL_SOURCES:
      if source in resolver.limit_solutions:
        assert resolver.limit_solutions[source] == 0.
        assert resolver.distance_solutions[source] == 0.

  @parametrized_policies
  def test_resolver(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the resolver
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.speed_limit == source_speed_limit
    assert resolver.source == ALL_SOURCES[function_key]

  def test_resolver_combined(self, resolver_class, mocker):
    resolver = resolver_class()
    resolver.policy = Policy.combined
    sm_mock = setup_sm_mock(mocker)
    socket_to_source = {'carStateSP': SpeedLimitSource.car, 'liveMapDataSP': SpeedLimitSource.map}
    minimum_key, minimum_speed_limit = min(
      ((key, sm_mock[key].speedLimit) for key in
       socket_to_source.keys()), key=lambda x: x[1])

    # Assert the resolver
    resolver.update(minimum_speed_limit, sm_mock)
    assert resolver.speed_limit == minimum_speed_limit
    assert resolver.source == socket_to_source[minimum_key]

  @parametrized_policies
  def test_parser(self, resolver_class, policy, sm_key, function_key, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = setup_sm_mock(mocker)
    source_speed_limit = sm_mock[sm_key].speedLimit

    # Assert the parsing
    resolver.update(source_speed_limit, sm_mock)
    assert resolver.limit_solutions[ALL_SOURCES[function_key]] == source_speed_limit
    assert resolver.distance_solutions[ALL_SOURCES[function_key]] == 0.

  @parameterized.expand(list(Policy), names=["policy"])
  def test_resolve_interaction_in_update(self, resolver_class, policy, mocker):
    v_ego = 50
    resolver = resolver_class()
    resolver.policy = policy

    sm_mock = setup_sm_mock(mocker)
    resolver.update(v_ego, sm_mock)

    # After resolution
    assert resolver.speed_limit is not None
    assert resolver.distance is not None
    assert resolver.source is not None

  @parameterized.expand(list(Policy), names=["policy"])
  def test_old_map_data_ignored(self, resolver_class, policy, mocker):
    resolver = resolver_class()
    resolver.policy = policy
    sm_mock = mocker.MagicMock()
    old_ns = (time.monotonic() - 2 * LIMIT_MAX_MAP_DATA_AGE) * 1e9
    sm_mock.logMonoTime = {'gpsLocation': old_ns, 'gpsLocationExternal': old_ns}
    resolver._get_from_map_data(sm_mock)
    assert resolver.limit_solutions[SpeedLimitSource.map] == 0.
    assert resolver.distance_solutions[SpeedLimitSource.map] == 0.


class TestSpeedLimitAheadIcbm(OpenpilotTestCase):
  """Stock ACC + ICBM: a lower limit ahead is taken over early enough that the gentle ACC is at the limit plus the offset
  at the sign (the owner's +19 km/h), not hundreds of metres after it."""
  KPH = 1. / 3.6

  def setUp(self):
    from openpilot.common.params import Params
    params = Params()
    params.put("SpeedLimitPolicy", int(Policy.car_state_only))
    params.put("SpeedLimitOffsetType", 1)  # fixed
    params.put("SpeedLimitValueOffset", 19)
    params.put_bool("IsMetric", True)

  class _SM(dict):
    logMonoTime: dict = {}

  def _sm(self, current_kph, ahead_kph, distance, cluster_kph):
    from types import SimpleNamespace
    return self._SM({
      'carState': SimpleNamespace(cruiseState=SimpleNamespace(speedCluster=cluster_kph * self.KPH)),
      'carStateSP': SimpleNamespace(speedLimit=current_kph * self.KPH, speedLimitAhead=ahead_kph * self.KPH,
                                    speedLimitAheadDistance=distance),
      'liveMapDataSP': SimpleNamespace(speedLimit=0., speedLimitValid=False, speedLimitAhead=0., speedLimitAheadValid=False,
                                       speedLimitAheadDistance=0.),
      'gpsLocation': SimpleNamespace(unixTimestampMillis=0.),
      'gpsLocationExternal': SimpleNamespace(unixTimestampMillis=0.),
    })

  def _approach(self, resolver, v_kph=90., cluster_kph=90., start=900., step=None, vanish_at=None):
    """Drives toward a 90 -> 50 sign; returns the distance at which the resolved limit became 50 (None if never)."""
    from openpilot.common.realtime import DT_MDL
    v = v_kph * self.KPH
    d = start
    while d > -200.:
      current = 90. if d > 0. else 50.
      ahead = 50. if (d > 0. and (vanish_at is None or d > vanish_at)) else 0.
      resolver.update(v, self._sm(current, ahead, max(d, 0.), cluster_kph))
      if d > 0. and abs(resolver.speed_limit - 50. * self.KPH) < 0.01:
        return d
      d -= step if step is not None else v * DT_MDL
    return None

  def test_switches_early_enough_for_the_acc(self):
    # at the set speed: about 290 m before the sign (lag + presses + margin, 0.6 m/s^2), not at it
    d = self._approach(SpeedLimitResolver(icbm=True))
    assert d is not None and 250. <= d <= 340., d
    # the set speed still 19 km/h over the car (the cap is in effect): the presses take longer, it starts earlier
    d_far = self._approach(SpeedLimitResolver(icbm=True), cluster_kph=109.)
    assert d_far is not None and d_far > d + 50., (d, d_far)

  def test_not_before_its_time(self):
    resolver = SpeedLimitResolver(icbm=True)
    from types import SimpleNamespace  # noqa: F401
    for _ in range(100):  # 1500 m out, standing still in the plan: nothing yet
      resolver.update(25., self._sm(90., 50., 1500., 90.))
    assert abs(resolver.speed_limit - 90. * self.KPH) < 0.01

  def test_a_point_that_moves_away_is_never_taken(self):
    # the announced point keeps receding (a phantom, or the map re-matching the car): never acted on
    resolver = SpeedLimitResolver(icbm=True)
    d = 300.
    for _ in range(200):
      resolver.update(25., self._sm(90., 50., d, 90.))
      d += 5.  # further each frame, though the car drives 1.25 m
    assert abs(resolver.speed_limit - 90. * self.KPH) < 0.01

  def test_let_go_when_the_announcement_vanishes_well_before_the_point(self):
    # the car turns off the predicted route 150 m before the sign: back to the current limit (after a moment's grace)
    resolver = SpeedLimitResolver(icbm=True)
    d = self._approach(resolver, vanish_at=150.)
    assert d is not None
    assert abs(resolver.speed_limit - 50. * self.KPH) < 0.01
    from openpilot.common.realtime import DT_MDL
    dist = d
    while dist > 150. - 60.:  # gone for over AHEAD_LOST_S, still well before the point
      dist -= 25. * DT_MDL
      resolver.update(25., self._sm(90., 50. if dist > 150. else 0., dist, 90.))
    assert abs(resolver.speed_limit - 90. * self.KPH) < 0.01

  def test_other_cars_switch_at_the_sign(self):
    assert self._approach(SpeedLimitResolver(icbm=False)) is None  # the car source switches only at the sign
