"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

car_map_bends.CarMapBends: the car's own route (carStateSP.routeCurvature*) as SCC-L's map points. Where its points
land, that they move with the car between the car map's updates, that a segment keeps its id (the camera's confirm and
phantom memory) while the car map refines it, and how a stretch with no unique position is carried on.
"""
import math
from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import car_map_bends as cm
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.car_map_bends import CarMapBends, route_from_sm
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import KAPPA_MIN

DT = 0.05
K = 1 / 100.  # an R 100 m bend


def nearest(out):
  p = min(out, key=lambda p: p[0])
  return p[0] + p[3], p[2]


class TestCarMapBends(OpenpilotTestCase):
  def test_points_along_a_bend_segment_from_its_end(self):
    out = CarMapBends().ahead(True, [300., 360.], [K, K], 20., DT)
    best = sorted(p[0] + p[3] for p in out)
    assert abs(best[0] - 300.) < 0.5 and abs(best[-1] - 360.) < 0.5
    assert len(out) == 7  # every 10 m, both ends
    assert all(abs(p[3] - cm.MARGIN_M) < 1e-6 and abs(p[1] - K) < 1e-9 for p in out)

  def test_curvature_linear_and_gentle_ends_left_out(self):
    out = CarMapBends().ahead(True, [100., 200.], [0., -2 * KAPPA_MIN * 5], 20., DT)  # signed: a right bend
    ks = {round(p[0] + p[3]): p[1] for p in out}
    assert 100 not in ks and 110 in ks  # straight at its start, KAPPA_MIN from 10 m in
    assert abs(ks[200] - 10 * KAPPA_MIN) < 1e-9

  def test_carried_on_between_updates(self):
    c = CarMapBends()
    first = nearest(c.ahead(True, [300., 360.], [K, K], 20., DT))
    for _ in range(19):  # the car map's position not updated for 1 s: the distances move with the car
      out = c.ahead(True, [300., 360.], [K, K], 20., DT)
    assert abs(nearest(out)[0] - (first[0] - 19 * 20. * DT)) < 1e-6
    assert nearest(out)[1] == first[1]
    out = c.ahead(True, [280.5, 340.5], [K, K], 20., DT)  # the update: where it is now (as carried, 0.5 m off)
    assert nearest(out)[1] == first[1]  # the same segment, its id kept
    assert abs(nearest(out)[0] - 280.5) < 1e-6

  def test_the_segment_the_car_is_on_keeps_its_id(self):
    c = CarMapBends()
    ids = set()
    s = 0.
    for _ in range(100):  # driving into and through a 60 m bend: its start is clipped to the car as it goes
      a, b = 50. - s, 110. - s
      out = c.ahead(True, [max(a, 0.), b], [K, K], 20., DT) if b > 0 else c.ahead(True, [], [], 20., DT)
      ids |= {p[2][1] for p in out}
      s += 20. * DT
    assert ids == {0}

  def test_a_new_segment_gets_a_new_id(self):
    c = CarMapBends()
    c.ahead(True, [300., 360.], [K, K], 20., DT)
    out = c.ahead(True, [300., 360., 500., 540.], [K, K, K, K], 20., DT)
    assert {p[2][1] for p in out} == {0, 1}
    out = c.ahead(True, [500., 540.], [K, K], 20., DT)  # the first dropped: another route
    assert {p[2][1] for p in out} == {1}

  def test_no_unique_position_is_carried_then_dropped(self):
    c = CarMapBends()
    c.ahead(True, [300., 360.], [K, K], 20., DT)
    out = []
    for _ in range(int(100. / (20. * DT))):  # 100 m without a unique position
      out = c.ahead(False, [], [], 20., DT)
    assert c.state == 2 and out
    best, _ = nearest(out)
    assert abs(best - 200.) < 1.
    assert abs(min(out, key=lambda p: p[0])[3] - (cm.MARGIN_M + cm.DR_GROWTH * 100.)) < 0.5
    for _ in range(int(cm.DR_MAX_M / (20. * DT))):
      out = c.ahead(False, [], [], 20., DT)
    assert out == [] and c.state == 0

  def test_malformed_routes_are_no_bends(self):
    for dists, curvs in (([300.], [K]), ([300., 360.], [K]), ([360., 300.], [K, K]), ([math.nan, 360.], [K, K]),
                         ([300., 360.], [math.inf, K])):
      assert CarMapBends().ahead(True, dists, curvs, 20., DT) == [], (dists, curvs)

  def test_only_ahead_and_within_reach(self):
    out = CarMapBends().ahead(True, [990., 1100.], [K, K], 20., DT)
    assert out and all(p[0] + p[3] <= cm.AHEAD_MAX + 1e-6 for p in out)

  def test_until_confirmed_taken_sharper(self):
    out = CarMapBends().ahead(True, [300., 360.], [K, K], 20., DT)
    assert all(abs(p[4] - K / cm.GAIN_LOW) < 1e-12 for p in out)  # as if it read GAIN_LOW of the real one
    out = CarMapBends().ahead(True, [300., 360.], [0.0152, 0.0152], 20., DT)  # VW's limit: maybe any sharper
    assert all(abs(p[4] - 1. / cm.SATURATED_R) < 1e-12 for p in out)

  def test_read_from_car_state_sp(self):
    car = SimpleNamespace(routeAheadValid=True, routeCurvatureDist=[1., 2.], routeCurvature=[K, K])
    assert route_from_sm({'carStateSP': car}) == (True, [1., 2.], [K, K])
    assert route_from_sm({}) == (False, [], [])
