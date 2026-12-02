"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

map_bends.MapBends: mapd's MapCurvatures placed along the road from the car's GPS fix, for SCC-L. Where it puts a bend
for a good and a weak fix, when it refuses the map (no fix, a fix too weak, a parallel road, the other carriageway, past
the map's end, a far hairpin leg), how it smooths GPS jitter, and how it rides out a lost fix or a fix that strays off
the path for a moment. Roads and nodes are drawn as OSM and mapd do (car/tests/map_sim.py).
"""
import json
import math
import random
from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.tests.map_sim import Road, mapd_curvatures
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import map_bends as mb
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import Fix, MapBends, MapState

DT = 0.05
BEND_AT = 500.
ROAD = Road([(BEND_AT, None, 0), (60., 50., 1), (700., None, 0)])  # a straight, then an R50 left


def fix_at(road: Road, s: float, acc: float = 3., v: float = 20., bearing: float | None = None, east: float = 0.,
           has_fix: bool = True, bearing_acc: float = 5.) -> Fix:
  """The fix of a car at s on the road, `east` m off it."""
  x, y, b = road.at(s)
  lat, lon = Road._latlon(x + east, y)
  return Fix(lat, lon, b if bearing is None else bearing, v, acc, bearing_acc, has_fix)


def bends_for(road: Road = ROAD) -> MapBends:
  m = MapBends()
  m.set_curvatures(mapd_curvatures(road.nodes()))
  return m


def nearest(out):
  """The nearest bend point's best distance estimate (distance + margin), its distance and margin."""
  d, _, _, margin = min(out, key=lambda p: p[0])
  return d + margin, d, margin


class TestParse(OpenpilotTestCase):
  def test_reads_mapd_json(self):
    raw = json.dumps([{"latitude": 46.77, "longitude": 23.6, "curvature": -0.02},
                      {"latitude": 46.771, "longitude": 23.6, "curvature": 0.0015}])
    self.assertEqual(mb.parse_curvatures(raw), [(46.77, 23.6, 0.02), (46.771, 23.6, 0.0015)])
    self.assertEqual(mb.parse_curvatures(raw.encode()), mb.parse_curvatures(raw))

  def test_skips_points_that_are_not_numbers(self):
    raw = json.dumps([{"latitude": math.nan, "longitude": 23.6, "curvature": 0.01},
                      {"latitude": 46.77, "longitude": 23.6, "curvature": math.inf},
                      {"latitude": 46.77, "longitude": 23.6, "curvature": 0.01}])  # json.dumps writes NaN and Infinity
    self.assertEqual(mb.parse_curvatures(raw), [(46.77, 23.6, 0.01)])

  def test_unreadable_is_no_map(self):
    for raw in (None, "", b"", "not json", "{}", '{"latitude": 1}', '[{"latitude": 1, "longitude": 2}]', '[1, 2]', "[null]"):
      with self.subTest(raw=raw):
        self.assertEqual(mb.parse_curvatures(raw), [])

  def test_fix_from_gps(self):
    gps = SimpleNamespace(latitude=46.77, longitude=23.6, bearingDeg=90., speed=20., horizontalAccuracy=4., hasFix=True)
    f = mb.fix_from_gps(gps)
    self.assertEqual((f.latitude, f.longitude, f.bearing_deg, f.speed, f.accuracy, f.has_fix), (46.77, 23.6, 90., 20., 4., True))
    self.assertEqual(f.bearing_accuracy, math.inf)  # a message without it: the heading is not trusted


class TestPlacement(OpenpilotTestCase):
  def test_places_the_bend_where_it_is(self):
    for s in (50., 100., 300.):  # (mapd's path starts two nodes on: its first curvature needs neighbours)
      for acc in (3., 10., 25.):
        with self.subTest(s=s, acc=acc):
          m = bends_for()
          best, d, margin = nearest(m.ahead(fix_at(ROAD, s, acc), 20., DT))
          self.assertEqual(m.state, MapState.ok)
          # mapd's three-node circles, averaged over three, start a bend a node or two (5-10 m apart) early
          self.assertAlmostEqual(best, BEND_AT - s, delta=20.)
          self.assertLessEqual(best, BEND_AT - s)  # never later than it is
          self.assertAlmostEqual(margin, mb.MARGIN_BASE + mb.MARGIN_K * acc)
          self.assertAlmostEqual(d, best - margin)

  def test_a_fix_behind_by_its_accuracy_still_slows_in_time(self):
    # the fix says the car is as far behind as its accuracy allows: the slowdown is still aimed short of the bend
    for acc in (3., 10., 25.):
      with self.subTest(acc=acc):
        _, d, _ = nearest(bends_for().ahead(fix_at(ROAD, 100. - acc, acc), 20., DT))
        self.assertLessEqual(d, BEND_AT - 100.)

  def test_a_weaker_fix_slows_for_it_nearer_never_later(self):
    good = nearest(bends_for().ahead(fix_at(ROAD, 100., 3.), 20., DT))[1]
    weak = nearest(bends_for().ahead(fix_at(ROAD, 100., 20.), 20., DT))[1]
    self.assertAlmostEqual(good - weak, mb.MARGIN_K * 17., delta=0.01)

  def test_bend_curvature_as_mapd_reads_it(self):
    out = bends_for().ahead(fix_at(ROAD, 100.), 20., DT)
    self.assertAlmostEqual(max(k for _, k, _, _ in out), 1 / 50., delta=0.002)

  def test_merges_and_gentle_curves_are_no_bend(self):
    m = MapBends()
    m.set_curvatures([(lat, lon, 0.0015) for lat, lon, _ in mapd_curvatures(ROAD.nodes())])  # mapd's merges and splits
    self.assertEqual(m.ahead(fix_at(ROAD, 100.), 20., DT), [])
    self.assertEqual(m.state, MapState.ok)

  def test_reads_far_enough_for_a_motorway_bend_and_no_further(self):
    road = Road([(1500., None, 0), (100., 250., 1), (300., None, 0)])
    m = bends_for(road)
    self.assertEqual(m.ahead(fix_at(road, 1500. - mb.AHEAD_MAX - 100., v=36.), 36., DT), [])
    m = bends_for(road)
    self.assertTrue(m.ahead(fix_at(road, 1500. - 900., v=36.), 36., DT))  # 130 km/h: the ACC needs ~550 m


class TestRefusals(OpenpilotTestCase):
  def test_no_map(self):
    m = MapBends()
    self.assertEqual(m.ahead(fix_at(ROAD, 100.), 20., DT), [])
    self.assertEqual(m.state, MapState.none)

  def test_no_fix_or_too_weak(self):
    for f in (fix_at(ROAD, 100., has_fix=False), fix_at(ROAD, 100., acc=mb.ACCURACY_MAX + 1.), fix_at(ROAD, 100., acc=math.nan)):
      with self.subTest(f=f):
        m = bends_for()
        self.assertEqual(m.ahead(f, 20., DT), [])
        self.assertEqual(m.state, MapState.no_fix)

  def test_a_parallel_road(self):
    m = bends_for()
    self.assertEqual(m.ahead(fix_at(ROAD, 100., acc=3., east=40.), 20., DT), [])
    self.assertEqual(m.state, MapState.off_path)
    # with a weak fix the tolerance widens with it
    m = bends_for()
    self.assertTrue(m.ahead(fix_at(ROAD, 100., acc=20., east=35.), 20., DT))

  def test_the_other_carriageway(self):
    m = bends_for()
    self.assertEqual(m.ahead(fix_at(ROAD, 100., bearing=180.), 20., DT), [])
    self.assertEqual(m.state, MapState.wrong_heading)

  def test_heading_not_judged_slow_or_unsure(self):
    for v, bacc in ((mb.HEADING_MIN_SPEED - 1., 5.), (20., mb.HEADING_ACCURACY_MAX + 1.)):
      with self.subTest(v=v, bacc=bacc):
        m = bends_for()
        self.assertTrue(m.ahead(fix_at(ROAD, 100., v=v, bearing=180., bearing_acc=bacc), v, DT))
        self.assertEqual(m.state, MapState.ok)

  def test_past_the_maps_end(self):
    m = bends_for()
    # mapd's last curvature is two nodes (20 m) short of the road's end: the car 8 m past it, still on the path's line
    self.assertEqual(m.ahead(fix_at(ROAD, ROAD.length - 12.), 20., DT), [])
    self.assertEqual(m.state, MapState.past_end)
    m = bends_for()
    self.assertEqual(m.ahead(fix_at(ROAD, ROAD.length + 30.), 20., DT), [])  # further: off it
    self.assertEqual(m.state, MapState.off_path)

  def test_a_hairpins_far_leg_never_takes_the_car_past_its_bend(self):
    # legs 10 m apart; the fix 6 m toward the far leg, which runs back past the car after the bend
    road = Road([(300., None, 0), (math.pi * 5., 5., 1), (300., None, 0)])
    m = bends_for(road)
    out = m.ahead(fix_at(road, 100., acc=5., east=-6.), 15., DT)
    self.assertEqual(m.state, MapState.ok)
    self.assertAlmostEqual(nearest(out)[0], 200., delta=20.)


class TestSmoothing(OpenpilotTestCase):
  def test_gps_jitter_is_smoothed(self):
    rng = random.Random(3)
    m, v, sigma, errs = bends_for(), 20., 3., []
    for i in range(400):
      s = 20. + v * DT * i
      if s > BEND_AT - 50.:
        break
      out = m.ahead(fix_at(ROAD, s + rng.gauss(0., sigma)), v, DT)
      if i > 40:
        errs.append(nearest(out)[0] - nearest(bends_for().ahead(fix_at(ROAD, s), v, DT))[0])
    sd = math.sqrt(sum(e * e for e in errs) / len(errs))
    self.assertLess(sd, 0.6 * sigma)  # an exponential blend of 0.3: ~0.42 sigma

  def test_a_jump_starts_afresh(self):
    m = bends_for()
    m.ahead(fix_at(ROAD, 100.), 20., DT)
    best = nearest(m.ahead(fix_at(ROAD, 160.), 20., DT))[0]  # 60 m on in one frame: a new fix, not jitter
    self.assertAlmostEqual(best, nearest(bends_for().ahead(fix_at(ROAD, 160.), 20., DT))[0], delta=0.01)


class TestThroughALostFix(OpenpilotTestCase):
  def drive(self, m, s, v, fixes):
    """fixes: per frame, a Fix-maker of s (or None for the fix lost); returns the outputs and s."""
    outs = []
    for make in fixes:
      outs.append(m.ahead(make(s) if make else fix_at(ROAD, s, has_fix=False), v, DT))
      s += v * DT
    return outs, s

  def test_bends_are_dead_reckoned_and_picked_up_again(self):
    m, v = bends_for(), 20.
    outs, s = self.drive(m, 50., v, [lambda x: fix_at(ROAD, x)] * 20)
    before = nearest(outs[-1])
    outs, s = self.drive(m, s, v, [None] * 100)  # 5 s, 100 m: a tunnel
    self.assertEqual(m.state, MapState.reckoning)
    best, _, margin = nearest(outs[-1])
    self.assertAlmostEqual(best, before[0] - 100. * v * DT, delta=1.)
    self.assertAlmostEqual(margin, before[2] + mb.DR_GROWTH * 100. * v * DT, delta=0.5)  # less sure as it goes
    outs, s = self.drive(m, s, v, [lambda x: fix_at(ROAD, x)])
    self.assertEqual(m.state, MapState.ok)
    self.assertAlmostEqual(nearest(outs[-1])[0], BEND_AT - (s - v * DT), delta=20.)

  def test_reckoning_ends(self):
    for v, frames in ((20., int(mb.DR_MAX_M / 20. / DT) + 2), (1., int(mb.DR_MAX_S / DT) + 2)):
      with self.subTest(v=v):
        road = Road([(1200., None, 0), (60., 50., 1), (300., None, 0)])
        m = bends_for(road)
        m.ahead(fix_at(road, 0., v=v), v, DT)
        out = []
        for _ in range(frames):
          out = m.ahead(Fix(), v, DT)
        self.assertEqual(out, [])
        self.assertEqual(m.state, MapState.no_fix)

  def test_nothing_to_reckon_without_a_fix_first(self):
    m = bends_for()
    self.assertEqual(m.ahead(Fix(), 20., DT), [])

  def test_a_bend_passed_while_reckoning_is_gone(self):
    m, v = bends_for(), 20.
    _, s = self.drive(m, BEND_AT - 60., v, [lambda x: fix_at(ROAD, x)])
    outs, _ = self.drive(m, s, v, [None] * 160)  # 160 m on: through the bend and out of it
    self.assertEqual(outs[-1], [])
    self.assertTrue(all(best > 0. for best, _, _ in [nearest([p]) for p in outs[60]]))

  def test_nothing_reckoned_past_the_maps_end(self):
    m = bends_for()
    m.ahead(fix_at(ROAD, 100.), 20., DT)
    m.ahead(fix_at(ROAD, ROAD.length - 12.), 20., DT)  # past mapd's last node
    self.assertEqual(m.state, MapState.past_end)
    self.assertEqual(m.ahead(Fix(), 20., DT), [])

  def test_mapd_clearing_its_path_is_reckoned(self):
    m = bends_for()
    before = nearest(m.ahead(fix_at(ROAD, 100.), 20., DT))[0]
    m.set_curvatures([])
    out = m.ahead(fix_at(ROAD, 101.), 20., DT)
    self.assertEqual(m.state, MapState.reckoning)
    self.assertAlmostEqual(nearest(out)[0], before - 1., delta=0.1)

  def test_a_fix_straying_off_the_path_for_a_moment(self):
    m, v = bends_for(), 20.
    _, s = self.drive(m, 50., v, [lambda x: fix_at(ROAD, x, acc=10.)] * 20)
    stray = int((mb.STRAY_S - 0.5) / DT)
    outs, s = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, acc=10., east=30.)] * stray)  # past 2 x 10 m
    self.assertTrue(all(outs))
    self.assertEqual(m.state, MapState.reckoning)
    outs, s = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, acc=10.)])
    self.assertEqual(m.state, MapState.ok)

  def test_a_car_that_left_the_path_stays_off_it(self):
    m, v = bends_for(), 20.
    _, s = self.drive(m, 50., v, [lambda x: fix_at(ROAD, x)] * 20)
    outs, s = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, east=40.)] * (int(mb.STRAY_S / DT) + 2))
    self.assertEqual(outs[-1], [])
    self.assertEqual(m.state, MapState.off_path)
    outs, _ = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, east=40.)] * 5)  # and does not reckon again
    self.assertEqual(outs[-1], [])

  def test_a_heading_the_other_way_is_ridden_out_then_believed(self):
    m, v = bends_for(), 20.
    _, s = self.drive(m, 50., v, [lambda x: fix_at(ROAD, x)] * 20)
    outs, s = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, bearing=180.)] * 10)
    self.assertTrue(outs[-1])
    outs, _ = self.drive(m, s, v, [lambda x: fix_at(ROAD, x, bearing=180.)] * int(mb.STRAY_S / DT))
    self.assertEqual(outs[-1], [])
    self.assertEqual(m.state, MapState.wrong_heading)
