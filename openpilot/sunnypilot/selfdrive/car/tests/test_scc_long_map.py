"""
SCC-L's map bends in closed loop (2026-12-02): is a bend the map knows of slowed for on time, neither late (the car
takes it over the profile's target, or "Slow Down" / "Prepare to Take Over" sounds) nor early (the car already crawling
at the bend's speed long before it, with traffic behind), and does that hold for every GPS signal the car meets?

The road is drawn as OSM and mapd draw it (map_sim.py: nodes every 10 m on straights and 5 m in bends, mapd's three-node
curvature); the fix has the error of a given signal (correlated noise, a bias along or across the road, a reported
accuracy, drop-outs); the camera reads far bends gentler, as fitted on the owner's drives; SCC-L at 20 Hz, ICBM at
100 Hz and the fitted stock ACC (1 s lag, 0.8 m/s^2) close the loop. Timing is judged against what the ACC needs to come
down: its lag at the start speed, braking at its cap, and the profile's entry margin (map_sim.needed_m).

  on time:   the bend taken at no more than the plan's lateral limit (+0.1), entered no more than ENTRY_OVER_KPH over
             its speed, no alert before it;
  not early: the first set-speed lowering at START_MIN..START_MAX x the distance the ACC needs (SCC-L starts gently, at
             its profile's start braking + MAP_A_START_ADD, where the ACC could brake at 0.8), the car at the bend's
             speed (within 5 km/h) for no more than CRAWL_MAX_S before it (the profile's entry margin, the fix's margin
             and the ACC's slow last few km/h: ~50 m before a hairpin or a town corner on a weak fix), and the set speed
             never raised on the way.

The car's own map (its route on CAN, car_map_bends.py) is a second source: alone (no GPS fix good enough, no OSM data)
it must time every bend the same, read as coarse as it is on the owner's drives (its curvature 0.60-1.16 of the real
one, never sharper than R 66 m, placed -23..+23 m off); with OSM too nothing may change.

What the maps cannot fix is pinned too, so a change that makes it worse shows: a bend over a crest (the camera sees
80 m) is still late, though far less than without the map; a map bend that is not there (a wrong match) costs a
bounded slowdown before the camera rules it out, once; the car's route reaching only 500 m at motorway speed is late.
"""
from functools import cache

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.tests.map_sim import (CarMap, Gps, MapLoop, Road, bend_result, bend_speed_kph,
                                                              drive_bend, mapd_curvatures, needed_m, run_to_end)
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc

RELAXED, STANDARD, AGGRESSIVE = 2, 1, 0
PEAK_MAX = lc.A_LAT_PLAN_MAX + 0.1
ENTRY_OVER_KPH = 3.
START_MIN, START_MAX = 1.0, 2.2
CRAWL_MAX_S = {RELAXED: 8.5, STANDARD: 8., AGGRESSIVE: 7.5}

# name: (speed km/h, straight before the bend m, radius m)
BENDS = {
  "motorway exit R60 from 100": (100, 650, 60),
  "hairpin R25 from 90": (90, 600, 25),
  "bend R40 from 70": (70, 450, 40),
  "town corner R20 from 50": (50, 300, 20),
  "bend R80 from 80": (80, 500, 80),
  "bend R120 from 100": (100, 650, 120),
  "motorway bend R180 from 120": (120, 900, 180),
  "motorway bend R250 from 130": (130, 900, 250),
}
FAST = ("motorway exit R60 from 100", "hairpin R25 from 90", "motorway bend R250 from 130")


def gps_for(name: str, before: float) -> Gps:
  return {
    "good (3 m)": lambda: Gps(2., 3.),
    "typical (10 m)": lambda: Gps(6., 10.),
    "weak (25 m)": lambda: Gps(15., 25.),
    "15 m behind (says 5 m)": lambda: Gps(3., 5., along_bias=-15.),
    "15 m ahead (says 5 m)": lambda: Gps(3., 5., along_bias=15.),
    "25 m behind (says 25 m)": lambda: Gps(15., 25., along_bias=-25.),
    "10 m to the side": lambda: Gps(3., 5., cross_bias=10.),
    "tunnel ending 100 m before": lambda: Gps(2., 3., dropouts=[(before - 400., before - 100.)]),
    "lost 250 m before, through it": lambda: Gps(2., 3., dropouts=[(before - 250., before + 200.)]),
    "too weak (40 m)": lambda: Gps(20., 40.),
  }[name]()


def car_map_for(name: str | None) -> CarMap | None:
  return None if name is None else {
    "car map": lambda: CarMap(),
    "car map reads 40 % gentle": lambda: CarMap(gain=0.6),   # its low quartile
    "car map reads 16 % sharp": lambda: CarMap(gain=1.16),   # its high quartile
    "car map 23 m further": lambda: CarMap(offset=23.),
    "car map 23 m nearer": lambda: CarMap(offset=-23.),
    "car map to 500 m": lambda: CarMap(horizon=500.),
  }[name]()


CAR_MAPS = ("car map", "car map reads 40 % gentle", "car map reads 16 % sharp", "car map 23 m further", "car map 23 m nearer")

SIGNALS = ("good (3 m)", "typical (10 m)", "weak (25 m)", "15 m behind (says 5 m)", "15 m ahead (says 5 m)", "25 m behind (says 25 m)",
           "10 m to the side",
           "tunnel ending 100 m before", "lost 250 m before, through it")


@cache
def run(bend: str, signal: str | None, personality: int = STANDARD, coarse: bool = True, camera_m: float = float('inf'),
        car_map: str | None = None):
  """One drive at a bend; signal None: no OSM (the camera alone, or with `car_map`). The bend's result and the ACC's
  need."""
  v, before, r = BENDS[bend]
  kw = {"use_map": False} if signal is None else {"gps": gps_for(signal, before)}
  kw["car_map"] = car_map_for(car_map)
  loop, (a, b) = drive_bend(v, before, r, personality=personality, coarse=coarse, camera_m=camera_m, **kw)
  res = bend_result(loop, loop.road, a, b)
  prof = lc.profile_for(personality)
  res["bend_kph"] = bend_speed_kph(r, prof)
  res["start"] = (res["lowered_m"] or 0.) / needed_m(v, res["bend_kph"], prof)
  res["map_bend"] = loop.map_bend_frames
  return res


def show(res) -> str:
  return ", ".join(f"{k} {v:.2f}" if isinstance(v, float) else f"{k} {v}" for k, v in res.items())


class TestMapBendTiming(OpenpilotTestCase):
  def assert_on_time(self, res):
    self.assertLessEqual(res["peak"], PEAK_MAX, show(res))
    self.assertLessEqual(res["v_in"], res["bend_kph"] + ENTRY_OVER_KPH, show(res))
    self.assertIsNone(res["warn"], show(res))

  def assert_not_early(self, res, personality=STANDARD):
    self.assertGreater(res["map_bend"], 0, show(res))  # the map timed it, not the camera
    self.assertGreaterEqual(res["start"], START_MIN, show(res))
    self.assertLessEqual(res["start"], START_MAX, show(res))
    self.assertLessEqual(res["crawl_s"], CRAWL_MAX_S[personality], show(res))
    self.assertEqual(res["raises"], 0, show(res))

  def test_standard_every_bend_every_signal(self):
    for bend in BENDS:
      for signal in SIGNALS:
        with self.subTest(bend=bend, signal=signal):
          res = run(bend, signal)
          self.assert_on_time(res)
          self.assert_not_early(res)

  def test_relaxed_and_aggressive(self):
    for personality in (RELAXED, AGGRESSIVE):
      for bend in BENDS:
        for signal in ("good (3 m)", "weak (25 m)"):
          with self.subTest(personality=personality, bend=bend, signal=signal):
            res = run(bend, signal, personality)
            self.assert_on_time(res)
            self.assert_not_early(res, personality)

  def test_the_profiles_keep_their_order(self):
    # Relaxed starts earliest and is at a bend's speed longest before it, Aggressive latest and shortest
    start = {p: np.median([run(b, "good (3 m)", p)["start"] for b in BENDS]) for p in (RELAXED, STANDARD, AGGRESSIVE)}
    crawl = {p: np.median([run(b, "good (3 m)", p)["crawl_s"] for b in BENDS]) for p in (RELAXED, STANDARD, AGGRESSIVE)}
    self.assertGreaterEqual(start[RELAXED], start[STANDARD])
    self.assertGreaterEqual(start[STANDARD], start[AGGRESSIVE])
    self.assertGreaterEqual(crawl[RELAXED], crawl[STANDARD])
    self.assertGreaterEqual(crawl[STANDARD], crawl[AGGRESSIVE])

  def test_one_km_h_steps(self):
    # "Fast steps" off (the default): every press 1 km/h, the slowdown takes longer to bring in
    for bend in BENDS:
      with self.subTest(bend=bend):
        res = run(bend, "good (3 m)", coarse=False)
        self.assert_on_time(res)
        self.assert_not_early(res)

  def test_the_map_is_why(self):
    # fast into a sharp bend the camera alone is late: over the steering's tested limit, with "Slow Down" at best
    for bend in FAST:
      with self.subTest(bend=bend):
        cam = run(bend, None)
        self.assertGreater(cam["peak"], lc.STEER_A_LAT, show(cam))
        self.assertIsNotNone(cam["warn"], show(cam))
        self.assert_on_time(run(bend, "good (3 m)"))

  def test_a_fix_too_weak_leaves_the_camera_alone(self):
    for bend in FAST:
      with self.subTest(bend=bend):
        weak, cam = run(bend, "too weak (40 m)"), run(bend, None)
        self.assertEqual(weak["map_bend"], 0)
        self.assertEqual((weak["v_in"], weak["peak"], weak["warn"]), (cam["v_in"], cam["peak"], cam["warn"]))


class TestCarMapBends(OpenpilotTestCase):
  def test_the_car_map_alone_every_bend(self):
    for bend in BENDS:
      for car_map in CAR_MAPS:
        with self.subTest(bend=bend, car_map=car_map):
          res = run(bend, None, car_map=car_map)
          self.assertLessEqual(res["peak"], PEAK_MAX, show(res))
          self.assertIsNone(res["warn"], show(res))
          if bend != "town corner R20 from 50":  # from 50 the camera sees it in time, the map need not
            self.assertGreater(res["map_bend"], 0, show(res))
          self.assertGreaterEqual(res["start"], START_MIN, show(res))
          self.assertLessEqual(res["start"], START_MAX, show(res))
          self.assertLessEqual(res["crawl_s"], CRAWL_MAX_S[STANDARD], show(res))
          # read sharper than it is, the first slowdown may go a little under what the camera then reads: one raise
          self.assertLessEqual(res["raises"], 1 if car_map == "car map reads 16 % sharp" else 0, show(res))
          self.assertLessEqual(res["v_in"], res["bend_kph"] + ENTRY_OVER_KPH, show(res))
          self.assertGreaterEqual(res["v_in"], res["bend_kph"] - 5., show(res))  # not taken needlessly slow

  def test_with_osm_too_nothing_changes(self):
    for bend in BENDS:
      with self.subTest(bend=bend):
        both, osm = run(bend, "good (3 m)", car_map="car map"), run(bend, "good (3 m)")
        self.assertAlmostEqual(both["v_in"], osm["v_in"], delta=1., msg=show(both))
        self.assertAlmostEqual(both["peak"], osm["peak"], delta=0.05, msg=show(both))
        self.assertIsNone(both["warn"])

  def test_a_bend_osm_misses_the_car_map_has(self):
    v, before, r = BENDS["motorway exit R60 from 100"]
    road = Road([(before, None, 0), (72., r, 1), (300., None, 0)])
    loop = MapLoop(v, v, road, map_road=Road([(before + 372., None, 0)]), personality=STANDARD, coarse=True,
                   gps=Gps(2., 3.), car_map=CarMap())
    res = bend_result(run_to_end(loop, road), road, before, before + 72.)
    self.assertLessEqual(res["peak"], PEAK_MAX, show(res))
    self.assertIsNone(res["warn"], show(res))

  def test_a_car_map_bend_that_is_not_there(self):
    # the car's map has a bend the road does not (its likely route was not the car's): 10 of 575 on the owner's drives
    for v, at, r, max_drop in ((100, 450, 50, 38), (70, 300, 20, 23), (130, 700, 250, 40), (50, 200, 15, 5)):
      with self.subTest(v=v, r=r):
        road = Road([(at + 900., None, 0)])
        loop = run_to_end(MapLoop(v, v, road, use_map=False, personality=STANDARD, coarse=True,
                                  car_map=CarMap(extra=[(at, 60., r)])), road)
        tr = np.array(loop.trace)
        self.assertLessEqual(v - tr[:, 1].min(), max_drop)
        self.assertEqual(loop.alerts, [])

  def test_a_short_route_at_motorway_speed(self):
    # the car's route reaching only 500 m (12 % of the time on the owner's drives, short ones mostly in town): from
    # 120-130 that is under what the ACC needs. Late, warned in good time, far better than the camera alone
    for bend in ("motorway bend R180 from 120", "motorway bend R250 from 130"):
      with self.subTest(bend=bend):
        res, cam = run(bend, None, car_map="car map to 500 m"), run(bend, None)
        self.assertLessEqual(res["peak"], 2.7, show(res))
        self.assertLess(res["peak"], cam["peak"] - 0.6, show(cam))
        if res["peak"] > PEAK_MAX:
          self.assertGreaterEqual(res["warn"], 6., show(res))


class TestMapFaults(OpenpilotTestCase):
  def drive(self, v, road, map_road=None, **kw):
    loop = MapLoop(v, v, road, map_road=map_road, personality=STANDARD, coarse=True, **{"gps": Gps(2., 3.), **kw})
    return run_to_end(loop, road)

  def test_a_bend_that_is_not_there(self):
    # the map has a bend the road does not (mapd matched the wrong way): the camera rules it out 8 s before it (a real
    # one reads 70-90 % there), the slowdown up to then is the cost, once, without an alert
    for v, at, r, max_drop in ((100, 450, 50, 36), (70, 300, 20, 27), (130, 700, 250, 36), (50, 200, 15, 13)):
      with self.subTest(v=v, r=r):
        road = Road([(at + 900., None, 0)])
        mroad = Road([(at, None, 0), (60., r, 1), (900., None, 0)])
        loop = self.drive(v, road, mroad)
        tr = np.array(loop.trace)
        low = int(np.argmin(tr[:, 1]))
        self.assertLessEqual(v - tr[low, 1], max_drop)
        self.assertGreater(tr[low, 0], at - 8. * v / 3.6 - 150.)  # the lowest only once near: it is not slowed for early
        back = np.flatnonzero(tr[low:, 1] >= v - 2.)
        self.assertTrue(len(back) and back[0] * 0.01 <= 18., "picks up again (the ACC at 0.9 m/s^2)")
        self.assertEqual(loop.alerts, [])
        self.assertTrue(loop.scc.map_phantoms)
        # remembered for the drive: past it again, nothing
        again = MapLoop(v, v, road, map_road=mroad, personality=STANDARD, coarse=True, gps=Gps(2., 3.))
        again.scc.map_phantoms = set(loop.scc.map_phantoms)
        again = run_to_end(again, road)
        self.assertGreaterEqual(np.array(again.trace)[:, 1].min(), v - 1.)

  def test_the_map_gentler_than_the_road(self):
    # OSM's R120 where the road is R60: the map slows some, the camera the rest, with "Slow Down" in good time
    road = Road([(650., None, 0), (72., 60., 1), (300., None, 0)])
    res = bend_result(self.drive(100, road, Road([(650., None, 0), (72., 120., 1), (300., None, 0)])), road, 650., 722.)
    cam = run("motorway exit R60 from 100", None)
    self.assertLess(res["peak"], cam["peak"] - 3.)
    self.assertGreaterEqual(res["warn"], 5.)

  def test_the_map_misplaced(self):
    # OSM's nodes 60 m off along the road (a bad trace): nearer is early only, further is still taken under the limit
    road = Road([(650., None, 0), (72., 60., 1), (300., None, 0)])
    for shift, peak_max in ((-60., PEAK_MAX), (60., lc.STEER_A_LAT)):
      with self.subTest(shift=shift):
        res = bend_result(self.drive(100, road, road, map_offset=(0., shift)), road, 650., 722.)
        self.assertLessEqual(res["peak"], peak_max, show(res))
        self.assertLessEqual(res["v_in"], 41. + 5., show(res))

  def test_a_parallel_road_or_the_other_carriageway_is_not_used(self):
    road = Road([(650., None, 0), (72., 60., 1), (300., None, 0)])
    cam = run("motorway exit R60 from 100", None)
    parallel = self.drive(100, road, road, map_offset=(40., 0.))
    other = MapLoop(100, 100, road, personality=STANDARD, coarse=True, gps=Gps(2., 3.))
    other.bends.set_curvatures(mapd_curvatures(list(reversed(road.nodes()))))  # the same line, the other way
    other = run_to_end(other, road)
    for name, loop in (("parallel", parallel), ("other carriageway", other)):
      with self.subTest(name):
        res = bend_result(loop, road, 650., 722.)
        self.assertEqual(loop.map_used_frames, 0)
        self.assertEqual((res["v_in"], res["peak"]), (cam["v_in"], cam["peak"]))

  def test_over_a_crest(self):
    # the camera sees 80 m: it calls the map's bend a phantom and confirms it only once over the crest. The map has
    # slowed the car by then; the rest comes late, with an alert. Pinned so it does not get worse
    for bend, peak_max, warn_min in (("motorway exit R60 from 100", 3.0, 4.), ("hairpin R25 from 90", 3.8, 5.),
                                     ("motorway bend R250 from 130", 2.8, 2.)):
      with self.subTest(bend=bend):
        res, cam = run(bend, "good (3 m)", camera_m=80.), run(bend, None, camera_m=80.)
        self.assertLessEqual(res["peak"], peak_max, show(res))
        self.assertLess(res["peak"], cam["peak"] / 1.8, show(cam))
        if res["peak"] > lc.STEER_A_LAT:
          self.assertGreaterEqual(res["warn"], warn_min, show(res))


class TestCrestWithBothMaps(OpenpilotTestCase):
  """The owner's toggle SccLongCrestBothMaps (LongInputs.crest_both, off by default): a bend both maps show is not ruled
  out by a camera that cannot see past a crest. Pinned both ways, so either setting is known."""
  CRESTS = (("hairpin R25 from 90", 3.6, 2.3), ("bend R40 from 70", 3.4, 2.3), ("motorway exit R60 from 100", 2.3, 2.3))

  def drive(self, bend, on):
    v, before, r = BENDS[bend]
    loop, (a, b) = drive_bend(v, before, r, camera_m=80., gps=Gps(2., 3.), car_map=CarMap(), crest_both=on)
    return bend_result(loop, loop.road, a, b)

  def test_over_a_crest(self):
    for bend, peak_off, peak_on in self.CRESTS:
      with self.subTest(bend=bend):
        off, on = self.drive(bend, False), self.drive(bend, True)
        self.assertLessEqual(off["peak"], peak_off, show(off))
        self.assertLessEqual(on["peak"], peak_on, show(on))
        self.assertEqual(on["raises"], 0, show(on))

  def test_the_price_a_bend_both_maps_show_that_is_not_there(self):
    for v, at, r, max_drop_off, max_drop_on in ((100, 450, 50, 50, 57), (70, 300, 20, 27, 36), (130, 700, 250, 40, 47)):
      for on, max_drop in ((False, max_drop_off), (True, max_drop_on)):
        with self.subTest(v=v, r=r, on=on):
          road = Road([(at + 900., None, 0)])
          mroad = Road([(at, None, 0), (60., r, 1), (900., None, 0)])
          loop = run_to_end(MapLoop(v, v, road, map_road=mroad, personality=STANDARD, coarse=True, gps=Gps(2., 3.),
                                    car_map=CarMap(extra=[(at, 60., r)]), crest_both=on), road)
          tr = np.array(loop.trace)
          self.assertLessEqual(v - tr[:, 1].min(), max_drop)
          self.assertEqual(loop.alerts, [])
