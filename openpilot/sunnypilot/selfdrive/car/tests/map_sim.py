"""
Simulated OSM map, GPS and camera for SCC-L's map bends (map_bends.py), in closed loop with the stock-ACC plant
(test_icbm_scc_long_scenarios.Loop): a road drawn as (length, radius, side) pieces, its nodes laid out as OSM does
(every 10 m on straights, 5 m in bends), their curvature computed as mapd computes it (a circle through three nodes,
averaged over three), a GPS fix with the error of a given signal (correlated noise, a bias, drop-outs, a reported
accuracy that may be too low), and a camera that reads far bends gentler (long_controller.CURVE_GAIN) and may see the
road only so far (a crest). And the car's own map (CarMap) as opendbc hands it on: the road's bends as segments with a
curvature at each end, read coarse, placed a little off, to a horizon, updated a few times a second.
"""
import math
import random
from dataclasses import dataclass, field

import numpy as np

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.car_map_bends import CarMapBends
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import EARTH_R, Fix, MapBends
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import road_plan

KPH = CV.KPH_TO_MS
LAT0, LON0 = 46.77, 23.6  # anywhere: Cluj


class Road:
  """pieces: (length m, radius m or None, +1 left / -1 right). Heading 0 = north."""
  def __init__(self, pieces, ds=1.):
    self.pieces = pieces
    self.segs, s = [], 0.
    for length, radius, side in pieces:
      self.segs.append((s, s + length, 0. if radius is None else side / radius))
      s += length
    self.length = s
    n = int(s / ds) + 2
    self.s = np.arange(n) * ds
    k = np.array([self.k(x) for x in self.s])
    heading = np.concatenate([[0.], np.cumsum(k[:-1] * ds)])  # rad, counter-clockwise from north
    self.x = np.concatenate([[0.], np.cumsum(-np.sin(heading[:-1]) * ds)])  # east
    self.y = np.concatenate([[0.], np.cumsum(np.cos(heading[:-1]) * ds)])   # north
    self.heading = heading

  def k(self, s: float) -> float:
    for a, b, kk in self.segs:
      if a <= s < b:
        return kk
    return 0.

  def at(self, s: float):
    """east, north (m) and bearing (deg, clockwise from north) at s."""
    s = min(max(s, 0.), self.s[-1])
    x = float(np.interp(s, self.s, self.x))
    y = float(np.interp(s, self.s, self.y))
    h = float(np.interp(s, self.s, self.heading))
    return x, y, (-math.degrees(h)) % 360.

  def nodes(self, offset=(0., 0.)):
    """OSM-like nodes: every 10 m on straights, every 5 m in bends."""
    out, s = [], 0.
    while s <= self.length:
      out.append(s)
      s += 5. if abs(self.k(s)) > 1e-6 or abs(self.k(s + 5.)) > 1e-6 else 10.
    return [self._latlon(*self.at(x)[:2], offset) for x in out]

  @staticmethod
  def _latlon(x, y, offset=(0., 0.)):
    x, y = x + offset[0], y + offset[1]
    lat = LAT0 + math.degrees(y / EARTH_R)
    lon = LON0 + math.degrees(x / (EARTH_R * math.cos(math.radians(LAT0))))
    return lat, lon


def mapd_curvatures(nodes):
  """mapd's MapCurvatures from nodes: the circle through each node and its neighbours, averaged over three."""
  xy = [((lon - LON0) * math.pi / 180 * EARTH_R * math.cos(math.radians(LAT0)), (lat - LAT0) * math.pi / 180 * EARTH_R)
        for lat, lon in nodes]
  raw = []
  for i in range(1, len(xy) - 1):
    (ax, ay), (bx, by), (cx, cy) = xy[i - 1], xy[i], xy[i + 1]
    ab, bc, ac = math.hypot(bx - ax, by - ay), math.hypot(cx - bx, cy - by), math.hypot(cx - ax, cy - ay)
    area2 = abs((bx - ax) * (cy - ay) - (by - ay) * (cx - ax))
    raw.append((nodes[i], 2. * area2 / (ab * bc * ac) if ab * bc * ac > 1e-9 else 0., ab + bc))
  out = []
  for i in range(1, len(raw) - 1):
    ks = [raw[j][1] for j in (i - 1, i, i + 1)]
    ls = [raw[j][2] for j in (i - 1, i, i + 1)]
    out.append((raw[i][0][0], raw[i][0][1], sum(k * l for k, l in zip(ks, ls, strict=True)) / sum(ls)))
  return out


@dataclass
class Gps:
  """A fix: correlated noise (sigma m, tau s), an along-track and a cross-track bias (m), the accuracy it reports,
  drop-outs as (from s, to s) of road position, and noise on its heading."""
  sigma: float = 2.
  accuracy: float = 3.
  tau: float = 5.
  along_bias: float = 0.
  cross_bias: float = 0.
  dropouts: list = field(default_factory=list)
  bearing_sigma: float = 2.
  seed: int = 1

  def __post_init__(self):
    self.rng = random.Random(self.seed)
    self.ex = self.ey = 0.

  def fix(self, road: Road, s: float, v: float) -> Fix:
    a = math.exp(-DT_MDL / self.tau)
    q = self.sigma * math.sqrt(1 - a * a)
    self.ex = a * self.ex + q * self.rng.gauss(0., 1.)
    self.ey = a * self.ey + q * self.rng.gauss(0., 1.)
    x, y, bearing = road.at(s + self.along_bias)
    h = math.radians(bearing)
    x += self.ex + self.cross_bias * math.cos(h)
    y += self.ey - self.cross_bias * math.sin(h)
    lat, lon = Road._latlon(x, y)
    has_fix = not any(a0 <= s <= b0 for a0, b0 in self.dropouts)
    return Fix(lat, lon, (bearing + self.rng.gauss(0., self.bearing_sigma)) % 360., v, self.accuracy, 5., has_fix)


@dataclass
class CarMap:
  """The car's own map (VW PSD through opendbc's get_route_ahead()): each bend of the road a segment, its curvature read
  x `gain` (the owner's drives: 0.60-1.16) and never sharper than VW's code goes (SATURATION), placed `offset` m
  further than it is (their spread: -23..+23 m), to `horizon` m ahead, its position updated every `update_s`. `extra`:
  bends it has that the road has not, (start m, length m, radius m)."""
  SATURATION = 0.0152  # 1/m, R 66 m
  gain: float = 0.9
  offset: float = 0.
  horizon: float = 900.
  update_s: float = 0.2
  extra: list = field(default_factory=list)

  def __post_init__(self):
    self.last_t, self.cache = -math.inf, (False, [], [])

  def route(self, road: Road, s: float, t: float):
    if t - self.last_t < self.update_s:
      return self.cache
    self.last_t = t
    pieces = [(a, b, kk) for a, b, kk in road.segs if kk != 0.] + [(a, a + length, 1. / r) for a, length, r in self.extra]
    dists, curvs = [], []
    for a, b, kk in sorted(pieces):
      a_rel, b_rel = a + self.offset - s, b + self.offset - s
      if b_rel <= 0. or a_rel > self.horizon:
        continue
      k = math.copysign(min(abs(kk) * self.gain, self.SATURATION), kk)
      dists += [max(a_rel, 0.), b_rel]
      curvs += [k, k]
    self.cache = (True, dists, curvs)
    return self.cache


class MapLoop(Loop):
  """SCC-L in closed loop on `road` (what the camera sees and the car drives), the map drawn from `map_road` (default
  the same road), the fix from `gps`. The camera reads far bends gentler (CURVE_GAIN) and sees no further than
  `camera_m` ahead (a crest)."""
  def __init__(self, v_kph, ceiling_kph, road: Road, map_road: Road | None = None, gps: Gps | None = None,
               camera_m: float = math.inf, use_map: bool = True, map_offset=(0., 0.), car_map: CarMap | None = None,
               crest_both: bool = False, street_type: int = 0, **kw):
    super().__init__(v_kph, ceiling_kph, road.k, **kw)
    self.road = road
    self.street_type = street_type  # the car's map: 0 unknown, 1 in town, 2 out of town, 3 motorway
    self.gps = gps or Gps()
    self.camera_m = camera_m
    self.use_map = use_map
    self.bends = MapBends()
    self.bends.set_curvatures(mapd_curvatures((map_road or road).nodes(map_offset)))
    self.car_map = car_map
    self.car_bends = CarMapBends()
    self.crest_both = crest_both
    self.map_bend_frames = 0
    self.map_used_frames = 0
    self.first_lower = None  # (s, time) of the first set speed lowering
    self.alerts = []

  def plan(self):
    s0, blind = self.car.s, self.camera_m

    def k_cam(x):
      return self.road.k(x) if x - s0 <= blind else 0.
    v_at = (lambda t: self.plan_v(self.car, t)) if self.plan_v else None
    p = road_plan(self.car.v, s0, k_cam, v_at)
    p["rate_z"] = [r / float(np.interp(t, lc.CURVE_GAIN_T, lc.CURVE_GAIN)) for r, t in zip(p["rate_z"], p["t"], strict=True)]
    return p

  def extra_inputs(self) -> dict:
    if not self.use_map and self.car_map is None:
      return {"street_type": self.street_type}
    pts = self.bends.ahead(self.gps.fix(self.road, self.car.s, self.car.v), self.car.v, DT_MDL) if self.use_map else []
    if self.car_map is not None:
      pts = pts + self.car_bends.ahead(*self.car_map.route(self.road, self.car.s, self.car.time), self.car.v, DT_MDL)
    return {"map_pts": sorted(pts, key=lambda p: p[0]), "crest_both": self.crest_both, "street_type": self.street_type}

  def step(self, buttons=(), override=False):
    set_before = self.car.set_kph
    super().step(buttons, override)
    if self.first_lower is None and self.car.set_kph < set_before:
      self.first_lower = (self.car.s, self.car.time)
    if self.frame % 5 == 0:
      self.map_bend_frames += self.scc.map_bend
      self.map_used_frames += self.scc.map_used > 0
      if self.scc.slow_down:
        self.alerts.append((self.car.s, self.car.time))


def drive_bend(v_kph, before_m, radius, length=None, side=1, after_m=300., personality=1, coarse=True, **kw):
  """Drives a straight then one bend; returns the loop and the bend's (start, end)."""
  length = length or max(radius * 1.2, 30.)
  road = Road([(before_m, None, 0), (length, radius, side), (after_m, None, 0)])
  loop = MapLoop(v_kph, v_kph, road, personality=personality, coarse=coarse, **kw)
  return run_to_end(loop, road), (before_m, before_m + length)


def run_to_end(loop, road, max_s=600.):
  while loop.car.s < road.length - 5. and loop.car.time < max_s:
    loop.step()
  return loop


CRAWL_KPH = 5.  # "at the bend's speed already": within this of the speed the car enters it at


def bend_result(loop, road: Road, start, end):
  """In the bend: speed at its start, lowest speed, peak lateral acceleration; before it: where the set speed first came
  down (m before the bend), the first "Slow Down" (s before the car reached the bend), how long the car was already
  down at the bend's speed (s, within CRAWL_KPH of it) and how often the set speed went back up on the way."""
  tr = np.array(loop.trace)  # (s, v_kph, set_kph) at 100 Hz
  m = (tr[:, 0] >= start) & (tr[:, 0] < end)
  v_in = float(tr[np.argmax(tr[:, 0] >= start), 1])
  peak = float(max((v * KPH) ** 2 * abs(road.k(s)) for s, v, _ in tr[m]))
  t_bend = np.argmax(tr[:, 0] >= start) * 0.01
  warn = next((t_bend - t for s, t in loop.alerts if s < end), None)
  lowered = start - loop.first_lower[0] if loop.first_lower is not None and loop.first_lower[0] < end else None
  pre = tr[tr[:, 0] < start]
  crawl_s = float((pre[:, 1] <= v_in + CRAWL_KPH).sum() * 0.01)
  raises = int((np.diff(pre[:, 2]) > 0).sum())
  return {"v_in": v_in, "v_min": float(tr[m, 1].min()), "peak": peak, "warn": warn, "lowered_m": lowered,
          "crawl_s": crawl_s, "raises": raises}


def needed_m(v0_kph, v_bend_kph, prof) -> float:
  """What the ACC needs to come down: its lag at the start speed, braking at its cap, the profile's entry margin."""
  v0, vb = v0_kph * KPH, v_bend_kph * KPH
  return max(v0 ** 2 - vb ** 2, 0.) / (2. * lc.ACC_DECEL_CAP) + v0 * lc.ACC_LAG + vb * prof.entry_s


def bend_speed_kph(radius, prof) -> float:
  vc = math.sqrt(lc.a_lat_limit(15., prof) * radius)
  for _ in range(5):
    vc = math.sqrt(lc.a_lat_limit(vc, prof) * radius)
  return max(vc / KPH, 20.)
