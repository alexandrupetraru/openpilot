"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The map's bends ahead for SCC-L (long_controller.py), on stock ACC + ICBM cars.

The camera reads a bend well only 3-4 s ahead and gentler further out (long_controller.CURVE_GAIN), while a stock ACC
that brakes at 0.8 m/s^2 after a second needs ~300 m to come down from 90 to 50 km/h: a sharp bend at speed is seen too
late for it. mapd (v1.12) knows the road ahead: `MapCurvatures`, its OSM path from the current way on, a curvature per
node (1/m, three-node circles averaged; merges and splits written as 0.0015). This places those nodes along the road
from the car's own fused GPS fix (gpsLocationSP) and hands SCC-L (distance, curvature) pairs, so SCC-L times a map bend
exactly as a camera one.

Used only when it plainly fits:
  - a fix (hasFix) no worse than ACCURACY_MAX: past it, the camera alone;
  - the car on the mapped path: within OFF_PATH_MIN (or OFF_PATH_K x the accuracy) of it, and heading its way within
    HEADING_MAX (a parallel road, the other carriageway, a junction mapd matched the wrong way: the map is not used);
  - the map's list still covering the road ahead (the car not past its last node).
A bend is taken closer than it reads by MARGIN_BASE + MARGIN_K x the accuracy (map geometry and the fix's error), so a
worse fix starts a little earlier, never later. Distances are smoothed between fixes (DIST_BLEND), so the approach
check SCC-L applies to every bend sees a steady approach, not GPS jitter. Through a lost fix (a tunnel, a cutting, a
bad patch) the bends already placed are dead-reckoned on the car's speed for DR_MAX_S / DR_MAX_M, their margin growing
by DR_GROWTH of the distance driven: a slowdown under way for a map bend is not dropped halfway (in closed loop it was,
and the car sped up into the bend at 5-10 m/s^2). Past that, or with no bend placed before the loss, nothing. A fix
that strays off the path or a heading that disagrees is dead-reckoned the same way for STRAY_S first: a weak fix (25 m)
wanders past the path's tolerance for a second at a time, and each time the slowdown let go and the set speed went up
before coming back down; a car that really left the path (a turn-off, the other carriageway) stays off.
"""
import json
import math
from dataclasses import dataclass

EARTH_R = 6371000.0
ACCURACY_MAX = 25.     # m: a worse fix and the map is not used
MARGIN_BASE = 5.       # m: OSM node placement and mapd's curvature from three nodes
MARGIN_K = 1.5         # x the fix's horizontal accuracy
OFF_PATH_MIN = 12.     # m from the mapped path: not on it
OFF_PATH_K = 2.        # x the accuracy
HEADING_MAX = 40.      # deg between the car's heading and the path's
HEADING_MIN_SPEED = 5.  # m/s: under this the GPS heading is not used
HEADING_ACCURACY_MAX = 30.  # deg: a heading less sure than this is not used
AHEAD_MAX = 1000.      # m of the map used: from 130 km/h the ACC needs ~550 m for a motorway bend (at 600 m one started
                       # only just in time); a far bend starts nothing before it needs to (SCC-L's start check)
KAPPA_MIN = 0.0016     # 1/m: gentler is no bend (mapd writes merges and splits as 0.0015)
DIST_BLEND = 0.3       # per frame: a node's distance follows the fix by this much, the rest dead-reckoned
DIST_JUMP = 20.        # m: a node this far from where it was reckoned starts afresh (a new path, a jump in the fix)
DR_MAX_S = 60.         # s of dead reckoning through a lost fix (a queue in a tunnel)
DR_MAX_M = 1000.       # m of it: a 300 m tunnel ending 100 m before a hairpin outlasted 300 m and the car sped up into it
DR_GROWTH = 0.05       # of the distance driven since the last good fix, added to the margin
STRAY_S = 2.           # s a fix off the path or a heading that disagrees is ridden out (dead-reckoned) before believed


class MapState:
  none = 0         # no map data
  no_fix = 1       # no fix, or not good enough
  off_path = 2     # the car is not on the mapped path
  wrong_heading = 3
  past_end = 4     # the car is past the map's last node
  ok = 5
  reckoning = 6    # the fix lost: the bends placed before are dead-reckoned


@dataclass
class Fix:
  latitude: float = 0.
  longitude: float = 0.
  bearing_deg: float = 0.
  speed: float = 0.
  accuracy: float = math.inf
  bearing_accuracy: float = math.inf
  has_fix: bool = False


def fix_from_gps(gps) -> Fix:
  """A Fix from gpsLocationSP (or a raw gpsLocation message)."""
  return Fix(float(gps.latitude), float(gps.longitude), float(gps.bearingDeg), float(gps.speed),
             float(gps.horizontalAccuracy), float(getattr(gps, 'bearingAccuracyDeg', math.inf)), bool(gps.hasFix))


def parse_curvatures(raw) -> list[tuple[float, float, float]]:
  """mapd's MapCurvatures JSON ([{latitude, longitude, curvature}, ...]) as (lat, lon, curvature); [] if unreadable."""
  try:
    data = json.loads(raw) if isinstance(raw, (str, bytes, bytearray)) else raw
    out = []
    for p in data or []:
      lat, lon, k = float(p["latitude"]), float(p["longitude"]), abs(float(p["curvature"]))
      if math.isfinite(lat) and math.isfinite(lon) and math.isfinite(k):
        out.append((lat, lon, k))
    return out
  except (TypeError, ValueError, KeyError):
    return []


def _xy(lat: float, lon: float, lat0: float, lon0: float) -> tuple[float, float]:
  """East, north in m from (lat0, lon0): equirectangular, exact enough over the kilometre ahead."""
  x = math.radians(lon - lon0) * EARTH_R * math.cos(math.radians(lat0))
  y = math.radians(lat - lat0) * EARTH_R
  return x, y


def _angle_diff(a: float, b: float) -> float:
  return abs((a - b + 180.) % 360. - 180.)


class MapBends:
  def __init__(self):
    self.nodes: list[tuple[float, float, float]] = []
    self.state = MapState.none
    self.off_path = 0.
    self.dist: dict[tuple[float, float], float] = {}  # node -> its smoothed distance ahead
    self.last_out: list = []      # what was handed out last with a good fix: (distance, curvature, node, margin)
    self.lost_s = 0.              # time and distance since the last good fix
    self.lost_m = 0.
    self.stray_s = 0.             # time the fix has been off the path or heading the other way

  def set_curvatures(self, nodes: list[tuple[float, float, float]]) -> None:
    self.nodes = nodes

  def ahead(self, fix: Fix, v_ego: float, dt: float) -> list[tuple[float, float, tuple[float, float], float]]:
    """(distance, curvature, node, margin) per map bend ahead, its distance already shortened by the margin (the best
    estimate is distance + margin); [] when the map is not used (self.state says why)."""
    v_ego, dt = float(v_ego), float(dt)  # every distance carried on from these: plain floats, never numpy
    if len(self.nodes) < 2:  # mapd has no path now (it may clear it without a fix): what was placed, dead-reckoned
      self.stray_s = 0.
      return self._reckon(v_ego, dt, MapState.none)
    if not fix.has_fix or not math.isfinite(fix.accuracy) or fix.accuracy > ACCURACY_MAX:
      self.stray_s = 0.
      return self._reckon(v_ego, dt)

    pts = [_xy(lat, lon, fix.latitude, fix.longitude) for lat, lon, _ in self.nodes]
    cum = [0.]
    for (x0, y0), (x1, y1) in zip(pts, pts[1:], strict=False):
      cum.append(cum[-1] + math.hypot(x1 - x0, y1 - y0))
    # the car (at the origin) projected onto the path: the nearest segment of the first stretch of the path within
    # reach, so a hairpin's far leg passing close never takes the car past the bend it is about to drive
    tol = max(OFF_PATH_MIN, OFF_PATH_K * fix.accuracy)
    best, nearest = None, math.inf
    for i, ((x0, y0), (x1, y1)) in enumerate(zip(pts, pts[1:], strict=False)):
      dx, dy = x1 - x0, y1 - y0
      seg2 = dx * dx + dy * dy
      if seg2 < 1e-6:
        continue
      u = min(max((-x0 * dx - y0 * dy) / seg2, 0.), 1.)
      d = math.hypot(x0 + u * dx, y0 + u * dy)
      nearest = min(nearest, d)
      if d <= tol:
        if best is None or d < best[0]:
          best = (d, i, u, math.degrees(math.atan2(dx, dy)) % 360.)
      elif best is not None:
        break  # the first close stretch is over
    self.off_path = nearest
    stray = None
    if best is None:
      stray = MapState.off_path if math.isfinite(nearest) else MapState.none
    elif fix.speed >= HEADING_MIN_SPEED and fix.bearing_accuracy <= HEADING_ACCURACY_MAX and \
         _angle_diff(best[3], fix.bearing_deg) > HEADING_MAX:
      stray = MapState.wrong_heading
    if stray is not None:
      self.stray_s += dt
      if self.stray_s <= STRAY_S and self.last_out:
        out = self._reckon(v_ego, dt)
        if out:
          return out
      self.state = stray
      self.dist.clear()
      self.last_out = []
      return []
    self.stray_s = 0.
    _, i, u, _ = best
    s_car = cum[i] + u * (cum[i + 1] - cum[i])
    if i == len(pts) - 2 and u >= 1.:
      self.state = MapState.past_end
      self.dist.clear()
      self.last_out = []  # all behind: nothing to reckon if the fix goes next
      return []

    self.state = MapState.ok
    self.lost_s = self.lost_m = 0.
    margin = MARGIN_BASE + MARGIN_K * fix.accuracy
    out, seen = [], {}
    for (lat, lon, k), s in zip(self.nodes, cum, strict=False):
      d = s - s_car
      if d <= 0. or d > AHEAD_MAX:
        continue
      node = (lat, lon)
      prev = self.dist.get(node)
      reckoned = prev - v_ego * dt if prev is not None else None
      d_s = d if reckoned is None or abs(d - reckoned) > DIST_JUMP else reckoned + DIST_BLEND * (d - reckoned)
      seen[node] = d_s
      if k >= KAPPA_MIN:
        out.append((max(d_s - margin, 0.), k, node, min(margin, d_s)))
    self.dist = seen
    self.last_out = out
    return out

  def _reckon(self, v_ego: float, dt: float, lost: int = MapState.no_fix) -> list:
    """The fix lost or not good enough: the bends placed before it, dead-reckoned for a while; then nothing."""
    self.lost_s += dt
    self.lost_m += max(v_ego, 0.) * dt
    if not self.last_out or self.lost_s > DR_MAX_S or self.lost_m > DR_MAX_M:
      self.state = lost
      self.dist.clear()
      self.last_out = []
      return []
    self.state = MapState.reckoning
    step = max(v_ego, 0.) * dt
    grow = DR_GROWTH * step
    out = []
    for d, k, node, margin in self.last_out:
      best = d + margin - step  # the best estimate moves with the car
      if best <= 0.:
        continue
      m = min(margin + grow, best)
      out.append((max(best - m, 0.), k, node, m))
    self.last_out = out
    self.dist = {node: d + m for d, _, node, m in out}
    return out
