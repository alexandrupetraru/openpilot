"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The car's own map's bends ahead for SCC-L (long_controller.py), beside mapd's (map_bends.py).

VW's navigation map hands the car its most likely route on CAN (PSD): road segments with a curvature at each end,
linear between (opendbc SpeedLimitManager.get_route_ahead(), carStateSP.routeCurvatureDist / routeCurvature). Replayed
on the owner's 6 drives (2.2 h moving): it showed 196 of 202 real bends (R <= 250 m) 150-400 m before them, placed
within -22..+23 m of where they began (p10..p90), and 10 of the 575 bends it showed were driven straight (2 %). It
needs no GPS fix and no OSM data. Its curvature is coarse (VW's 8-bit code saturates near R 66 m; it read 0.60-1.16 of
the measured), so it says where a bend is more than how sharp a tight one is: the camera's own read sets the speed
once it sees the bend, being the lower.

Its points follow every rule mapd's do in SCC-L: a gentle start, only part of the slowdown until the camera confirms
the bend, dropped for the drive when the camera sees straight there, alerts only once confirmed. Until the camera
confirms one, it is taken as up to 1 / GAIN_LOW sharper than it reads (and one read at VW's limit as at least R
SATURATED_R): in closed loop a bend read 40 % gentle (its low quartile) came in at 2.5-2.7 m/s^2 with "Slow Down" from
100-130 km/h, a hairpin read as R 66 m at 2.6. Only that first, partial slowdown goes deeper: it never aims under the
speed the ACC can still finish from, which stays over the bend's own speed for any bend it reads within that.

Points every STEP_M along each bend segment, counted back from its end (the start of the segment the car is on moves
with the car), MARGIN_M nearer than they read (their placement spread). A segment keeps its id from frame to frame
while its end stays within MATCH_M of where it was, so the camera's confirm and phantom memory holds it. Between the
car map's position updates, and through a stretch where it has no unique position (common right before a junction),
the distances are carried on by the car's speed, the latter for DR_MAX_M with the margin growing by DR_GROWTH.
"""
import math

from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import KAPPA_MIN

STEP_M = 10.
MARGIN_M = 25.       # m: p10..p90 of where it placed bends against where they began, -22..+23 m
AHEAD_MAX = 1000.
MATCH_M = 15.        # m: a segment whose end is within this of a known one's is that one
DR_MAX_M = 300.      # m carried on without a unique position (opendbc carries its limits ahead as far)
DR_GROWTH = 0.05     # of the distance carried, added to the margin
GAIN_LOW = 0.75      # its curvature read this low of the real one is covered before the camera confirms (p25: 0.60)
SATURATED = 0.014    # 1/m: a read at VW's limit (0.0152, R 66 m) may be any sharper bend
SATURATED_R = 40.    # m: such a bend is taken as at least this sharp until the camera confirms it


def route_from_sm(sm) -> tuple[bool, list, list]:
  """carStateSP's route ahead (valid, distances, curvatures); nothing where it is not subscribed."""
  try:
    car = sm['carStateSP']
    return bool(car.routeAheadValid), list(car.routeCurvatureDist), list(car.routeCurvature)
  except (KeyError, AttributeError):
    return False, [], []


class CarMapBends:
  def __init__(self):
    self.odo = 0.                 # m driven
    self.segs: list = []          # [id, end (m on the odometer), start, curvature at start, at end] on the route ahead
    self.next_id = 0
    self.anchor = None            # the last route read, and the odometer then: distances carried on between updates
    self.anchor_odo = 0.
    self.lost_m = 0.
    self.state = 0                # 0 no route, 1 in use, 2 carried on without a unique position

  def ahead(self, valid: bool, dists, curvs, v_ego: float, dt: float) -> list[tuple[float, float, tuple, float, float]]:
    """(distance, curvature, node, margin, curvature until the camera confirms) per bend point ahead, its distance
    already shortened by the margin, as map_bends.MapBends.ahead() with the fifth for SCC-L's unconfirmed target."""
    v_ego, dt = float(v_ego), float(dt)  # the odometer adds these up: plain floats, never numpy
    self.odo += max(v_ego, 0.) * dt
    margin = MARGIN_M
    if valid and len(dists) == len(curvs) and len(dists) % 2 == 0:
      route = tuple((float(a), float(b), float(ka), float(kb)) for a, b, ka, kb in
                    zip(dists[::2], dists[1::2], curvs[::2], curvs[1::2], strict=True))
      if route != self.anchor:  # a new read of where the car is on its map
        self.anchor, self.anchor_odo = route, self.odo
        self._match(route)
      self.lost_m = 0.
      self.state = 1 if self.segs else 0
    else:
      self.lost_m += max(v_ego, 0.) * dt
      if self.lost_m > DR_MAX_M:
        self.segs, self.anchor = [], None
      margin += DR_GROWTH * self.lost_m
      self.state = 2 if self.segs else 0

    out = []
    for seg_id, end, start, k_start, k_end in self.segs:
      length = end - start
      j = 0
      while True:
        pos = end - j * STEP_M
        if pos < start - 1e-6:
          break
        d = pos - self.odo
        frac = (pos - start) / length if length > 0. else 1.
        k = abs(k_start + (k_end - k_start) * frac)
        if 0. < d <= AHEAD_MAX and k >= KAPPA_MIN:
          m = min(margin, d)
          k_unsure = max(k / GAIN_LOW, 1. / SATURATED_R) if k >= SATURATED else k / GAIN_LOW
          out.append((max(d - m, 0.), k, ('car', seg_id, j), m, k_unsure))
        j += 1
    out.sort(key=lambda p: p[0])
    return out

  def _match(self, route) -> None:
    """The route read as segments on the odometer, each keeping the id of the known one it continues."""
    segs = []
    for a, b, ka, kb in route:
      if not all(map(math.isfinite, (a, b, ka, kb))) or b <= a:
        continue
      start, end = self.anchor_odo + a, self.anchor_odo + b
      known = min(self.segs, key=lambda s: abs(s[1] - end), default=None)
      if known is not None and abs(known[1] - end) <= MATCH_M and known[0] not in (s[0] for s in segs):
        seg_id = known[0]
      else:
        seg_id, self.next_id = self.next_id, self.next_id + 1
      segs.append([seg_id, end, start, ka, kb])
    self.segs = segs
