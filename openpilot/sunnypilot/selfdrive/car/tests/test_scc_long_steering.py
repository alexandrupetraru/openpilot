"""
SCC-L and how far the steering is known to follow (2026-12-02).

The Tiguan Mk3's rack followed openpilot to 2.47 m/s^2 on the owner's car and another Tiguan Mk3's latched a fault at 2.6;
at 2.5 openpilot tells the driver to be ready (opendbc values.RACK_TESTED_LATERAL_ACCEL). So:
  - no profile plans a bend over A_LAT_PLAN_MAX (2.2), whatever its own limit;
  - a bend the car would take over STEER_START_A_LAT is slowed for however small the drop;
  - a bend the car cannot be slowed for in time, or that is tighter than the steering takes even at the ACC's lowest
    speed (a small roundabout, a hairpin), is announced: "Slow Down", early enough to brake, also when the ACC brakes
    weaker than fitted.
Closed loop: SCC-L at 20 Hz, ICBM at 100 Hz, the fitted stock-ACC plant, on roads drawn as the model reads them (far
bends gentler, by the median fitted on the owner's 252 bends).
"""
import dataclasses
import math
import random

import numpy as np

from opendbc.car.volkswagen.values import RACK_TESTED_LATERAL_ACCEL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import KPH, LongInputs, arrival_speed

WARN_S = 2.5  # the least warning before a bend the steering cannot take: time to see it and brake


def road(*parts):
  """(length, radius or None) pieces from s = 0: the curvature along the road and the bends' (start, end, radius)."""
  segs, s = [], 0.
  for length, radius in parts:
    segs.append((s, s + length, radius))
    s += length

  def k(x):
    for a, b, r in segs:
      if a <= x < b:
        return 0. if r is None else 1. / r
    return 0.
  return k, [(a, b, r) for a, b, r in segs if r is not None], s


class ModelLoop(Loop):
  """The closed loop on a plan read as the model reads it: a bend t seconds ahead looks gentler by the fitted gain."""
  def plan(self):
    p = super().plan()
    p["rate_z"] = [r / float(np.interp(t, lc.CURVE_GAIN_T, lc.CURVE_GAIN)) for r, t in zip(p["rate_z"], p["t"], strict=True)]
    return p


def drive(v_kph, parts, personality=2, weak_acc=False, lead=None, seconds=None):
  """Drives the road; returns, per bend, the peak lateral acceleration in it and how long before it was warned."""
  k, bends, total = road(*parts)
  loop = ModelLoop(v_kph, v_kph, k, personality=personality, lead=lead)
  if weak_acc:  # another Tiguan Mk3's measured braking for a lowered set speed: ~0.2 m/s^2 per 5 km/h (a third of the fit)
    loop.car.p = dataclasses.replace(loop.car.p, gap_kph_per_ms2=25.)
  trace, alerts = [], []
  while loop.car.s < total and loop.car.time < 300.:
    loop.step()
    trace.append((loop.car.s, loop.car.v, loop.car.time))
    if loop.scc.slow_down:
      alerts.append(loop.car.time)
  arr = np.array(trace)
  out = []
  for a, b, r in bends:
    m = (arr[:, 0] >= a) & (arr[:, 0] < b)
    peak = float((arr[m, 1] ** 2).max() / r)
    t_in = float(arr[np.argmax(arr[:, 0] >= a), 2])
    first = next((t for t in alerts if t <= t_in), None)
    out.append((r, peak, None if first is None else t_in - first))
  return out, loop


class TestSteeringLimit(OpenpilotTestCase):
  def test_constants_match_the_steering(self):
    assert lc.STEER_A_LAT == RACK_TESTED_LATERAL_ACCEL
    assert lc.A_LAT_PLAN_MAX <= RACK_TESTED_LATERAL_ACCEL - 0.3 + 1e-9
    assert lc.A_LAT_PLAN_MAX < lc.STEER_START_A_LAT < lc.STEER_A_LAT

  def test_no_profile_plans_over_the_steering(self):
    for personality in (0, 1, 2):
      prof = lc.profile_for(personality)
      for v_kph in range(0, 200, 5):
        a = lc.a_lat_limit(v_kph * KPH, prof)
        assert a <= lc.A_LAT_PLAN_MAX + 1e-9, (personality, v_kph)
        assert a == min(float(np.interp(v_kph * KPH, lc.A_LAT_BP, prof.a_lat_v)), lc.A_LAT_PLAN_MAX)
    # the owner's profile (Relaxed) is already under it: unchanged
    relaxed = lc.profile_for(2)
    assert max(relaxed.a_lat_v) <= lc.A_LAT_PLAN_MAX

  def test_arrival_speed(self):
    v = 70 * KPH
    inp = LongInputs(v_ego=v)
    floor = lc.MIN_V + lc.ACC_GAP_BASE_KPH * KPH
    # far enough to brake down to the floor at the ACC's hardest
    assert abs(arrival_speed(inp, 500., 1.) - floor) < 1e-9
    # close: the lag first, then the ACC's hardest
    d = 60.
    expect = math.sqrt(v ** 2 - 2. * lc.ACC_DECEL_CAP * (d - v * 1.))
    assert abs(arrival_speed(inp, d, 1.) - expect) < 1e-9
    # what the ACC has been seen giving only ever lowers the braking counted on, never the lag
    weak = math.sqrt(v ** 2 - 2. * 0.2 * (d - v * 1.))
    assert abs(arrival_speed(inp, d, 1., decel_seen=0.2) - weak) < 1e-9
    assert arrival_speed(inp, d, 1., decel_seen=5.) == arrival_speed(inp, d, 1.)
    assert arrival_speed(inp, d, 1., decel_seen=float('nan')) == arrival_speed(inp, d, 1.)
    assert arrival_speed(inp, d, 1., decel_seen=-1.) == v  # speeding up: no braking counted on
    # a car slower than its lowest set speed speeds up toward it, by what the ACC can give over the distance
    slow = LongInputs(v_ego=10 * KPH)
    assert abs(arrival_speed(slow, 2., 1.) - math.sqrt((10 * KPH) ** 2 + 2. * lc.ACC_ACCEL_MAX * 2.)) < 1e-9
    assert arrival_speed(slow, 200., 1.) == floor
    # ...or toward where it is heading (its set speed) with nothing close ahead
    assert arrival_speed(slow, 200., 1., heading=50 * KPH) == 50 * KPH
    assert abs(arrival_speed(slow, 20., 1., heading=50 * KPH) - math.sqrt((10 * KPH) ** 2 + 2. * lc.ACC_ACCEL_MAX * 20.)) < 1e-9
    # following a close car, the ACC is held to it for now: the floor stands (the car ahead may still leave: see below)
    following = LongInputs(v_ego=10 * KPH, lead=True, lead_d=12., lead_v=10 * KPH)
    assert arrival_speed(following, 200., 1., heading=50 * KPH) == floor
    # a slower car ahead never lowers what the car itself may reach by braking
    lead = LongInputs(v_ego=v, lead=True, lead_d=20., lead_v=15 * KPH)
    assert arrival_speed(lead, 60., 1.) == arrival_speed(inp, 60., 1.)

  def test_roundabouts_at_the_acc_floor(self):
    """From town speed (50) into roundabouts: the ones the steering takes at 20 km/h are driven without a word, under
    the steering's limit; the tighter ones are announced early enough to brake."""
    for radius in (10, 12, 15, 20, 25, 30):
      parts = [(350., None), (10., 25.), (radius * 2.4, radius), (10., 25.), (300., None)]
      bends, _ = drive(50, parts)
      _, peak, warned = bends[1]
      if (21 * KPH) ** 2 / radius > lc.STEER_A_LAT:
        assert warned is not None and warned >= WARN_S, (radius, peak, warned)
      else:
        assert peak <= lc.STEER_A_LAT, (radius, peak)
        assert all(w is None for _, _, w in bends), (radius, bends)

  def test_hairpin(self):
    bends, _ = drive(40, [(250., None), (25., 10.), (250., None)])
    _, peak, warned = bends[0]
    assert peak > lc.STEER_A_LAT and warned is not None and warned >= WARN_S, (peak, warned)

  def test_every_bend_is_taken_under_the_steering_or_announced(self):
    """Town to national-road speeds, gentle to sharp bends, every profile: a bend is either taken under the steering's
    limit or announced at least WARN_S before it."""
    for personality in (2, 1, 0):
      for v_kph in (50, 70, 90):
        for radius in (30, 45, 60, 90, 150, 250):
          if (v_kph * KPH) ** 2 / radius < 1.0:
            continue
          bends, _ = drive(v_kph, [(400., None), (radius * 1.2, radius), (400., None)], personality=personality)
          _, peak, warned = bends[0]
          assert peak <= lc.STEER_A_LAT + 0.05 or (warned is not None and warned >= WARN_S), \
            (personality, v_kph, radius, peak, warned)

  def test_a_small_drop_over_the_steering_is_still_slowed_for(self):
    # Standard at 70 into a bend planned at 2.2 m/s^2 for 65 km/h: under its 5 km/h smallest drop it was taken at
    # 2.5 m/s^2, over the steering's limit, warned 1.9 s before
    bends, _ = drive(70, [(400., None), (180., 150.), (400., None)], personality=1)
    _, peak, warned = bends[0]
    assert peak <= lc.STEER_A_LAT, peak
    assert warned is None, warned

  def test_a_weaker_acc_is_caught_by_what_it_gives(self):
    for personality in (2, 1):
      for v_kph, radius in ((50, 60), (70, 90), (90, 150), (70, 45)):
        bends, _ = drive(v_kph, [(400., None), (radius * 1.2, radius), (400., None)], personality=personality,
                         weak_acc=True)
        _, peak, warned = bends[0]
        assert peak <= lc.STEER_A_LAT + 0.05 or (warned is not None and warned >= WARN_S), \
          (personality, v_kph, radius, peak, warned)

  def test_following_a_slow_car_into_a_tight_roundabout_is_still_announced(self):
    # the car ahead may take the first exit while this one goes on round: its ACC then goes back up to its lowest set
    # speed, which the steering cannot take there. So a slow car ahead never silences it
    def lead(time, s):
      return 15., 14 * KPH
    bends, _ = drive(30, [(250., None), (10., 25.), (24., 10.), (10., 25.), (100., None)], lead=lead)
    _, _, warned = bends[1]
    assert warned is not None and warned >= WARN_S, bends

  def test_a_noisy_straight_presses_nothing_and_warns_nothing(self):
    """The model's far curvature on a straight at speed, as measured on the owner's motorway night drive (a8, 12934
    frames over 70 km/h): p99 0.0003 1/m at 1-3 s, 0.0005 at 5 s, 0.0006 at 6 s, 0.0012 at 8-10 s, and single-frame
    spikes up to 0.015 at 6-10 s. Drawn here at that p99 for every frame plus a spike in 1 % of frames."""
    rng = random.Random(7)
    k, _, total = road((3000., None))
    sigma_t, sigma_v = [1., 3., 5., 6., 8., 10.], [0.00011, 0.00013, 0.00018, 0.00023, 0.00045, 0.00045]

    class Noisy(ModelLoop):
      def plan(self):
        p = super().plan()
        spike = rng.random() < 0.01
        out = []
        for r, v, t in zip(p["rate_z"], p["v"], p["t"], strict=True):
          kappa = rng.gauss(0., float(np.interp(t, sigma_t, sigma_v)))
          if spike and t >= 6.:
            kappa += 0.015
          out.append(r + kappa * v)
        p["rate_z"] = out
        return p
    for personality in (2, 1, 0):
      for v_kph in (70, 90, 120):
        loop = Noisy(v_kph, v_kph, k, personality=personality)
        alerts = 0
        while loop.car.s < total:
          loop.step()
          alerts += loop.scc.slow_down
        assert loop.car.presses == 0 and alerts == 0, (personality, v_kph, loop.car.presses, alerts)

  @staticmethod
  def _lead_leaves(lead_kph, set_kph, radius, leave_before, coarse, brake=0., v0_kph=None):
    """Following a car toward a turn (it may brake first); it turns off leave_before m before the turn. The peak lateral
    acceleration in the turn and how long before it "Slow Down" came (None: never)."""
    bend_start = 300.
    k, _, _ = road((bend_start, None), (radius * 2., radius), (100., None))
    v0 = (v0_kph or lead_kph) * KPH
    vl_end = lead_kph * KPH

    def lead(time, s):
      t_stop = (v0 - vl_end) / brake if brake > 0. else 0.
      tb = min(time, t_stop)
      sl = 25. + v0 * tb - 0.5 * brake * tb ** 2 + vl_end * max(time - t_stop, 0.)
      vl = v0 - brake * tb
      if sl > bend_start - leave_before:
        return None
      return sl - s, vl
    loop = ModelLoop(v0_kph or lead_kph, set_kph, k, lead=lead, coarse=coarse)
    first, t_in, peak = None, None, 0.
    while loop.car.s < bend_start + radius * 2. and loop.car.time < 200.:
      loop.step()
      if loop.scc.slow_down and first is None:
        first = loop.car.time
      if loop.car.s >= bend_start:
        t_in = loop.car.time if t_in is None else t_in
        peak = max(peak, loop.car.v ** 2 / radius)
    return peak, (t_in - first) if first is not None and first <= t_in else None

  def test_a_slow_car_ahead_turning_off_before_a_turn(self):
    # under 20 km/h behind it, the set speed well over the turn's speed: once it goes, the ACC speeds up toward the set
    # speed. The bend is slowed for even under 20 km/h (with nothing close ahead), and "Slow Down" counts on where the
    # ACC is heading, so a turn taken over the steering's limit is announced early (it came 1.2-1.9 s before)
    for coarse in (False, True):
      for lead_kph, set_kph in ((12, 50), (15, 70)):
        for radius in (15., 22.):
          for leave in (25., 40.):
            peak, warned = self._lead_leaves(lead_kph, set_kph, radius, leave, coarse)
            assert peak <= lc.STEER_A_LAT + 0.05 or (warned is not None and warned >= WARN_S), \
              (coarse, lead_kph, set_kph, radius, leave, peak, warned)

  def test_a_braking_car_ahead_turning_off_before_a_turn(self):
    # the car ahead brakes the car (harder than this ACC would for SCC-L), then turns off: its braking is never counted
    # on as the ACC's own
    for v0, set_kph in ((50, 70), (40, 60)):
      for radius in (15., 22.):
        for brake in (1.0, 1.5):
          peak, warned = self._lead_leaves(15, set_kph, radius, 30., False, brake=brake, v0_kph=v0)
          assert peak <= lc.STEER_A_LAT + 0.05 or (warned is not None and warned >= WARN_S), \
            (v0, set_kph, radius, brake, peak, warned)

  def test_pulling_away_into_a_roundabout(self):
    # from the give-way line (5 km/h, speeding up) with the set speed at 50, the roundabout 15 m on. With Fast Steps (the
    # owner's setting) the bend is slowed for under 20 km/h in time: the ACC only goes to about its lowest speed there,
    # under the steering's limit, without a word. With 1 km/h presses it cannot come down in time: "Slow Down" comes
    # before the car is over the limit, with time to brake
    for coarse in (True, False):
      k, bends, total = road((15., None), (36., 15.), (100., None))
      # the model plans the pull-away: speeding up toward the set speed as the ACC does
      loop = ModelLoop(5, 50, k, coarse=coarse, plan_v=lambda car, t: min(50 * KPH, car.v + lc.ACC_ACCEL_MAX * t))
      loop.car.a = 0.5
      first_alert, first_over, alerts = None, None, 0
      while loop.car.s < total and loop.car.time < 100.:
        loop.step()
        if loop.scc.slow_down:
          alerts += 1
          first_alert = loop.car.time if first_alert is None else first_alert
        if first_over is None and loop.car.v ** 2 * k(loop.car.s) > lc.STEER_A_LAT + 0.05:
          first_over = loop.car.time
      if coarse:
        # the ACC settles ~1.5 km/h over its lowest set speed of 20 (2.42 m/s^2 in this R 15 m): at the steering's limit
        assert first_over is None, first_over
      else:
        assert first_over is None or (first_alert is not None and first_over - first_alert >= WARN_S), (first_over, first_alert)

  def test_speeding_up_toward_a_bend_it_then_takes_is_not_warned(self):
    # set speed raised (or the car ahead gone): speeding up from 40 toward 90 with an R 60-100 m bend 100-150 m on. The
    # presses bring the set speed down while the car still speeds up, then the ACC brakes from where it peaked: such a
    # bend is taken under the steering's tested range, and the driver hears nothing (the peak used to count as the
    # lowest speed the car could have anywhere ahead, and the car's acceleration as the ACC's braking: alerts for
    # bends then taken at 2.15 m/s^2)
    for d, radius in ((100., 60.), (150., 60.), (150., 100.)):
      k, bends, total = road((d, None), (radius * 1.2, radius), (300., None))
      loop = ModelLoop(40, 90, k, coarse=True, plan_v=lambda car, t: min(90 * KPH, car.v + 0.8 * t))
      loop.car.a = 0.6
      alerts, peak = 0, 0.
      while loop.car.s < total and loop.car.time < 100.:
        loop.step()
        alerts += bool(loop.scc.slow_down)
        peak = max(peak, loop.car.v ** 2 * k(loop.car.s))
      assert peak <= lc.STEER_A_LAT + 0.05, (d, radius, peak)
      assert alerts == 0, (d, radius, alerts, peak)

  def test_a_tight_roundabout_the_model_plans_to_crawl_through_is_announced(self):
    # R 12-13 m, the model planning 12 km/h through it, the car at 21 with the set speed at the ACC's lowest (20): it
    # cannot go slower than ~21 there (2.6-2.8 m/s^2). The curvature is read off a crawling plan in full (V_KAPPA_MIN)
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import TRUST_FRAMES
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import T
    v_ego, vp = 21 * KPH, 12 * KPH
    for radius in (12., 13.):
      def plan(s0, radius=radius):
        v = [v_ego + (vp - v_ego) * min(t, 1.) for t in T]
        x = [0.]
        for i in range(1, len(T)):
          x.append(x[-1] + 0.5 * (v[i] + v[i - 1]) * (T[i] - T[i - 1]))
        rate = [(1. / radius if 15. <= s0 + xi <= 60. else 0.) * vi for xi, vi in zip(x, v, strict=True)]
        return {"t": list(T), "x": x, "v": v, "rate_z": rate}
      c = lc.SmartCruiseControlLong()
      for _ in range(TRUST_FRAMES + 1):
        c.update(LongInputs(model_ok=True, v_ego=v_ego, **plan(-100.)))
      warned = 0
      for _ in range(20):
        c.update(LongInputs(long_enabled=True, model_ok=True, v_ego=v_ego, cluster=20 * KPH, ceiling=50 * KPH, personality=2,
                            **plan(0.)))
        warned += bool(c.slow_down)
      assert warned > 0, radius

  def test_only_near_bends_are_slowed_for_on_the_steering_alone(self):
    # a small drop over STEER_START_A_LAT starts a slowdown within STEER_START_T of plan, not further out, where the
    # curvature gain makes a bend read right look tighter (short phantom slowdowns on the owner's drives)
    inp = LongInputs(v_ego=60 * KPH, cluster=60 * KPH, ceiling=60 * KPH)
    kappa = 2.6 / (60 * KPH) ** 2  # over STEER_START_A_LAT at 60, its speed under 2 km/h lower
    target = (60 - 1.5) * KPH
    assert lc.STEER_START_T == 4.
    near = lc.binding([(60., target, True, False, kappa, 3.)], inp, 1.0, min_drop=5 * KPH, steer=True)
    far = lc.binding([(90., target, False, False, kappa, 5.)], inp, 1.0, min_drop=5 * KPH, steer=True)
    assert near is not None and near.steer
    assert far is None

