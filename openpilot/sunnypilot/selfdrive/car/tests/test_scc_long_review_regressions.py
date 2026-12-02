"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Regressions for what the adversarial safety review and the bug hunt of SCC-L found (closed loop: SCC-L, the real
ICBM, the stock-ACC plant), each in the scenario that showed it:
  - a + tap in one bend waved the next, tighter bend through (10.7 m/s^2);
  - a touch of the accelerator before a bend switched the bend's slowdown off (8.2-10.4 m/s^2), and a veto held on the
    pedal ran on after it (the next bend never slowed for);
  - a gentle bend being driven hid a sharp one right after it (8.75 m/s^2);
  - a stop planned ahead at 85 km/h was lowered for by the model's own slowdown (owner rule: a chime only over 70);
  - with Fast Steps a 0.7 s curvature glitch at 130 km/h took the set speed to 60-100;
  - a stale candidate held "Slow Down" for 20 s; a stop was released on a Jetlink swap; aTarget went to -137 m/s^2.
"""
import math

from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import T, bend, Drive, frames, slowing

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
KPH = 1 / 3.6


def two_bends(s):
  if 300. <= s <= 380.:
    return 1. / 70.  # gentle
  if 480. <= s <= 530.:
    return 1. / 18.  # tight, 100 m after it
  return 0.


def stop_plan(v_ego, s, b, stop_at, v_first=None):
  """A plan braking at b to stop at stop_at on the road; v_first: the plan's own first speed (a model off the car's)."""
  v, x, xi = [], [], 0.
  for i, t in enumerate(T):
    if i:
      xi += 0.5 * (v[-1] + min(v_ego, math.sqrt(max(0., 2. * b * (stop_at - s - xi))))) * (t - T[i - 1])
    v.append(min(v_ego, math.sqrt(max(0., 2. * b * (stop_at - s - xi)))))
    x.append(xi)
  if v_first is not None:
    v = [vi * v_first / max(v[0], 0.1) for vi in v]
  return {"t": T, "x": x, "v": v, "rate_z": [0.] * len(T)}


class TestSccLongReviewRegressions(OpenpilotTestCase):
  def test_a_plus_tap_covers_only_its_own_bend(self):
    loop = Loop(70, 70, two_bends)
    loop.drive(until_s=290.)
    loop.step(buttons=[ButtonEvent(type=ButtonType.accelCruise, pressed=True)])
    loop.car.set_kph = (loop.car.set_kph // 10 + 1) * 10  # the car's rocker step
    loop.step(buttons=[ButtonEvent(type=ButtonType.accelCruise, pressed=False)])
    loop.ceiling = loop.car.set_kph  # openpilot adopts the car's step (car sync)
    peak = 0.
    while loop.car.s < 530.:
      loop.step()
      if loop.car.s >= 480.:
        peak = max(peak, loop.car.v ** 2 * two_bends(loop.car.s))
    assert peak < lc.a_lat_limit(25 * KPH) + 0.8, peak  # was 10.7

  def test_a_touch_of_the_accelerator_never_switches_a_bend_off(self):
    road = bend(450., 80., 60.)
    base = Loop(80, 80, road).drive(until_s=530.).peak_lat
    for at, secs in ((300., 1.0), (350., 0.5)):
      loop = Loop(80, 80, road)
      loop.drive(until_s=at)
      for _ in range(int(secs / 0.01)):
        loop.step(override=True)
      alerted = False
      while loop.car.s < 530.:
        loop.step()
        alerted |= loop.scc.slow_down and loop.car.s < 450.
      # the pedal took some of the room to slow, never the slowdown itself (was 8.2 m/s^2 against 2.9)
      assert loop.peak_lat < base + 1.5, (at, loop.peak_lat, base)
      assert alerted or loop.peak_lat < lc.a_lat_limit(50 * KPH) + 0.8

  def test_a_held_accelerator_leaves_the_next_bend_slowed(self):
    def road(s):
      return 1. / 40. if (250. <= s <= 290. or 420. <= s <= 460.) else 0.
    loop = Loop(60, 60, road)
    loop.drive(until_s=150.)
    while loop.car.s < 300.:
      loop.step(override=True)  # held through bend A
    started = None
    while loop.car.s < 460.:
      loop.step()
      if started is None and loop.scc.active and loop.car.s > 300.:
        started = loop.car.s
    assert started is not None and started < 380., started  # bend B (420 m) slowed for, well before it

  def test_a_gentle_bend_never_hides_a_sharp_one(self):
    alone = None
    for sweeper in (None, 175., 200.):
      def road(s, sweeper=sweeper):
        if 400. <= s <= 460.:
          return 1. / 45.
        if sweeper and 150. <= s < 400.:
          return 1. / sweeper
        return 0.
      loop = Loop(72, 72, road).drive(until_s=460.)
      alone = loop.peak_lat if alone is None else alone
      # slowed for just as without the sweeper (was 8.75 m/s^2 with the R 175 m one). From 72 km/h this ACC (0.8 m/s^2)
      # cannot reach the R 45 m bend's speed in the plan's 10 s: "Slow Down" comes 5 s and more ahead. With the
      # far-bend correction (2026-12-01) the sweeper is already slowed for, and the hairpin is reached in time: no alert
      # is needed then, as long as the bend is taken within the profile's limit
      assert loop.peak_lat <= alone + 0.1 and loop.peak_lat < 3.6, (sweeper, loop.peak_lat)
      warned = loop.alert_at is not None and 400. - loop.alert_at >= 5. * 72 / 3.6
      assert warned or loop.peak_lat <= lc.A_LAT_V[0], (sweeper, loop.alert_at, loop.peak_lat)
      if sweeper is None:
        assert warned, loop.alert_at

  def test_a_stop_ahead_at_speed_only_chimes(self):
    for b in (1.2, 1.8):
      for v_first in (None, 15.):  # the plan's first speed on the car's, and far off it
        class StopLoop(Loop):
          def plan(self, b=b, v_first=v_first):
            return stop_plan(self.car.v, self.car.s, b, 600., v_first)
        loop = StopLoop(85, 85)
        chimed = False
        while loop.car.s < 570.:
          loop.step()
          chimed |= loop.scc.stop_ahead
        assert min(st for _, _, st in loop.trace) == 85, (b, v_first)  # never lowered
        assert chimed, (b, v_first)

  def test_in_town_a_stop_at_speed_goes_to_20(self):
    # owner choice 2026-12-02: in town (the car's map) a stop lowers to 20 km/h at any speed, a 75 km/h boulevard too;
    # the same stop out of town only chimes (test_a_stop_ahead_at_speed_only_chimes)
    # (the ACC's 0.8 m/s^2 cannot stop from 75 in the model's ~150 m: the set speed follows the car down toward 20, the
    # chime has the driver brake)
    for street_type, lowered in ((1, True), (2, False)):
      class TownLoop(Loop):
        def plan(self):
          return stop_plan(self.car.v, self.car.s, 1.5, 600., None)

        def extra_inputs(self, street_type=street_type):
          return {"street_type": street_type}
      loop = TownLoop(75, 75)
      chimed, targets = False, []
      while loop.car.s < 560.:
        loop.step()
        chimed |= loop.scc.stop_ahead
        if loop.scc.stop.active and loop.scc.stop.candidate is not None:
          targets.append(loop.scc.stop.candidate.target)
      lowest = min(st for _, _, st in loop.trace)
      assert chimed, street_type
      if lowered:
        assert targets and abs(min(targets) - 20 * KPH) < 1e-6 and lowest <= 50, (lowest, targets[:3])
      else:
        assert not targets and lowest == 75, lowest

  def test_a_short_curvature_glitch_at_speed_never_gets_fast_steps(self):
    for radius in (150., 300.):
      class GlitchLoop(Loop):
        def plan(self, radius=radius):
          p = super().plan()
          if 20. <= self.car.time < 20.7:
            p["rate_z"] = [v / radius if x < 120. else 0. for v, x in zip(p["v"], p["x"], strict=True)]
          return p
      loop = GlitchLoop(130, 130, coarse=True).drive(40.)
      assert loop.car.coarse_presses == 0, radius
      assert min(st for _, _, st in loop.trace) >= 120, radius  # was 60-100

  def test_a_flat_plan_clears_slow_down(self):
    v = 80 * KPH
    d = Drive(80)
    for _ in range(frames(2.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 30 * KPH, 3.))
    d.run(frames(2.), v_at=lambda t: v)
    assert not d.c.slow_down and d.c.required_decel < 5.  # was held for 20 s, at 83.9 m/s^2

  def test_a_stop_is_held_through_a_model_swap(self):
    class StopLoop(Loop):
      def plan(self):
        return stop_plan(self.car.v, self.car.s, 1.5, 700.)
    lows = {}
    for swap in (False, True):
      loop = StopLoop(50, 50)
      orig = loop.scc.update
      def update(inp, loop=loop, swap=swap, orig=orig):
        if swap and loop.car.s > 630.:
          inp.big = True
        orig(inp)
      loop.scc.update = update
      while loop.car.s < 690.:
        loop.step()
      lows[swap] = min(st for _, _, st in loop.trace)
    assert lows[True] <= lows[False] + 10, lows  # was 46 against 28

  def test_published_decel_stays_in_range(self):
    loop = Loop(100, 100, bend(300., 80., 60.))
    worst = 0.
    while loop.car.s < 380.:
      loop.step()
      worst = min(worst, loop.scc.output_a_target)
      assert loop.scc.required_decel <= lc.REQUIRED_DECEL_MAX
    assert worst >= lc.A_TARGET_MIN, worst  # was -136.8
