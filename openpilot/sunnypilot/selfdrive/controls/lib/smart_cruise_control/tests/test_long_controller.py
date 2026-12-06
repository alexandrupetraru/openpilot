"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

SCC-L's demand on synthetic model plans (long_controller.py). The car drives through a fixed road at a set speed here
(no ACC in the loop: that is test_icbm_scc_long_scenarios.py); what is pinned is what SCC-L asks for and when.
"""
import math

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import TRUST_FRAMES
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import (
  KPH, LongInputs, LongReason, LongState, SmartCruiseControlLong, frames)

T = [10. * (i / 32) ** 2 for i in range(33)]  # ModelConstants.T_IDXS
LaneChangeState = log.LaneChangeState


def road_plan(v_ego, s, curvature=lambda s: 0., v_at=None):
  """A plan from position s on a road: speed v_at(t) (default: holds v_ego), yaw rate from the road's curvature."""
  v_at = v_at or (lambda t: v_ego)
  v = [max(v_at(t), 0.) for t in T]
  x = [0.]
  for i in range(1, len(T)):
    x.append(x[-1] + 0.5 * (v[i] + v[i - 1]) * (T[i] - T[i - 1]))
  rate = [curvature(s + xi) * vi for xi, vi in zip(x, v, strict=True)]
  return {"t": T, "x": x, "v": v, "rate_z": rate}


def bend(start, length, radius):
  return lambda s: 1. / radius if start <= s <= start + length else 0.


class Drive:
  """The car at a held speed through a road; SCC-L runs at 20 Hz."""

  def __init__(self, v_kph, ceiling_kph=None, trusted=True, **kw):
    self.c = SmartCruiseControlLong()
    self.v = v_kph * KPH
    self.ceiling = (ceiling_kph or v_kph) * KPH
    self.s = 0.
    self.kw = kw
    self.outputs = []
    if trusted:
      for _ in range(TRUST_FRAMES + 1):
        self.c.update(self.inputs(road_plan(self.v, 0.), long_enabled=False))

  def inputs(self, plan, **over):
    kw = dict(long_enabled=True, v_ego=self.v, cluster=self.ceiling, ceiling=self.ceiling, model_ok=True, **plan)
    kw.update(self.kw)
    kw.update(over)
    return LongInputs(**kw)

  def run(self, n, curvature=lambda s: 0., v_at=None, drive=True, **over):
    for _ in range(n):
      self.c.update(self.inputs(road_plan(self.v, self.s, curvature, v_at), **over))
      self.outputs.append(self.c.output_v_target if self.c.active else None)
      if drive:
        self.s += self.v * DT_MDL
    return self.c

  @property
  def lowest_kph(self):
    vals = [o for o in self.outputs if o is not None]
    return min(vals) / KPH if vals else None


def slowing(v_ego, from_t, to_v, decel):
  """A plan that holds v_ego until from_t, then slows at decel to to_v."""
  return lambda t: v_ego if t <= from_t else max(to_v, v_ego - decel * (t - from_t))


class TestSccLong(OpenpilotTestCase):
  def test_idle_when_disengaged(self):
    d = Drive(50)
    d.run(100, long_enabled=False)
    assert d.c.state == LongState.disabled and not d.c.active and d.c.output_v_target == V_CRUISE_UNSET

  def test_steady_straight_never_lowers(self):
    for v in (50, 90, 130):
      d = Drive(v)
      d.run(frames(120.))
      assert d.lowest_kph is None, v

  def test_cruise_drift_never_lowers(self):
    # the model planning a few km/h under the current speed (its cruise preference) is not a slowdown
    for v in (50, 80):
      d = Drive(v)
      d.run(frames(60.), v_at=lambda t, v=v: v * KPH - 0.3 * t)
      assert d.lowest_kph is None, v

  def test_model_speed_bias_is_anchored(self):
    for bias in (-2., 2.):
      d = Drive(60)
      d.run(frames(30.), v_at=lambda t, b=bias: 60 * KPH + b)
      assert d.lowest_kph is None, bias

  def test_brief_dip_is_ignored_a_lasting_one_followed(self):
    v = 60 * KPH
    dip = slowing(v, 1., 40 * KPH, 1.2)
    d = Drive(60)
    d.run(frames(0.3), v_at=dip)
    d.run(frames(5.))
    assert d.lowest_kph is None
    # the same slowdown held: the plan's point stays where it is on the road as the car drives toward it
    d = Drive(60)
    for _ in range(frames(1.5)):
      d.run(1, v_at=slowing(v, max(0., 1. - (d.s / v)), 40 * KPH, 1.2))
    assert d.lowest_kph is not None and d.lowest_kph < 60 and d.c.reason == LongReason.model

  def test_a_dip_that_jumps_or_stays_ahead_never_starts(self):
    v = 60 * KPH
    d = Drive(60)
    for i in range(frames(5.)):
      d.run(1, v_at=slowing(v, 1. if i % 2 else 3., 40 * KPH, 1.2))  # jumps 2 s back and forth
    assert d.lowest_kph is None
    d = Drive(60)
    d.run(frames(5.), v_at=slowing(v, 2., 40 * KPH, 1.2))  # always 2 s ahead however far the car drives
    assert d.lowest_kph is None

  def test_city_bend_target_is_the_lateral_limit(self):
    d = Drive(50)
    d.run(frames(20.), curvature=bend(150., 80., 44.))
    v_bend = math.sqrt(lc.a_lat_limit(10.) / (1. / 44.))
    # held faster than the bend (the car here never slows), the set speed sits the ACC's coast band under its speed
    assert d.lowest_kph is not None and abs(d.lowest_kph - math.floor(v_bend / KPH - lc.ACC_GAP_BASE_KPH)) <= 1
    assert d.c.reason in (LongReason.curve, LongReason.none)

  def test_bend_held_while_driven_then_released(self):
    d = Drive(40, ceiling_kph=50)
    held = []
    for _ in range(frames(30.)):
      d.run(1, curvature=bend(100., 60., 30.))
      if 100. <= d.s <= 160.:
        held.append(d.c.active)
    assert held and all(held)      # never released inside the bend
    assert not d.c.active          # released after it

  def test_lead_floor_keeps_up_with_traffic(self):
    v = 60 * KPH
    plan = slowing(v, 0.5, 40 * KPH, 1.5)
    with_lead, without = Drive(60, ceiling_kph=70), Drive(60, ceiling_kph=70)
    for _ in range(frames(3.)):
      with_lead.run(1, v_at=plan, drive=False, lead=True, lead_d=30., lead_v=40 * KPH)
      without.run(1, v_at=slowing(v, max(0., 0.5 - without.s / v), 40 * KPH, 1.5))
    assert with_lead.lowest_kph is None or with_lead.lowest_kph >= 40 + lc.LEAD_MARGIN_KPH - 1
    assert without.lowest_kph is not None and without.lowest_kph < 47

  def test_an_output_held_at_the_set_speed_never_flickers(self):
    # logged 2026-11-27 (a 30 km/h set speed, a car ahead at ~23 km/h): a model slowdown held at the lead floor, which
    # sat right at the set speed, flipped between 29 and nothing every frame. Each flip was a new event, which drops
    # the driver's + veto, and a 1 km/h press back and forth
    v = 36 * KPH
    personalities = {log.LongitudinalPersonality.standard: lc.LEAD_MARGIN_KPH,
                     log.LongitudinalPersonality.relaxed: lc.PROFILES[log.LongitudinalPersonality.relaxed].lead_margin_kph}
    for personality, lead_margin in personalities.items():
      d = Drive(36, ceiling_kph=30, personality=personality)
      for _ in range(frames(2.)):  # a slowdown at a place on the road, driven toward
        d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 20 * KPH, 3.))
      assert d.c.active
      first_id, flips, was = d.c.event_id, 0, True
      for i in range(frames(10.)):
        lead_v = (30. - lead_margin + 0.4 * math.sin(i * 1.7)) * KPH  # the lead floor hovering at the set speed
        d.run(1, v_at=slowing(v, 0., 20 * KPH, 1.5), drive=False, lead=True, lead_d=27., lead_v=lead_v)
        flips += d.c.active != was
        was = d.c.active
      assert flips <= 1 and d.c.event_id <= first_id + 1, (personality, flips, d.c.event_id - first_id)
    # and an event starts only 2 km/h under the set speed: 1 km/h under it is not worth a press
    d = Drive(36, ceiling_kph=30)
    for _ in range(frames(3.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 20 * KPH, 1.5), lead=True, lead_d=27.,
            lead_v=(29.2 - lc.LEAD_MARGIN_KPH) * KPH)
    assert d.lowest_kph is None

  def test_blinker_blocks_a_new_slowdown_not_a_running_one(self):
    v = 80 * KPH
    d = Drive(80)
    for _ in range(frames(2.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 55 * KPH, 1.2), left_blinker=True)
    assert d.lowest_kph is None and d.c.suppressed
    d = Drive(80)
    for _ in range(frames(1.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 55 * KPH, 1.2))
    assert d.c.active
    for _ in range(frames(1.)):  # the same slowdown, now with the blinker on
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 55 * KPH, 1.2), left_blinker=True)
    assert d.c.active

  def test_untrusted_model_freezes_the_model_term_curve_still_works(self):
    v = 60 * KPH
    d = Drive(60)
    for _ in range(frames(1.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 40 * KPH, 1.2))
    frozen = d.c.output_v_target
    assert d.c.active
    d.run(frames(1.), v_at=lambda t: v + 5., big=True)  # a Jetlink swap: history reset
    assert d.c.active and d.c.output_v_target == frozen and not d.c.trusted
    # a model never trusted still slows for a bend
    d = Drive(50, trusted=False)
    d.run(frames(15.), curvature=bend(150., 80., 44.))
    assert d.lowest_kph is not None

  def test_a_model_swap_that_leaves_big_as_it_was_freezes_it_too(self):
    # a Jetlink swap whose first frame fails and falls back within that frame: modelV2.big unchanged, the small model's
    # history reset. modeld counts it (modelDataV2SP.modelSwaps); the model is distrusted as after any other switch
    v = 60 * KPH
    d = Drive(60)
    for _ in range(frames(1.)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 40 * KPH, 1.2))
    frozen = d.c.output_v_target
    assert d.c.active and d.c.trusted
    d.run(1, v_at=lambda t: v + 5., model_swaps=1)
    assert not d.c.trusted
    d.run(TRUST_FRAMES - 2, v_at=lambda t: v + 5., model_swaps=1)
    assert d.c.active and d.c.output_v_target == frozen and not d.c.trusted
    d.run(2, v_at=lambda t: v + 5., model_swaps=1)
    assert d.c.trusted  # the same model since: trusted again after TRUST_FRAMES

  def test_accelerator_never_switches_the_bend_safety_net_off(self):
    # review finding: a touch of the accelerator dropped a bend's slowdown until its point had passed (an R 60 m bend
    # then entered at 80 km/h). Nothing is pressed while on the pedal; the bend is looked at afresh once it is let go
    d = Drive(60)
    road = bend(200., 40., 40.)
    d.run(frames(4.), curvature=road)
    assert d.c.active
    d.run(frames(0.5), curvature=road, long_override=True)
    assert not d.c.active and d.c.state == LongState.overriding
    d.run(frames(0.6), curvature=road)
    assert d.c.active and d.c.reason == LongReason.curve and d.s < 200.

  def test_accelerator_drops_the_models_own_slowdown_until_its_point_has_passed(self):
    v = 60 * KPH
    d = Drive(60)
    point = 40.  # where the plan's slowdown begins on the road
    plan = lambda: slowing(v, max(0., (point - d.s) / v), 40 * KPH, 1.2)  # noqa: E731
    for _ in range(frames(1.5)):
      d.run(1, v_at=plan())
    assert d.c.active and d.c.reason == LongReason.model
    d.run(frames(0.5), v_at=plan(), long_override=True)
    while d.s < point:
      d.run(1, v_at=plan())
      assert not (d.c.active and d.c.reason == LongReason.model)

  def test_the_veto_counts_down_while_the_pedal_is_held(self):
    # review finding: held through bend A, the veto ran on after release and bend B was never slowed for
    v = 60 * KPH
    d = Drive(60)
    for _ in range(frames(1.5)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 40 * KPH, 1.2))
    veto0 = None
    for _ in range(frames(6.)):
      d.run(1, v_at=lambda t: v, long_override=True)
      veto0 = d.c.veto_remaining if veto0 is None else veto0
    assert d.c.veto_remaining <= max(0., veto0 - 0.9 * v * 6.), (veto0, d.c.veto_remaining)

  def test_never_under_the_acc_floor(self):
    d = Drive(40)
    d.run(frames(20.), curvature=bend(120., 30., 10.))  # a hairpin's speed is under 20 km/h
    assert d.lowest_kph is not None and d.lowest_kph >= 20 - 1e-6

  def test_stop_lowers_under_70_and_only_chimes_over(self):
    for v_kph, lowers in ((50, True), (100, False)):
      v = v_kph * KPH
      d = Drive(v_kph)
      chimed = False
      for _ in range(frames(3.)):
        d.run(1, v_at=slowing(v, max(0., 4. - d.s / v), 0., 2. if v_kph < 70 else 3.5))
        chimed |= d.c.stop_ahead
      assert chimed, v_kph
      assert (d.lowest_kph is not None) == lowers, v_kph
      if lowers:
        assert d.lowest_kph >= lc.STOP_TARGET_KPH - lc.ACC_GAP_BASE_KPH - 1
    # a car close ahead is what the model stops for: the radar follows it, no chime
    d = Drive(50)
    d.run(frames(3.), v_at=slowing(50 * KPH, 2., 0., 2.), drive=False, lead=True, lead_d=25., lead_v=0.)
    assert not d.c.stop_ahead and d.lowest_kph is None

  def test_unreadable_plans(self):
    d = Drive(50)
    for plan in ({"t": [], "x": [], "v": [], "rate_z": []},
                 {"t": T, "x": [math.nan] * 33, "v": [14.] * 33, "rate_z": [0.] * 33}):
      d.c.update(d.inputs(plan))
      assert not d.c.active

  def test_model_only_slowdown_never_holds_the_car_down(self):
    v = 60 * KPH
    d = Drive(60)
    for _ in range(frames(1.5)):
      d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 45 * KPH, 1.2))
    assert d.c.active
    d.v = 46 * KPH
    d.run(frames(lc.MODEL_HOLD_MAX_S + lc.RELEASE_S + 1.), v_at=lambda t: 46 * KPH)  # flat: content here
    assert not d.c.active

  def test_each_slowdown_is_a_new_event(self):
    d = Drive(50)
    d.run(frames(15.), curvature=bend(120., 40., 40.))
    first = d.c.event_id
    d.run(frames(10.))
    d.run(frames(15.), curvature=bend(d.s + 120., 40., 40.))
    assert d.c.event_id == first + 1

  def test_lane_change_states(self):
    d = Drive(40)
    d.run(1, lane_change_state=LaneChangeState.laneChangeStarting)
    assert d.c.suppressed


PERSONALITIES = (log.LongitudinalPersonality.relaxed, log.LongitudinalPersonality.standard, log.LongitudinalPersonality.aggressive)
MODELS = (False, True)  # the built-in model, Jetlink's big model


class TestSccLongProfiles(OpenpilotTestCase):
  """Driving Personality picks how SCC-L slows and picks up; the guards against phantoms are the same in each."""

  def test_profiles_table(self):
    rel, std, agg = (lc.profile_for(p) for p in PERSONALITIES)
    assert std is lc.STANDARD and std.a_lat_v == tuple(lc.A_LAT_V) and std.a_start == lc.A_START
    # each profile on its own side of Standard in every value (the search keeps them there), and apart where it shows
    assert rel.a_lat_v[0] < std.a_lat_v[0] < agg.a_lat_v[0] and rel.a_lat_v[1] <= std.a_lat_v[1] < agg.a_lat_v[1]
    assert rel.a_start < std.a_start < agg.a_start
    # a bend's slowdown starts later than the model's, still in the profiles' order, under the ACC's 0.8 m/s^2 cap
    assert std.curve_a_start == lc.CURVE_A_START and rel.curve_a_start <= std.curve_a_start <= agg.curve_a_start
    assert all(p.a_start < p.curve_a_start <= lc.ACC_DECEL_CAP - 0.15 for p in (rel, std, agg))
    assert all(lc.curve_profile(p).a_start == p.curve_a_start for p in (rel, std, agg))
    assert rel.min_drop_kph <= std.min_drop_kph <= agg.min_drop_kph
    assert rel.release_s >= std.release_s >= agg.release_s
    assert rel.restore_delay_s > std.restore_delay_s > agg.restore_delay_s
    assert rel.lead_margin_kph < std.lead_margin_kph < agg.lead_margin_kph
    assert rel.stop_target_kph < std.stop_target_kph < agg.stop_target_kph
    assert all(p.stop_target_kph >= 20 for p in (rel, std, agg))
    assert agg.a_lat_v[0] <= 3.0 and agg.a_lat_v[1] <= 2.2  # Aggressive corners like a brisk driver, not a racer
    for bad in (3, -1, 255, None):
      assert lc.profile_for(bad) is std

  def test_standard_is_scc_long_without_a_profile(self):
    # Standard is exactly SCC-L with no profile chosen: the module's own values, and frame-for-frame the same as an
    # input without a personality or with one it does not know
    std = lc.STANDARD
    assert std is lc.PROFILES[log.LongitudinalPersonality.standard]
    assert std.a_lat_v == tuple(lc.A_LAT_V) and std.a_start == lc.A_START and std.min_drop_kph == lc.MIN_DROP_KPH
    assert std.lead_margin_kph == lc.LEAD_MARGIN_KPH and std.stop_target_kph == lc.STOP_TARGET_KPH and std.release_s == lc.RELEASE_S
    from openpilot.common.realtime import DT_CTRL
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import RESTORE_DELAY_FRAMES
    assert int(std.restore_delay_s / DT_CTRL) == RESTORE_DELAY_FRAMES  # ICBM's wait, as without SCC-L
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_scc_long_fuzz import Drive as FuzzDrive
    import random
    for seed in range(12):
      runs = []
      for personality in ("absent", log.LongitudinalPersonality.standard, 7, -1):
        rng = random.Random(seed)
        c = lc.SmartCruiseControlLong()
        d = FuzzDrive(rng)
        trace = []
        for _ in range(800):
          inp = d.inputs()
          if personality == "absent":
            inp = lc.LongInputs(**{k: v for k, v in inp.__dict__.items() if k != "personality"})
          else:
            inp.personality = personality
          c.update(inp)
          trace.append((c.active, c.output_v_target, c.reason, c.slow_down, c.stop_ahead, c.event_id))
        runs.append(trace)
      assert runs[0] == runs[1] == runs[2] == runs[3], seed

  def test_relaxed_slows_earlier_and_lower_aggressive_later_and_less(self):
    for big in MODELS:
      lows, starts = [], []
      for p in PERSONALITIES:
        d = Drive(50, big=big, personality=p)
        start = None
        for _ in range(frames(20.)):
          d.run(1, curvature=bend(150., 80., 44.))
          if start is None and d.c.active:
            start = d.s
        lows.append(d.lowest_kph)
        starts.append(start)
      # a town bend: every profile is held to the steering's limit (A_LAT_PLAN_MAX), so they take it alike; they still
      # differ in how early they start
      assert lows[0] <= lows[1] <= lows[2], (big, lows)
      assert starts[0] <= starts[1] <= starts[2], (big, starts)
      for low, p in zip(lows, PERSONALITIES, strict=True):
        v = math.sqrt(lc.a_lat_limit(10., lc.profile_for(p)) * 44.)
        assert abs(low - math.floor(v / KPH - lc.ACC_GAP_BASE_KPH)) <= 1, (big, p, low)
      # an open bend at speed, where each profile's own limit is under the steering's: Relaxed lowest, Aggressive least
      lows = []
      for p in PERSONALITIES:
        d = Drive(100, big=big, personality=p)
        d.run(frames(25.), curvature=bend(400., 150., 250.))
        lows.append(d.lowest_kph)
      assert lows[0] < lows[1] < lows[2], (big, lows)

  def test_phantom_guards_in_every_profile_and_model(self):
    v = 60 * KPH
    cases = {
      "drift": lambda d: (lambda t: v - 0.3 * t),
      "bias": lambda d: (lambda t: v + 2.),
      "stays_ahead": lambda d: slowing(v, 2., 40 * KPH, 1.2),
    }
    for big in MODELS:
      for p in PERSONALITIES:
        for name, make in cases.items():
          d = Drive(60, big=big, personality=p)
          d.run(frames(20.), v_at=make(d))
          assert d.lowest_kph is None, (big, p, name)
        d = Drive(60, big=big, personality=p)
        for i in range(frames(5.)):
          d.run(1, v_at=slowing(v, 1. if i % 2 else 3., 40 * KPH, 1.2))  # jumping
        assert d.lowest_kph is None, (big, p, "jumping")
        d = Drive(60, big=big, personality=p)
        d.run(frames(0.3), v_at=slowing(v, 1., 40 * KPH, 1.2))  # brief
        d.run(frames(5.))
        assert d.lowest_kph is None, (big, p, "brief")

  def test_a_real_slowdown_in_every_profile_and_model(self):
    v = 60 * KPH
    for big in MODELS:
      for p in PERSONALITIES:
        d = Drive(60, big=big, personality=p)
        for _ in range(frames(1.5)):
          d.run(1, v_at=slowing(v, max(0., 1. - d.s / v), 40 * KPH, 1.2))
        assert d.lowest_kph is not None and d.c.reason == LongReason.model, (big, p)

  def test_lead_margin_per_profile(self):
    v = 60 * KPH
    for big in MODELS:
      for p in PERSONALITIES:
        d = Drive(60, ceiling_kph=70, big=big, personality=p)
        d.run(frames(3.), v_at=slowing(v, 0.5, 40 * KPH, 1.5), drive=False, lead=True, lead_d=30., lead_v=40 * KPH)
        margin = lc.profile_for(p).lead_margin_kph
        assert d.lowest_kph is None or d.lowest_kph >= 40 + margin - 1, (big, p, d.lowest_kph)

  def test_stop_target_per_profile(self):
    v = 50 * KPH
    for big in MODELS:
      lowest = {}
      for p in PERSONALITIES:
        d = Drive(50, big=big, personality=p)
        for _ in range(frames(5.)):  # at a held speed: the set speed follows the car's own braking down in the car
          d.run(1, v_at=slowing(v, max(0., 4. - d.s / v), 0., 2.))
        assert d.c.stop_ahead
        expected = max(20., lc.profile_for(p).stop_target_kph - lc.ACC_GAP_BASE_KPH)  # held faster than the target
        if expected <= 20.:
          # a target at the ACC's own floor (Relaxed's 20): with the car's speed held at 50 in this drive, the set speed
          # stays where the braking it asks for still comes from (22); on the road the car slows and it follows to 20
          assert 20. <= d.lowest_kph <= 23., (big, p, d.lowest_kph)
        else:
          assert abs(d.lowest_kph - expected) <= 1, (big, p, d.lowest_kph)
        lowest[p] = d.lowest_kph
      rel, std, agg = (lowest[p] for p in PERSONALITIES)
      assert rel < std < agg, lowest

  def test_a_stop_at_speed_never_lowers_in_any_profile_or_model(self):
    # owner choice: over 70 km/h a planned stop only chimes; the model term must not lower for it either
    for big in MODELS:
      for p in PERSONALITIES:
        v = 85 * KPH
        d = Drive(85, big=big, personality=p)
        chimed = False
        for _ in range(frames(4.)):
          d.run(1, v_at=slowing(v, max(0., 2. - d.s / v), 0., 3.5))
          chimed |= d.c.stop_ahead
        assert chimed and d.lowest_kph is None, (big, p, d.lowest_kph)

  def test_relaxed_holds_longer_after_a_bend(self):
    held = {}
    for p in PERSONALITIES:
      d = Drive(40, ceiling_kph=50, personality=p)
      d.run(frames(30.), curvature=bend(100., 60., 30.))
      held[p] = sum(o is not None for o in d.outputs)
    assert held[PERSONALITIES[0]] >= held[PERSONALITIES[1]] >= held[PERSONALITIES[2]], held


class TestSccLongLandingAndProjection(OpenpilotTestCase):
  def test_the_set_speed_lands_the_car_on_the_bend_speed(self):
    # faster than the target: the set speed sits the ACC's coast band under it; at the target it is the target
    t = 40 * KPH
    assert abs(lc.landing(50 * KPH, t) - (t - lc.ACC_GAP_BASE_KPH * KPH)) < 1e-9
    assert lc.landing(t, t) == t and lc.landing(30 * KPH, t) == t

  def test_a_bend_ahead_of_an_accelerating_car_is_slowed_for(self):
    # leaving a slow section, set speed back up: at 71 km/h and accelerating, a bend for 73 km/h 120 m ahead
    for big in MODELS:
      d = Drive(71, ceiling_kph=90, big=big, a_ego=1.0, cluster=90 * KPH)
      d.run(frames(2.), curvature=bend(120., 100., 183.), drive=False)
      assert d.c.active and d.c.reason == LongReason.curve, big
      assert d.c.output_v_target / KPH <= 74, d.c.output_v_target / KPH
      # the same car not accelerating: at most the far-bend correction's early trim (the bend is 6 s out, where the
      # model reads bends ~16 % gentle; this plan is exact), never the accelerating car's slowdown
      d = Drive(71, ceiling_kph=90, big=big, a_ego=0., cluster=71 * KPH)
      d.run(frames(2.), curvature=bend(120., 100., 183.), drive=False)
      assert not d.c.active or d.c.output_v_target / KPH >= 63, (big, d.c.output_v_target / KPH)

  def test_a_bend_tighter_than_the_acc_can_slow_for_is_announced(self):
    d = Drive(50)
    alerted = False
    for _ in range(frames(10.)):
      d.run(1, curvature=bend(150., 30., 12.))  # a hairpin: under 20 km/h + the coast band
      alerted |= d.c.slow_down
    assert alerted
    # a turn at a junction signalled on its side (the bend here turns left): the driver is braking for it, no alert
    d = Drive(30)
    for _ in range(frames(6.)):
      d.run(1, curvature=bend(60., 20., 10.), left_blinker=True)
      assert not d.c.slow_down
    # the blinker on the other side is not this bend: alerted
    d = Drive(30)
    alerted = False
    for _ in range(frames(6.)):
      d.run(1, curvature=bend(60., 20., 10.), right_blinker=True)
      alerted |= d.c.slow_down
    assert alerted



class TestLateBends(OpenpilotTestCase):
  """A late bend (LATE_A: the camera's, or a map bend it confirmed, already needing the ACC's hardest braking, seen
  ahead and approached) gets 10 km/h steps from the event's first frame; any other slowdown only after
  COARSE_MIN_EVENT_S."""

  def first_second(self, d, **over):
    """Runs until the curve term starts, then its first COARSE_MIN_EVENT_S: (curve_late, coarse_steps) per frame."""
    for _ in range(frames(15.)):
      d.run(1, **over)
      if d.c.active:
        break
    assert d.c.active and d.c.reason == LongReason.curve
    seen = [(d.c.curve_late, d.c.coarse_steps)]
    for _ in range(frames(lc.COARSE_MIN_EVENT_S) - 2):
      d.run(1, **over)
      seen.append((d.c.curve_late, d.c.coarse_steps))
    return seen

  def test_a_late_camera_bend_steps_at_once(self):
    for p in PERSONALITIES:
      d = Drive(80, coarse_steps=True, personality=p)
      seen = self.first_second(d, curvature=bend(190., 120., 60.))
      assert seen[0] == (True, True) and d.c.curve.started_ahead, (p, seen[:3])
      # with fast steps off nothing changes
      d = Drive(80, personality=p)
      assert not any(c for _, c in self.first_second(d, curvature=bend(190., 120., 60.))), p

  def test_a_late_bend_beginning_now_waits_the_second(self):
    # one that appears already close (a slowdown beginning now, as a camera glitch close by does) is not one seen ahead
    for p in PERSONALITIES:
      d = Drive(80, coarse_steps=True, personality=p)
      seen = self.first_second(d, curvature=bend(15., 200., 60.))
      assert seen[0][0] and not d.c.curve.started_ahead, p
      assert not any(coarse for _, coarse in seen), (p, seen)

  def test_a_bend_seen_in_time_waits_the_second(self):
    for p in PERSONALITIES:
      d = Drive(60, coarse_steps=True, personality=p)
      seen = self.first_second(d, curvature=bend(300., 120., 100.))
      assert not any(late or coarse for late, coarse in seen), (p, seen)

  def test_an_unconfirmed_map_bend_is_never_late(self):
    # out of town, a map corner 200 m ahead that already needs more than the ACC gives, the camera seeing a straight
    # road: its slowdown stays partial and gets no step before the second
    d = Drive(80, coarse_steps=True, street_type=2)
    seen = []
    for _ in range(frames(2.)):
      d.run(1, map_pts=map_corner(max(200. - d.s, 1.), 20.))
      if d.c.active and d.c.event_frames < frames(lc.COARSE_MIN_EVENT_S):
        assert d.c.map_bend
        seen.append((d.c.curve_late, d.c.coarse_steps))
    assert seen and not any(late or coarse for late, coarse in seen), seen


def map_corner(at_m, radius):
  """The maps' points for a sharp corner at_m ahead (mapd's: (distance, curvature, node, margin))."""
  return [(at_m + 5. * i, 1. / radius, (46.77 + i * 1e-5, 23.6), 5.) for i in range(6)]


class TestMapsNotInTown(OpenpilotTestCase):
  """2026-12-05, the owner on a city drive: "a lot of phantom slowdowns (map)". In town the maps' sharp bends are mostly
  junction corners on the path they guessed, driven straight through: not used there. Out of town as before; with the
  town not known, only once the car has been over MAP_UNSURE_ON_KPH."""
  URBAN, RURAL = 1, 2

  def corner(self, v_kph, street_type, at_m=300., seconds=5., **kw):
    """A straight road as far as the camera sees, a map corner (R 20 m) at_m ahead coming closer, beyond where the
    camera may rule it out: the drive (its lowest output, in km/h, None if nothing was lowered)."""
    d = Drive(v_kph, street_type=street_type, **kw)
    for _ in range(frames(seconds)):
      d.run(1, map_pts=map_corner(max(at_m - d.s, 1.), 20.))
    return d

  def test_in_town_a_map_corner_does_nothing(self):
    for v_kph in (40, 50, 70):
      for p in PERSONALITIES:
        d = self.corner(v_kph, self.URBAN, personality=p)
        assert d.c.in_town and d.c.map_off and d.c.map_used == 0, (v_kph, p)
        assert d.lowest_kph is None, (v_kph, p, d.lowest_kph)

  def test_out_of_town_the_map_still_slows(self):
    for v_kph in (50, 70):
      d = self.corner(v_kph, self.RURAL, at_m=4. * v_kph)
      assert not d.c.in_town and not d.c.map_off and d.c.map_bend
      assert d.lowest_kph is not None and d.lowest_kph <= v_kph - 4, (v_kph, d.lowest_kph)

  def test_town_unknown_only_once_fast(self):
    # nothing known (no street type, no limit): under 60 the maps are not used, over it they are
    slow = self.corner(50, 0)
    assert not slow.c.town.sure and slow.c.map_off and slow.lowest_kph is None
    fast = self.corner(70, 0)
    assert not fast.c.map_off and fast.lowest_kph is not None
    # a limit of 50 says town
    town = self.corner(70, 0, speed_limit=50 * KPH)
    assert town.c.town.sure and town.c.in_town and town.c.map_off and town.lowest_kph is None

  def test_a_running_slowdown_carries_on_under_the_unknown_town_threshold(self):
    c = SmartCruiseControlLong()
    inp = LongInputs(v_ego=70 * KPH)
    assert c._map_allowed(inp)
    c.curve.active = True  # slowing for a bend: the map stays in use below 50
    assert c._map_allowed(LongInputs(v_ego=45 * KPH))
    c.curve.active = False
    assert not c._map_allowed(LongInputs(v_ego=45 * KPH))


class TestTownStops(OpenpilotTestCase):
  """Owner choice 2026-12-02: in town (the car's map: inside a built-up area) a stop ahead lowers to 20 km/h at any
  speed; out of town as before (the profile's target under 70 km/h, a chime only above). Pulling away from a crawl is
  no stop."""
  URBAN, RURAL = 1, 2

  def stop(self, v_kph, **kw):
    v = v_kph * KPH
    d = Drive(v_kph, **kw)
    chimed = False
    for _ in range(frames(4.)):
      d.run(1, v_at=slowing(v, max(0., 3. - d.s / v), 0., 2.5))
      chimed |= d.c.stop_ahead
    return d, chimed

  def test_in_town_to_20_at_any_speed(self):
    for v_kph in (40, 60, 75):
      for p in PERSONALITIES:
        d, chimed = self.stop(v_kph, street_type=self.URBAN, personality=p)
        assert chimed and d.c.in_town, (v_kph, p)
        assert d.lowest_kph is not None, (v_kph, p)  # over 70 too (closed loop to 20: test_scc_long_review_regressions)
        if v_kph <= 60:
          assert d.lowest_kph <= 25., (v_kph, p, d.lowest_kph)  # toward 20 (the car's speed held here: the set speed
                                                                # stays where the braking it asks for still comes from)
    # Aggressive's own target is 30: in town it goes lower than out of town
    town, _ = self.stop(50, street_type=self.URBAN, personality=log.LongitudinalPersonality.aggressive)
    rural, _ = self.stop(50, street_type=self.RURAL, personality=log.LongitudinalPersonality.aggressive)
    assert town.lowest_kph <= rural.lowest_kph - 5., (town.lowest_kph, rural.lowest_kph)

  def test_out_of_town_as_before(self):
    d, chimed = self.stop(75, street_type=self.RURAL)
    assert chimed and not d.c.in_town and d.lowest_kph is None  # only the chime over 70
    d, chimed = self.stop(50, street_type=self.RURAL, personality=log.LongitudinalPersonality.aggressive)
    assert chimed and d.lowest_kph >= lc.profile_for(log.LongitudinalPersonality.aggressive).stop_target_kph - lc.ACC_GAP_BASE_KPH - 1

  def test_town_from_the_limit_when_the_map_does_not_know(self):
    for limit_kph, town in ((50, True), (90, False), (0, False)):
      d = Drive(40, street_type=0, speed_limit=limit_kph * KPH)
      assert d.c.in_town == town, limit_kph

  def test_the_last_known_holds_through_a_gap_and_changes_take_3_s(self):
    t = lc.Town()
    assert t.update(1, 0., 15.)
    for _ in range(frames(60.)):  # 900 m unknown, a 90 km/h limit read meanwhile
      assert t.update(0, 90 * KPH, 15.)
    for _ in range(frames(3.) - 1):  # 3 s
      assert t.update(2, 0., 15.)
    assert not t.update(2, 0., 15.)
    for _ in range(frames(200.)):  # 3 km unknown: past the memory, the limit decides
      t.update(0, 50 * KPH, 15.)
    assert t.in_town

  def test_pulling_away_from_a_crawl_is_no_stop(self):
    v = 13 * KPH
    d = Drive(13, street_type=self.URBAN)
    for _ in range(frames(3.)):
      d.run(1, v_at=lambda t: min(v + 1.5 * t, 50 * KPH))  # speeding up from 13 km/h
      assert not d.c.stop_ahead
    # creeping at 18 km/h, the plan easing to 10: not one the plan slows to from 23 km/h, no chime
    v = 18 * KPH
    d = Drive(18, street_type=self.URBAN)
    for _ in range(frames(3.)):
      d.run(1, v_at=slowing(v, 0.5, 10 * KPH, 1.))
      assert not d.c.stop_ahead
    d, chimed = self.stop(30, street_type=self.URBAN)  # a real stop from 30 still counts
    assert chimed


class TestProjectedBehindALead(OpenpilotTestCase):
  """Where a slowdown starts, a car close ahead holds the car's projected speed to its own; alerts never count on it."""
  def inp(self, **kw):
    base = {'v_ego': 45 * KPH, 'a_ego': 0.6, 'cluster': 70 * KPH, 'ceiling': 70 * KPH, 'lead': True, 'lead_d': 25.,
            'lead_v': 45 * KPH}
    base.update(kw)
    return LongInputs(**base)

  def test_a_close_car_ahead_caps_it_at_its_speed(self):
    inp = self.inp()
    assert lc.projected(inp, 400.) == pytest_approx(70 * KPH)  # as before: to the set speed
    assert lc.projected(inp, 400., follow_lead=True) == pytest_approx(45 * KPH)
    # a car ahead pulling away: up to its speed, not past it
    assert lc.projected(self.inp(lead_v=55 * KPH), 400., follow_lead=True) == pytest_approx(55 * KPH)

  def test_no_car_close_ahead_changes_nothing(self):
    for kw in ({'lead': False}, {'lead_d': 200.}):
      inp = self.inp(**kw)
      assert lc.projected(inp, 400., follow_lead=True) == lc.projected(inp, 400.)

  def test_the_warnings_are_exactly_as_without_it(self):
    # review finding: the start candidate also chose the arrival model of the too-tight "Slow Down" and the curve-ahead
    # notice, so behind a close car they could differ (170 of these 504 cases did). Frame by frame, over camera and map
    # bends, every profile, the warnings must be what projecting to the set speed gives
    projected = lc.projected

    def warnings(follow, v_kph, radius, bend_at, lead_v_kph, pers, map_bend=False):
      lc.projected = projected if follow else (lambda inp, dist, follow_lead=False: projected(inp, dist))
      try:
        d = Drive(v_kph, ceiling_kph=70, personality=pers, a_ego=0.6, lead=True, lead_d=16., lead_v=lead_v_kph * KPH,
                  street_type=2)
        seen = []
        for _ in range(frames(3.)):
          left = bend_at - d.s
          over = {'map_pts': [(left - 10., 1. / radius, ('car', 1, 0), 10.)]} if map_bend and left > 10. else {}
          d.run(1, curvature=bend(bend_at, 40., radius), **over)
          seen.append((d.c.slow_down, d.c.curve_ahead))
        return seen
      finally:
        lc.projected = projected

    cases = 0
    for v_kph in (30, 40, 55):
      for radius in (25, 35, 53, 75):
        for bend_at in (20., 45.):
          for lead_v in (v_kph - 5, v_kph):
            for pers in (0, 1, 2):
              args = (v_kph, radius, bend_at, lead_v, pers, radius == 53)
              assert warnings(True, *args) == warnings(False, *args), args
              cases += 1
    assert cases == 144

  def test_stops_still_project_to_the_set_speed(self):
    import inspect
    assert "projected(inp, stop_pt)" in inspect.getsource(lc.SmartCruiseControlLong.update)

def pytest_approx(x, tol=1e-6):
  class _A:
    def __eq__(self, other):
      return abs(other - x) <= tol
  return _A()
