"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

SCC-L under random and broken inputs: whatever it is fed (plans with NaN / inf, empty or mismatched, absurd speeds and
curvatures, leads, blinkers, lane changes, overrides, engagement flicker, Jetlink swaps), every frame it must hold:
  - no exception, finite outputs;
  - lowering only while engaged, not overridden, and only to a whole km/h between the ACC's floor and the ceiling;
  - active exactly when it publishes a target, with a reason, and a new event id only when a slowdown starts;
  - a stop is never announced for a car close ahead.
"""
import math
import random

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import (
  KPH, LongInputs, LongReason, LongState, SmartCruiseControlLong)
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import T

LaneChangeState = log.LaneChangeState
SPECIAL = [math.nan, math.inf, -math.inf, 0., -1., 1e9]


def episode(rng, s_car, v_ego):
  """A random situation fixed on the road for a while: a bend, a slowdown or a stop at a place ahead, or nothing."""
  return {
    "kind": rng.choice(["none", "bend", "bend", "slow", "stop", "speedup", "noise"]),
    "at": s_car + rng.uniform(-30, 220),
    "radius": rng.choice([rng.uniform(8, 60), rng.uniform(60, 300)]),
    "length": rng.uniform(20, 150),
    "to_v": rng.uniform(0, max(v_ego, 1.)),
    "decel": rng.uniform(0.3, 3.),
    "frames": rng.randint(20, 300),
    "sign": rng.choice([1, -1]),
  }


def plan_for(rng, ep, s_car, v_ego):
  v, x, rate = [], [], []
  for i, ti in enumerate(T):
    if ep["kind"] in ("slow", "stop"):
      t_on = max(0., (ep["at"] - s_car) / max(v_ego, 1.))
      target = 0. if ep["kind"] == "stop" else ep["to_v"]
      vi = v_ego if ti <= t_on else max(target, v_ego - ep["decel"] * (ti - t_on))
    elif ep["kind"] == "speedup":
      vi = v_ego + 1.2 * ti
    elif ep["kind"] == "noise":
      vi = v_ego + rng.gauss(0, 1.5) * ti / 10.
    else:
      vi = v_ego
    v.append(max(vi, 0.))
    x.append(0. if i == 0 else x[-1] + 0.5 * (v[-1] + v[-2]) * (ti - T[i - 1]))
    on_bend = ep["kind"] == "bend" and ep["at"] <= s_car + x[-1] <= ep["at"] + ep["length"]
    rate.append(ep["sign"] * v[-1] / ep["radius"] if on_bend else rng.gauss(0, 0.002))
  plan = {"t": list(T), "x": x, "v": v, "rate_z": rate}
  r = rng.random()
  if r < 0.01:  # a broken number
    arr = plan[rng.choice(["v", "x", "rate_z"])]
    arr[rng.randrange(len(arr))] = rng.choice(SPECIAL)
  elif r < 0.015:  # an empty or short plan
    n = rng.choice([0, 1, 7])
    plan = {k: val[:n] for k, val in plan.items()}
  elif r < 0.02:  # mismatched lengths
    plan["rate_z"] = plan["rate_z"][:20]
  return plan


class Drive:
  def __init__(self, rng):
    self.rng = rng
    self.v = rng.uniform(5, 38)
    self.s = 0.
    self.ceiling = rng.uniform(30, 135) * KPH
    self.enabled = True
    self.big = False
    self.ep = episode(rng, 0., self.v)
    self.lead = None
    self.personality = rng.choice([0, 1, 2, 1, 7])  # aggressive, standard, relaxed, and an unknown value

  def inputs(self):
    rng = self.rng
    self.ep["frames"] -= 1
    if self.ep["frames"] <= 0:
      self.ep = episode(rng, self.s, self.v)
      if rng.random() < 0.15:
        self.lead = None if self.lead else (rng.uniform(10, 120), rng.uniform(0, 35))
      if rng.random() < 0.1:
        self.ceiling = rng.choice([V_CRUISE_UNSET, rng.uniform(20, 145) * KPH])
      if rng.random() < 0.08:
        self.big = not self.big  # a Jetlink swap
      if rng.random() < 0.05:
        self.personality = rng.choice([0, 1, 2])  # changed in Settings mid-drive
    if rng.random() < 0.004:
      self.enabled = not self.enabled
    if rng.random() < 0.003:
      self.v = rng.choice([0., 3., 5.5, rng.uniform(0, 42)])
    self.v = min(45., max(0., self.v + rng.gauss(0, 0.05)))
    self.s += self.v * 0.05
    lead = self.lead is not None
    blink = rng.random() < 0.01
    return LongInputs(
      long_enabled=self.enabled, long_override=rng.random() < 0.004, v_ego=self.v, a_ego=rng.gauss(0, 0.5),
      cluster=self.ceiling if rng.random() < 0.7 else rng.uniform(5, 40), ceiling=self.ceiling,
      left_blinker=blink, right_blinker=False, model_ok=rng.random() > 0.002, big=self.big,
      lane_change_state=LaneChangeState.laneChangeStarting if rng.random() < 0.005 else LaneChangeState.off,
      should_stop=self.ep["kind"] == "stop" and rng.random() < 0.3, lead=lead,
      lead_d=self.lead[0] if lead else 0., lead_v=self.lead[1] if lead else 0., coarse_steps=rng.random() < 0.5,
      personality=self.personality,
      **plan_for(rng, self.ep, self.s, self.v))


class TestSccLongFuzz(OpenpilotTestCase):
  def test_invariants_under_random_inputs(self):
    frames, active, reasons = 0, 0, set()
    for seed in range(80):
      rng = random.Random(seed)
      c = SmartCruiseControlLong()
      d = Drive(rng)
      was_active, last_id = False, c.event_id
      for _ in range(1500):
        inp = d.inputs()
        c.update(inp)
        frames += 1
        out = c.output_v_target
        assert math.isfinite(out) and math.isfinite(c.output_a_target) and math.isfinite(c.required_decel)
        assert c.required_decel >= 0.
        assert c.active == (out < V_CRUISE_UNSET)
        assert (c.reason != LongReason.none) == c.active
        if c.active:
          active += 1
          reasons.add(c.reason)
          assert inp.long_enabled and not inp.long_override
          assert out >= MIN_V - 1e-6 and out < inp.ceiling
          assert abs(out / KPH - round(out / KPH)) < 1e-6, out / KPH
        if not inp.long_enabled:
          assert c.state == LongState.disabled and not c.active
        if inp.long_override and inp.long_enabled:
          assert c.state == LongState.overriding and not c.active
        if c.stop_ahead:
          assert not (inp.lead and inp.lead_d < lc.STOP_LEAD_DIST)
        if c.active and not was_active:
          assert c.event_id == (last_id + 1) % (2 ** 32)
        elif c.event_id != last_id:
          # a new event while lowering: the next bend, or another term starting; never while idle, always by one
          assert c.active and c.event_id == (last_id + 1) % (2 ** 32)
        was_active, last_id = c.active, c.event_id
    assert frames == 80 * 1500
    # the invariants were exercised while lowering, by every term
    assert active > 1500 and reasons == {LongReason.model, LongReason.curve, LongReason.stop}, (active, reasons)

  def test_unreadable_plans_never_start_anything(self):
    rng = random.Random(3)
    for _ in range(300):
      c = SmartCruiseControlLong()
      ep = episode(rng, 0., 20.)
      ep["kind"] = rng.choice(["bend", "slow", "stop"])
      bad = plan_for(random.Random(0), ep, 0., 20.)
      key = rng.choice(["v", "x", "rate_z", "t"])
      bad[key][rng.randrange(len(bad[key]))] = rng.choice([math.nan, math.inf, -math.inf])
      for _ in range(200):
        c.update(LongInputs(long_enabled=True, v_ego=20., cluster=20., ceiling=30., model_ok=True, **bad))
        assert not c.active
