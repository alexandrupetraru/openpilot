"""
SCC-L in bends, from the owner's night drive of 2026-11-30 (Relaxed):
  - far bends read gentler by the model are judged by how much it under-reads them (CURVE_GAIN, fitted on 252 bends);
  - a bend's speed is reached the profile's entry_s before it, so the car slows before the bend, not in it;
  - following a car with the set speed well above it, a bend holds the set speed down so a lead the radar loses in the
    bend does not send the ACC to the set speed there (the bend hold);
  - what SCC-L does about a bend is shown, silently.
Closed loop with the fitted stock-ACC plant and ICBM where it matters.
"""
import dataclasses
from unittest import mock

from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management import controller as icbm_controller
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import KPH, LongInputs, LongReason, read_plan
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import Drive, bend, frames, road_plan

EventNameSP = custom.OnroadEventSP.EventName


class _Events:
  def __init__(self):
    self.names = []

  def add(self, name):
    self.names.append(name)


def follow(lead_v_kph, gap_m, lost_at_s=None):
  """A lead at a fixed gap and speed, lost (the radar drops it) once the car passes lost_at_s."""
  def lead(time, s):
    if lost_at_s is not None and s >= lost_at_s:
      return None
    return gap_m, lead_v_kph * KPH
  return lead


def max_speed_between(loop, s0, s1):
  return max((v for s, v, _ in loop.trace if s0 <= s <= s1), default=0.)


class TestFarBends(OpenpilotTestCase):
  def test_far_curvature_is_scaled_by_the_fitted_gain(self):
    p = road_plan(60 * KPH, 0., curvature=lambda s: 1. / 100.)
    pts = read_plan(LongInputs(v_ego=60 * KPH, model_ok=True, **p))
    for _, _, kappa, _, t, _, _ in pts:
      gain = float(lc.np.interp(t, lc.CURVE_GAIN_T, lc.CURVE_GAIN))
      assert abs(kappa - gain / 100.) < 1e-9, t
      if t <= 3.:
        assert abs(kappa - 1. / 100.) < 1e-9, t  # the near field is read right: untouched
    assert max(lc.CURVE_GAIN) <= 1.5  # held from 8 s: further out the read is mostly noise

  def test_a_bend_read_gently_far_ahead_starts_earlier(self):
    # like the owner's a8 bend: 58 km/h, set 60, a bend whose speed is close to the car's (here read exactly, as the
    # plan in a test is). With the gain it starts as it comes into view, not 15 m later. Standard: the owner drove it on
    # Relaxed, whose values Standard took on 2026-12-02 (today's Relaxed starts as it comes into view either way)
    def first_active(gain):
      old = lc.CURVE_GAIN
      lc.CURVE_GAIN = gain
      try:
        loop = Loop(58, 60, bend(200., 60., 110.), personality=1)
        while loop.car.s < 200. and not loop.scc.active:
          loop.step()
        return loop.car.s
      finally:
        lc.CURVE_GAIN = old
    assert first_active(lc.CURVE_GAIN) < first_active([1.] * len(lc.CURVE_GAIN)) - 5.


class TestSlowBeforeTheBend(OpenpilotTestCase):
  def _entry_speed(self, entry_s, personality=2):
    profiles = dict(lc.PROFILES)
    p = profiles[personality]
    lc.PROFILES[personality] = dataclasses.replace(p, entry_s=entry_s)
    try:
      loop = Loop(60, 60, bend(170., 80., 60.), personality=personality)
      loop.drive(until_s=170.)
      return loop.car.v_kph
    finally:
      lc.PROFILES.clear()
      lc.PROFILES.update(profiles)

  def test_the_car_is_slower_entering_the_bend(self):
    # Relaxed: at the bend's start the car has already shed more speed than without the entry margin
    with_margin = self._entry_speed(lc.PROFILES[2].entry_s)
    without = self._entry_speed(0.)
    assert with_margin <= without - 1.5, (with_margin, without)

  def test_profiles_keep_their_order(self):
    entries = {k: p.entry_s for k, p in lc.PROFILES.items()}
    assert entries[2] > entries[1] > entries[0] >= 0.  # Relaxed slows earliest, Aggressive latest
    assert lc.STANDARD.entry_s == lc.ENTRY_S  # Standard is SCC-L with no profile chosen


GAP_50 = 4. + 1.8 * 50 * KPH  # the plant's following distance at 50 km/h (AccPlantParams s0 + time_gap)


class TestBendHold(OpenpilotTestCase):
  BEND = staticmethod(bend(120., 150., 120.))  # comfortable at ~60 km/h on Standard, felt at the set speed 70
  NEAR = staticmethod(bend(30., 150., 120.))   # the same, coming within HOLD_T

  def test_lead_lost_in_the_bend_does_not_send_the_car_to_the_set_speed(self):
    # following at 50 with the set speed at 70; the radar loses the car 10 m into the bend
    loop = Loop(50, 70, self.BEND, lead=follow(50, GAP_50, lost_at_s=130.))
    loop.drive(until_s=270.)
    held = max_speed_between(loop, 130., 270.)
    assert held <= 55., held

  def test_the_hold_is_what_does_it_on_a_car_that_steps(self):
    # on an ACC that answers every press with a 1 km/h step (not this Gen 2's down press taking the car's speed, and
    # ICBM not waiting for that), the hold is what keeps the car from the set speed: without it the car goes for the
    # bend's own speed and beyond 55. (On this car the press to the car's speed mostly does that by itself.)
    def drive(hold: bool) -> float:
      old = lc.HOLD_T
      lc.HOLD_T = lc.HOLD_T if hold else -1.
      try:
        with mock.patch.object(icbm_controller, "down_press_waits", lambda *a: False):
          loop = Loop(50, 70, self.BEND, lead=follow(50, GAP_50, lost_at_s=130.))
          loop.car.p = dataclasses.replace(loop.car.p, set_snap_gap_kph=None)
          loop.drive(until_s=270.)
          assert loop.car.snaps == 0
      finally:
        lc.HOLD_T = old
      return max_speed_between(loop, 130., 270.)
    held = drive(True)
    assert held <= 55., held
    assert drive(False) > held + 3.

  def test_released_after_the_bend(self):
    loop = Loop(50, 70, self.BEND, lead=follow(50, GAP_50, lost_at_s=130.))
    loop.drive(until_s=420.)
    assert loop.trace[-1][2] >= 68, loop.trace[-1]  # the set speed is back near the driver's 70

  def test_a_hold_never_brakes(self):
    d = Drive(50, ceiling_kph=70, lead=True, lead_d=20., lead_v=50 * KPH)
    d.run(frames(1.), curvature=self.NEAR)
    assert d.c.active and d.c.bend_hold
    assert d.c.output_v_target <= 52 * KPH + 1e-6
    # the car ahead speeds up and the car with it: the hold follows, never under the car's speed
    d.v = 58 * KPH
    d.run(1, curvature=self.NEAR, lead_v=58 * KPH)
    assert d.c.hold_v >= 58 * KPH - 1e-6 and d.c.output_v_target >= 58 * KPH - 1e-6
    # (held at 58 the bend's own speed may then slow the car: that is the curve slowdown, not the hold)
    d.run(frames(1.), curvature=self.NEAR, lead_v=58 * KPH)
    assert d.c.hold_v >= 58 * KPH - 1e-6

  def test_not_held_without_a_car_ahead_in_town_or_near_the_set_speed(self):
    for kw in ({'v': 50, 'ceiling': 70, 'lead': False},    # nobody to lose
               {'v': 26, 'ceiling': 50, 'lead': True},     # town speed
               {'v': 64, 'ceiling': 70, 'lead': True}):    # the set speed is about where the car is
      d = Drive(kw['v'], ceiling_kph=kw['ceiling'], lead=kw['lead'], lead_d=20., lead_v=kw['v'] * KPH)
      d.run(frames(2.), curvature=self.NEAR)
      assert not d.c.bend_hold, kw

  def test_a_gentle_bend_is_not_held(self):
    # comfortable at the set speed: following through it, nothing to hold
    d = Drive(50, ceiling_kph=70, lead=True, lead_d=20., lead_v=50 * KPH)
    d.run(frames(2.), curvature=bend(40., 150., 600.))
    assert not d.c.active

  def test_no_hold_in_a_lane_change(self):
    d = Drive(70, ceiling_kph=90, lead=True, lead_d=30., lead_v=70 * KPH)
    d.run(frames(2.), curvature=bend(30., 150., 150.), left_blinker=True)  # over 50 km/h: an overtake
    assert not d.c.bend_hold


class TestCurveInfo(OpenpilotTestCase):
  def test_silent_info_while_slowing_or_holding(self):
    d = Drive(60)
    for _ in range(frames(8.)):
      d.run(1, curvature=bend(80., 60., 44.))
      if d.c.active:
        break
    assert d.c.active and d.c.reason == LongReason.curve
    ev = _Events()
    d.c.add_events(ev)
    assert EventNameSP.sccLongCurve in ev.names
    ev = _Events()
    Drive(60).c.add_events(ev)
    assert EventNameSP.sccLongCurve not in ev.names

  def test_the_info_is_silent_and_says_what_it_does(self):
    from types import SimpleNamespace
    from openpilot.sunnypilot.selfdrive.selfdrived.events import AudibleAlert, Priority, scc_long_curve_alert
    for hold, map_bend, want in ((False, False, "Curve: slowing to 45 km/h"), (True, False, "Curve: holding 45 km/h"),
                                 (False, True, "Curve (map): slowing to 45 km/h"), (True, True, "Curve (map): holding 45 km/h")):
      long = SimpleNamespace(vTarget=45 * KPH, bendHold=hold, mapBend=map_bend)
      sm = {'longitudinalPlanSP': SimpleNamespace(smartCruiseControl=SimpleNamespace(longControl=long))}
      alert = scc_long_curve_alert(None, None, sm, True, 0, None)
      assert alert.alert_text_1 == want, alert.alert_text_1
      assert alert.audible_alert == AudibleAlert.none and alert.priority == Priority.LOWEST
      assert len(alert.alert_text_1) <= 40
