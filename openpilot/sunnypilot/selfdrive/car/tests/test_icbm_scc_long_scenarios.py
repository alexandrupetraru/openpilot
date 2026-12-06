"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

SCC-L closed loop: SCC-L at 20 Hz on plans drawn from the road ahead of the car, ICBM at 100 Hz on what SCC-L
publishes, and a stock ACC (stock_acc_plant.py) answering ICBM's presses. The plant mirrors SCC-L's provisional ACC
constants, so these pin the logic: bends are slowed for in time and released after, phantoms and a noisy straight
press nothing, a lead keeps the set speed up, the driver's + wins, the distance button pauses, a motorway ramp too
sharp for the ACC is announced early, and 10 km/h steps get the car's set speed down faster.
"""
import random

from opendbc.car.structs import car
from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import IntelligentCruiseButtonManagement
from openpilot.sunnypilot.selfdrive.car.tests.stock_acc_plant import StockAccPlant
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_hold_set_speed import UNSET, _Params, _cc, _cs, _lp_sp
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import TRUST_FRAMES
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import LEAD_MARGIN_KPH, LongInputs, SmartCruiseControlLong
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import road_plan, bend

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
MODEL_EVERY = int(DT_MDL / DT_CTRL)


class Loop:
  def __init__(self, v_kph, ceiling_kph, curvature=lambda s: 0., plan_v=None, lead=None, coarse=False, noise=None,
               personality=1, big=False):
    self.CP = car.CarParams(brand="volkswagen", pcmCruise=True, flags=int(VolkswagenFlags.MQB_EVO_GEN2))
    self.icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    self.car = StockAccPlant(v_kph, ceiling_kph, lead=lead)
    self.scc = SmartCruiseControlLong()
    self.ceiling = ceiling_kph
    self.curvature = curvature
    self.plan_v = plan_v  # (plant, t) -> plan speed, default: hold the car's speed
    self.lead = lead
    self.coarse = coarse
    self.noise = noise
    self.personality = personality
    self.big = big
    self.frame = 0
    self.lp = _lp_sp()
    self.peak_lat = 0.
    self.alert_at = None
    self.trace = []
    for _ in range(TRUST_FRAMES + 1):
      self.scc.update(LongInputs(model_ok=True, big=big, **road_plan(self.car.v, 0.)))

  def plan(self):
    v_at = (lambda t: self.plan_v(self.car, t)) if self.plan_v else None
    p = road_plan(self.car.v, self.car.s, self.curvature, v_at)
    if self.noise is not None:
      p["v"] = [v + self.noise(t) for v, t in zip(p["v"], p["t"], strict=True)]
    return p

  def extra_inputs(self) -> dict:
    """More LongInputs fields for a subclass (the map's bends, test_scc_long_map.py)."""
    return {}

  def lead_now(self):
    if self.lead is None:
      return {}
    lead = self.lead(self.car.time, self.car.s)
    return {} if lead is None else {"lead": True, "lead_d": lead[0], "lead_v": lead[1]}

  def step(self, buttons=(), override=False):
    if self.frame % MODEL_EVERY == 0:
      self.scc.update(LongInputs(long_enabled=True, long_override=override, v_ego=self.car.v, a_ego=self.car.a,
                                 cluster=self.car.set_kph * CV.KPH_TO_MS,
                                 ceiling=self.ceiling * CV.KPH_TO_MS, model_ok=True, coarse_steps=self.coarse,
                                 personality=self.personality, big=self.big, **self.plan(), **self.lead_now(),
                                 **self.extra_inputs()))
      lp = _lp_sp()
      long = lp.smartCruiseControl.longControl
      long.available = True
      long.active = self.scc.active
      long.vTarget = float(self.scc.output_v_target) if self.scc.active else UNSET
      long.eventId = self.scc.event_id
      long.coarseSteps = self.scc.coarse_steps  # as the planner publishes it (SCC-L gates 10 km/h steps)
      long.profile = self.personality if self.personality in (0, 1, 2) else 1
      self.lp = lp
      if self.scc.slow_down and self.alert_at is None:
        self.alert_at = self.car.s
    CS = _cs(self.ceiling, buttons, v_ego_kph=self.car.v_kph, cluster_kph=self.car.set_kph)
    cc = _cc()
    cc.cruiseControl.override = override
    self.icbm.run(CS, cc, self.lp, True)
    if override:  # the driver holds the speed on the accelerator
      self.car.frame += 1
      self.car.s += self.car.v * DT_CTRL
      self.car.cmd.append(0.)
      self.car.cmd.popleft()
      self.car.a = 0.
    else:
      self.car.step(self.icbm.cruise_button, self.icbm.v_target)
    self.peak_lat = max(self.peak_lat, self.car.v ** 2 * self.curvature(self.car.s))
    self.trace.append((self.car.s, self.car.v_kph, self.car.set_kph))
    self.frame += 1

  def drive(self, seconds=None, until_s=None):
    n = 0
    while (seconds is None or n < int(seconds / DT_CTRL)) and (until_s is None or self.car.s < until_s):
      self.step()
      n += 1
    return self


class TestSccLongClosedLoop(OpenpilotTestCase):
  def test_city_bend_slowed_for_in_time_then_back_up(self):
    road = bend(300., 70., 44.)
    loop = Loop(60, 60, road).drive(until_s=370.)
    assert loop.peak_lat < 2.4 + 0.6, loop.peak_lat  # without SCC-L: 6.3 m/s^2
    loop.drive(25.)
    assert loop.car.set_kph == 60 and loop.car.v_kph > 55

  def test_noisy_straight_presses_nothing(self):
    rng = random.Random(4)
    loop = Loop(90, 90, noise=lambda t: rng.uniform(-1., 1.) * min(1., t / 10.) * 1.1)
    loop.drive(600.)
    assert loop.car.presses <= 10, loop.car.presses  # < 1 press per minute

  def test_brief_phantom_dips_press_nothing(self):
    # the model reads a slowdown 3 s ahead for 0.3 s, every 10 s
    def plan_v(car_, t):
      phantom = (car_.time % 10.) < 0.3
      return car_.v - (max(0., t - 3.) * 2. if phantom else 0.)
    loop = Loop(70, 70, plan_v=plan_v).drive(120.)
    assert loop.car.presses == 0

  def test_lead_keeps_the_set_speed_up(self):
    v0, v1 = 40 / 3.6, 70 / 3.6

    def lead(time, s):
      """A car 60 m ahead at 40 km/h that speeds up to 70 at 1 m/s^2 after 30 s."""
      ramp = min(max(time - 30., 0.), v1 - v0)
      v_lead = v0 + ramp
      s_lead = 60. + v0 * time + 0.5 * ramp ** 2 + (v1 - v0) * max(time - 30. - (v1 - v0), 0.)
      return s_lead - s, v_lead

    # the model plans to slow to the lead's speed: SCC-L leaves that to the radar ACC
    loop = Loop(60, 70, plan_v=lambda car_, t: max(40 / 3.6, car_.v - 1.5 * t), lead=lead)
    loop.drive(30.)
    lowest_set = min(st for _, _, st in loop.trace)
    assert lowest_set >= 40 + LEAD_MARGIN_KPH - 1, lowest_set
    # and the car keeps up when the lead speeds up: the set speed was never pulled down to the lead's
    loop.drive(20.)
    assert loop.car.v_kph > 65, loop.car.v_kph

  def test_motorway_ramp_too_sharp_is_announced_early(self):
    road = bend(400., 80., 60.)
    loop = Loop(100, 100, road).drive(until_s=400.)
    assert loop.alert_at is not None and 400. - loop.alert_at >= 3. * 27.8, loop.alert_at

  def test_driver_plus_wins_over_a_slowdown(self):
    road = bend(300., 200., 50.)
    loop = Loop(70, 70, road)
    loop.drive(until_s=150.)
    assert loop.scc.active and loop.car.set_kph < 70
    low = loop.car.set_kph
    loop.step(buttons=[ButtonEvent(type=ButtonType.accelCruise, pressed=True)])
    loop.car.set_kph = 70  # the car applies the driver's rocker step
    loop.step(buttons=[ButtonEvent(type=ButtonType.accelCruise, pressed=False)])
    downs = loop.car.presses
    loop.drive(until_s=290.)
    assert loop.car.presses == downs and loop.car.set_kph == 70 and low < 70

  def test_gap_button_never_holds_up_a_slowdown(self):
    road = bend(300., 70., 44.)
    loop = Loop(60, 60, road, coarse=True)
    loop.drive(until_s=200.)
    loop.step(buttons=[ButtonEvent(type=ButtonType.gapAdjustCruise, pressed=True)])
    loop.step(buttons=[ButtonEvent(type=ButtonType.gapAdjustCruise, pressed=False)])
    before, coarse_before = loop.car.presses, loop.car.coarse_presses
    loop.drive(2.8)
    assert loop.car.presses > before and loop.car.coarse_presses == coarse_before  # 1 km/h presses only

  def test_jetlink_hand_back_on_the_way_into_a_bend_still_slows(self):
    # the model's history resets (a swap or hand-back): its own slowdowns freeze, the bend's curvature still slows
    road = bend(300., 70., 44.)
    loop = Loop(60, 60, road)
    loop.drive(until_s=150.)
    big = [True]
    orig = loop.scc.update

    def update(inp):
      inp.big = big[0]
      orig(inp)
    loop.scc.update = update
    untrusted_seen = False
    while loop.car.s < 370.:
      loop.step()
      untrusted_seen |= not loop.scc.trusted
    assert untrusted_seen  # the swap really reset the model's trust on the way in
    assert loop.peak_lat < 2.4 + 0.8, loop.peak_lat  # and the bend was slowed for all the same

  def test_fast_steps_lower_faster(self):
    # this ACC brakes gently (0.8 m/s^2), so the set speed mostly follows the car down slower than 1 km/h presses go:
    # 10 km/h steps are for a slowdown that needs a big drop at once, here a motorway exit seen at 100 km/h
    runs = {}
    for coarse in (False, True):
      loop = Loop(100, 100, bend(450., 100., 60.), coarse=coarse)
      loop.drive(until_s=452.)
      entry = next(v for s, v, _ in loop.trace if s >= 450.)
      runs[coarse] = (entry, loop.car.presses, loop.car.coarse_presses, loop.alert_at)
    assert runs[True][2] > 0 and runs[False][2] == 0
    assert runs[True][1] < runs[False][1] and runs[True][0] <= runs[False][0] + 0.5, runs
    assert runs[True][3] is not None and runs[True][3] < 450. - 6. * 100 / 3.6  # and the driver is told to brake

  def test_every_profile_and_model_closed_loop(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
    for big in (False, True):
      lows = []
      for personality in (2, 1, 0):  # relaxed, standard, aggressive
        prof = lc.profile_for(personality)
        loop = Loop(60, 60, bend(300., 70., 44.), personality=personality, big=big).drive(until_s=370.)
        assert loop.peak_lat < lc.a_lat_limit(10., prof) + 0.7, (big, personality, loop.peak_lat)
        lows.append(min(st for _, _, st in loop.trace))
        loop.drive(30.)
        assert loop.car.set_kph == 60, (big, personality)
        rng = random.Random(9)
        quiet = Loop(90, 90, noise=lambda t, rng=rng: rng.uniform(-1., 1.) * min(1., t / 10.) * 1.1,
                     personality=personality, big=big).drive(300.)
        assert quiet.car.presses == 0, (big, personality, quiet.car.presses)
      # every profile is held to the steering's limit in a town bend (long_controller.A_LAT_PLAN_MAX): Relaxed is never
      # faster than Standard, nor Standard than Aggressive
      assert lows[0] <= lows[1] <= lows[2], (big, lows)



class TestLateBends(OpenpilotTestCase):
  """A bend the camera first sees ahead too late for the ACC's gentle braking (long_controller.LATE_A) gets its 10 km/h
  steps at once instead of after COARSE_MIN_EVENT_S: the ACC brakes at its cap sooner. A bend seen in time is
  untouched."""

  @staticmethod
  def run_bend(v_kph, radius, personality, late=True):
    from unittest import mock
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
    with mock.patch.object(lc, 'LATE_A', lc.LATE_A if late else float('inf')):
      loop = Loop(v_kph, v_kph, bend(450., 120., radius), coarse=True, personality=personality).drive(until_s=450.)
    entry = next(v for s, v, _ in loop.trace if s >= 450.)
    return entry, loop.peak_lat, loop.car.presses, loop.car.coarse_presses

  def test_a_late_bend_is_entered_slower_on_every_profile(self):
    for personality in (2, 1, 0):
      for v_kph, radius in ((80, 60), (90, 120)):
        entry, _, _, coarse = self.run_bend(v_kph, radius, personality)
        entry_before, _, _, _ = self.run_bend(v_kph, radius, personality, late=False)
        assert coarse > 0, (personality, v_kph, radius)
        assert entry <= entry_before - 2., (personality, v_kph, radius, entry, entry_before)

  def test_a_misread_fixed_far_ahead_costs_little(self):
    # the price of steps at once: the camera reads a sharp bend on one spot 200 m ahead for 1 s at 130 km/h, then
    # straight. Measured 120.8 km/h lowest and a set speed of 96 (rule off: 125.4 and 123); a close glitch is in
    # test_scc_long_review_regressions
    class FarMisread(Loop):
      def plan(self):
        p = super().plan()
        if 20. <= self.car.time < 21.:
          s0 = self.s0 = getattr(self, 's0', self.car.s + 200.)
          p["rate_z"] = [v / 150. if s0 <= self.car.s + x < s0 + 120. else 0. for v, x in zip(p["v"], p["x"], strict=True)]
        return p
    loop = FarMisread(130, 130, coarse=True).drive(40.)
    assert min(v for _, v, _ in loop.trace) >= 118., min(v for _, v, _ in loop.trace)
    assert min(st for _, _, st in loop.trace) >= 90
    assert loop.car.set_kph == 130  # back up within the 20 s after it

  def test_a_bend_seen_in_time_is_untouched(self):
    for v_kph, radius in ((50, 30), (60, 40), (70, 60)):
      assert self.run_bend(v_kph, radius, 2) == self.run_bend(v_kph, radius, 2, late=False), (v_kph, radius)


class TestSetPressSnap(OpenpilotTestCase):
  """The car (Gen 2) speeding up from 37 toward its set speed of 70, a bend 60 m ahead taken at ~50: SCC-L's set speed is
  under 70 but over the car's speed. A down press then takes the car's speed (the plant does as the car did on
  2026-12-06), so ICBM waits for the car's speed to come up to where a press lands at or over SCC-L's target."""
  START = 60.

  def run_bend(self, wait=True):
    from unittest import mock
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management import controller as icc
    under = 0.  # how far the car's set speed went under SCC-L's target before the bend (km/h)
    with mock.patch.object(icc, "down_press_waits", icc.down_press_waits if wait else (lambda *a: False)):
      loop = Loop(37, 70, bend(self.START, 150., 125.), personality=2, coarse=True)
      while loop.car.s < self.START + 150.:
        loop.step()
        if loop.car.s < self.START and loop.scc.active:
          under = max(under, round(loop.scc.output_v_target * CV.MS_TO_KPH) - loop.car.set_kph)
    entry = next(v for s, v, _ in loop.trace if s >= self.START)
    return entry, under, loop

  def test_the_set_speed_is_never_pressed_under_scc_ls_target(self):
    entry, under, loop = self.run_bend()
    assert under <= 1., under  # rounding: the target is in tenths, the set speed in whole km/h
    assert entry >= 47., entry
    assert loop.peak_lat <= 2.2, loop.peak_lat

  def test_pressing_at_once_took_the_car_down_to_its_own_speed(self):
    entry, under, _ = self.run_bend(wait=False)
    waited, _, _ = self.run_bend()
    assert under >= 5., under
    assert entry <= waited - 5., (entry, waited)
