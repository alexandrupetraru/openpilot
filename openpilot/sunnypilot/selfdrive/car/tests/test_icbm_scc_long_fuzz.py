"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

ICBM with SCC-L under random inputs, and SCC-L + ICBM + a stock ACC on random roads.

ICBM, every frame, whatever it is fed (limiter targets unset / 0 / NaN / random, SCC-L on or off with random events,
driver buttons, overrides, engagement, standstill, stale plans, Jetlink holds, mph):
  - a press only when ready: engaged, not overridden, moving, no driver button held or just pressed;
  - up only towards a target over the car's set speed, never past the driver's own set speed, never during a
    Jetlink hold or (SCC-L) on a stale plan; down only above the floor;
  - 10 km/h steps only with SCC-L's Fast Steps, on a VW in km/h, not right after the distance button.
On random roads (straights, bends from 25 to 900 m, ceilings 50 to 130 km/h, Fast Steps on and off):
  - the car's set speed never goes over the ceiling nor under 20 km/h;
  - every bend the car then takes more than 0.8 m/s^2 over the lateral limit was announced ("Slow Down") before;
  - a straight road presses nothing.
"""
import math
import random

from opendbc.car.structs import car
from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.cruise_ext import CRUISE_BUTTON_STUCK_FRAMES
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import (
  IntelligentCruiseButtonManagement, STANDSTILL_SPEED)
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_hold_set_speed import UNSET, _Params
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState
UP = (SendButtonState.increase, SendButtonState.increaseCoarse)
DOWN = (SendButtonState.decrease, SendButtonState.decreaseCoarse)
COARSE = (SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse)
DRIVER_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise,
                  ButtonType.gapAdjustCruise, ButtonType.cancel)


def target(rng):
  return rng.choice([UNSET, UNSET, UNSET, 0., math.nan, rng.uniform(15, 150) * CV.KPH_TO_MS])


class TestIcbmSccLongFuzz(OpenpilotTestCase):
  def test_icbm_invariants_under_random_inputs(self):
    presses = coarse = 0
    for seed in range(60):
      rng = random.Random(seed)
      brand = rng.choice(["volkswagen", "volkswagen", "hyundai"])
      CP = car.CarParams(brand=brand, pcmCruise=True, flags=int(VolkswagenFlags.MQB_EVO_GEN2) if brand == "volkswagen" else 0)
      icbm = IntelligentCruiseButtonManagement(CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
      metric = rng.random() < 0.8
      available = rng.random() < 0.7
      ceiling_kph = rng.choice([rng.uniform(20, 145), 255.])
      cluster = rng.uniform(20, 140)
      v = rng.uniform(3, 40)
      event_id, enabled, held = 0, True, {}
      lp = custom.LongitudinalPlanSP()
      for frame in range(3000):
        if frame % 20 == 0:
          lp = custom.LongitudinalPlanSP()
          lp.smartCruiseControl.vision.vTarget = target(rng)
          lp.smartCruiseControl.map.vTarget = target(rng)
          lp.speedLimit.assist.vTarget = target(rng)
          long = lp.smartCruiseControl.longControl
          long.available = available
          long.vTarget = target(rng) if available else UNSET
          long.active = long.vTarget < UNSET and long.vTarget > 0
          event_id += rng.random() < 0.2
          long.eventId = event_id
          long.coarseSteps = rng.random() < 0.6
        if rng.random() < 0.001:
          enabled = not enabled
        if rng.random() < 0.005:
          ceiling_kph = rng.choice([rng.uniform(20, 145), 255.])
        v = max(0., v + rng.gauss(0, 0.05)) if rng.random() > 0.001 else rng.choice([0., 1.5, 3., 20.])
        buttons = []
        if rng.random() < 0.002:
          b = rng.choice(DRIVER_BUTTONS)
          pressed = b not in held
          if pressed:
            held[b] = frame
          else:
            del held[b]
          buttons.append(ButtonEvent(type=b, pressed=pressed))
        override = rng.random() < 0.003
        CS = car.CarState(vEgo=v, vEgoRaw=v, vCruise=ceiling_kph, vCruiseCluster=ceiling_kph,
                          cruiseState={"available": True, "enabled": True, "speed": cluster * CV.KPH_TO_MS,
                                       "speedCluster": cluster * CV.KPH_TO_MS, "standstill": v < 0.1 and rng.random() < 0.5})
        CS.buttonEvents = buttons
        CC = car.CarControl(enabled=enabled)
        CC.cruiseControl.override = override
        hold_raise, fresh = rng.random() < 0.05, rng.random() > 0.05
        icbm.run(CS, CC, lp, metric, force_decel=rng.random() < 0.01, hold_raise=hold_raise, plan_fresh=fresh)
        btn = icbm.cruise_button

        assert math.isfinite(icbm.v_target_ms_last)
        if btn != SendButtonState.none:
          presses += 1
          assert enabled and not override and v >= STANDSTILL_SPEED, (seed, frame)
          # a cruise button held (under the stuck-button limit, a missed release) or just let go pauses ICBM
          assert not any(b in held and frame - held[b] < CRUISE_BUTTON_STUCK_FRAMES for b in
                         (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise)), (seed, frame, held)
        if btn in UP:
          assert not hold_raise and icbm.v_target > icbm.v_cruise_cluster, (seed, frame)
          assert not (available and not fresh), (seed, frame)
          if 0 < ceiling_kph < 255:
            conv = CV.MS_TO_KPH if metric else CV.MS_TO_MPH
            assert icbm.v_target <= round(min(ceiling_kph, 145) * CV.KPH_TO_MS * conv) + 1e-6, (seed, frame)
        if btn in DOWN:
          assert icbm.v_cruise_cluster > icbm.v_cruise_min, (seed, frame)
        if btn in COARSE:
          coarse += 1
          assert available and lp.smartCruiseControl.longControl.coarseSteps and metric and brand == "volkswagen"
          assert icbm.gap_adjust_frames == 0
        # the car answers presses (1 km/h, rocker steps to the next 10)
        if btn in UP:
          cluster = (cluster // 10 + 1) * 10 if btn in COARSE else cluster + 1
        elif btn in DOWN:
          cluster = max(20, ((cluster - 1) // 10) * 10 if btn in COARSE else cluster - 1)
    assert presses > 1000 and coarse > 50, (presses, coarse)

  def test_random_roads(self):
    for seed in range(24):
      rng = random.Random(1000 + seed)
      ceiling = rng.choice([50, 60, 70, 90, 100, 110, 130])
      bends, s = [], 150.
      while s < 4000.:
        s += rng.uniform(80, 600)
        radius = rng.choice([rng.uniform(25, 80), rng.uniform(80, 250), rng.uniform(250, 900)])
        length = rng.uniform(20, 180)
        bends.append((s, length, radius))
        s += length

      def road(x, bends=bends):
        for a, length, radius in bends:
          if a <= x <= a + length:
            return 1. / radius
        return 0.

      loop = Loop(ceiling, ceiling, road, coarse=rng.random() < 0.5, personality=rng.choice([0, 1, 2]), big=rng.random() < 0.5)
      alerts, over = [], []
      while loop.car.s < 4000. and loop.frame < 30000:
        loop.step()
        if loop.scc.slow_down:
          alerts.append(loop.car.s)
        k = road(loop.car.s)
        if k and loop.car.v ** 2 * k > lc.a_lat_limit(loop.car.v, loop.scc.profile) + 0.8:
          over.append(loop.car.s)
      sets = [st for _, _, st in loop.trace]
      assert max(sets) <= ceiling and min(sets) >= 20, (seed, min(sets), max(sets))
      for a, length, radius in bends:
        if any(a <= x <= a + length for x in over):
          assert any(a - 200. <= al <= a + 10. for al in alerts), (seed, a, radius)

  def test_a_straight_road_presses_nothing(self):
    for ceiling in (50, 90, 130):
      for coarse in (False, True):
        for personality in (0, 1, 2):
          loop = Loop(ceiling, ceiling, coarse=coarse, personality=personality).drive(60.)
          assert loop.car.presses == 0 and loop.car.set_kph == ceiling
