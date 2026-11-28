"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

ICBM's SCC-L-only rules (they apply only while longitudinalPlanSP says SCC-L runs, so nothing changes with it off):
  - SCC-L's target is one more limiter under the driver's set speed; 0 / unset never pull it down;
  - the driver's + / RES during an SCC-L slowdown drops that slowdown until a new one starts;
  - the distance button pauses ICBM for 3 s;
  - 10 km/h steps are only asked for with the owner's setting, on a VW, in km/h;
  - no raise on a plan that stopped arriving;
  - after the driver brakes, RES brings back their set speed from before the cancel (VCruiseHelper).
"""
from opendbc.car.structs import car, CarStateIC
from opendbc.car.volkswagen.values import VolkswagenFlags
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import VCruiseHelper
from openpilot.sunnypilot.selfdrive.car.cruise_ext import CAR_SYNC_FRAMES
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import (
  IntelligentCruiseButtonManagement, GAP_ADJUST_FRAMES)
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_hold_set_speed import FIRST_PRESS_FRAMES, UNSET, _Params, _cc, _cs, _lp_sp

ButtonEvent = car.CarState.ButtonEvent
ButtonType = car.CarState.ButtonEvent.Type
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState


def lp_long(long_kph=None, available=True, event_id=1, coarse=False, profile=1, **kw):
  lp = _lp_sp(**kw)
  long = lp.smartCruiseControl.longControl
  long.available = available
  long.active = long_kph is not None
  long.vTarget = UNSET if long_kph is None else long_kph * CV.KPH_TO_MS
  long.eventId = event_id
  long.coarseSteps = coarse
  long.profile = profile
  return lp


def kph(v_ms):
  return round(v_ms * CV.MS_TO_KPH, 3)  # the targets travel as Float32


def press(t, pressed=True):
  return [ButtonEvent(type=t, pressed=pressed)]


class TestIcbmSccLong(OpenpilotTestCase):
  def setup_method(self):
    self.CP = car.CarParams(brand="volkswagen", pcmCruise=True, flags=int(VolkswagenFlags.MQB_EVO_GEN2))
    self.icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))

  def run_icbm(self, lp, set_kph=70, cluster_kph=70, buttons=(), n=1, **kw):
    for i in range(n):
      self.icbm.run(_cs(set_kph, buttons if i == 0 else (), cluster_kph=cluster_kph), _cc(), lp, True, **kw)
    return self.icbm.cruise_button

  def test_target_is_one_more_limiter(self):
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp_long(50), False)) == 50
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp_long(80), False)) == 70  # never above the driver's
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp_long(None), False)) == 70
    lp = lp_long(None)
    lp.smartCruiseControl.longControl.vTarget = 0.  # an old message without the field
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp, False)) == 70
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp_long(55, assist_kph=50), False)) == 50

  def test_lowers_to_the_target(self):
    assert self.run_icbm(lp_long(50), n=FIRST_PRESS_FRAMES) == SendButtonState.decrease

  def test_driver_plus_drops_the_slowdown_until_a_new_one(self):
    lp = lp_long(50, event_id=7)
    self.run_icbm(lp, n=FIRST_PRESS_FRAMES)
    self.run_icbm(lp, buttons=press(ButtonType.accelCruise))
    assert self.icbm.long_veto_event == 7
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp, False)) == 70
    # a new slowdown is followed again
    self.run_icbm(lp_long(50, event_id=8), buttons=press(ButtonType.accelCruise, False))
    assert self.icbm.long_veto_event is None
    assert kph(self.icbm.limiter_target_ms(_cs(70), lp_long(50, event_id=8), False)) == 50

  def test_resume_drops_the_slowdown_minus_does_not(self):
    lp = lp_long(50, event_id=3)
    self.run_icbm(lp, n=FIRST_PRESS_FRAMES)
    self.run_icbm(lp, buttons=press(ButtonType.resumeCruise))
    assert self.icbm.long_veto_event == 3
    icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    for i in range(FIRST_PRESS_FRAMES):
      icbm.run(_cs(70, press(ButtonType.decelCruise) if i == 5 else ()), _cc(), lp, True)
    assert icbm.long_veto_event is None  # the driver asking for less never cancels a slowdown

  def test_no_veto_without_a_running_slowdown(self):
    self.run_icbm(lp_long(None), buttons=press(ButtonType.accelCruise))
    assert self.icbm.long_veto_event is None

  def test_gap_button_pauses_only_fast_steps(self):
    # its open menu can turn a rocker tap into a gap change; SET / RES lowering carries on (a bend never waits for it)
    lp = lp_long(50, coarse=True)
    assert self.run_icbm(lp, n=FIRST_PRESS_FRAMES) == SendButtonState.decreaseCoarse
    self.run_icbm(lp, buttons=press(ButtonType.gapAdjustCruise))
    self.run_icbm(lp, buttons=press(ButtonType.gapAdjustCruise, False))
    assert self.run_icbm(lp, n=GAP_ADJUST_FRAMES - 10) == SendButtonState.decrease
    assert self.run_icbm(lp, n=20) == SendButtonState.decreaseCoarse

  def test_rules_off_without_scc_long(self):
    lp = lp_long(None, available=False, vision_kph=50)
    self.run_icbm(lp, n=FIRST_PRESS_FRAMES)
    self.run_icbm(lp, buttons=press(ButtonType.gapAdjustCruise))
    assert self.icbm.gap_adjust_frames == 0
    assert self.run_icbm(lp, n=30) == SendButtonState.decrease
    assert self.run_icbm(lp, plan_fresh=False) == SendButtonState.decrease

  def test_fast_steps_only_with_the_setting_on_a_vw_in_kmh(self):
    assert self.run_icbm(lp_long(50, coarse=True), n=FIRST_PRESS_FRAMES) == SendButtonState.decreaseCoarse
    icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    for _ in range(FIRST_PRESS_FRAMES):
      icbm.run(_cs(70), _cc(), lp_long(50, coarse=True), False)  # mph
    assert icbm.cruise_button == SendButtonState.decrease
    hyundai = car.CarParams(brand="hyundai", pcmCruise=True)
    icbm = IntelligentCruiseButtonManagement(hyundai, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    for _ in range(FIRST_PRESS_FRAMES):
      icbm.run(_cs(70), _cc(), lp_long(50, coarse=True), True)
    assert icbm.cruise_button == SendButtonState.decrease
    assert self.run_icbm(lp_long(50, coarse=False), n=5) == SendButtonState.decrease

  def test_a_raise_under_way_stops_on_a_stale_plan(self):
    lp = lp_long(None)
    assert self.run_icbm(lp, cluster_kph=50, n=FIRST_PRESS_FRAMES + 200) == SendButtonState.increase
    assert self.run_icbm(lp, cluster_kph=50, plan_fresh=False) == SendButtonState.none
    assert self.run_icbm(lp, cluster_kph=50, n=100, plan_fresh=False) == SendButtonState.none

  def test_restore_delay_follows_the_driving_personality(self):
    from openpilot.common.realtime import DT_CTRL
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import RESTORE_DELAY_FRAMES
    from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import profile_for
    first_up = {}
    for profile in (0, 1, 2):
      icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
      for f in range(1000):
        icbm.run(_cs(70, cluster_kph=50), _cc(), lp_long(None, profile=profile), True)
        if icbm.cruise_button == SendButtonState.increase:
          first_up[profile] = f
          break
      assert icbm.restore_delay_frames == int(profile_for(profile).restore_delay_s / DT_CTRL)
    assert first_up[0] < first_up[1] < first_up[2], first_up  # aggressive picks up first, relaxed last
    # without SCC-L ICBM's own delay, whatever the personality
    icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    icbm.run(_cs(70, cluster_kph=50), _cc(), lp_long(None, available=False, profile=0), True)
    assert icbm.restore_delay_frames == RESTORE_DELAY_FRAMES

  def test_no_raise_counted_while_on_the_accelerator(self):
    # review finding: the restore wait ran down during an override, so a slowdown the pedal dropped was raised back
    # up the moment it was let go
    from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.controller import RESTORE_DELAY_FRAMES
    lp = lp_long(None)
    cc = _cc()
    cc.cruiseControl.override = True
    for _ in range(RESTORE_DELAY_FRAMES + 50):
      self.icbm.run(_cs(70, cluster_kph=50), cc, lp, True)
    assert self.icbm.raise_frames == 0
    assert self.run_icbm(lp, cluster_kph=50, n=RESTORE_DELAY_FRAMES - 20) == SendButtonState.none  # the full wait again
    # without SCC-L nothing changes: the wait counts as before
    icbm = IntelligentCruiseButtonManagement(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False), params=_Params(True))
    for _ in range(50):
      icbm.run(_cs(70, cluster_kph=50), cc, lp_long(None, available=False), True)
    assert icbm.raise_frames == 50

  def test_no_raise_on_a_stale_plan(self):
    lp = lp_long(None)
    self.run_icbm(lp, cluster_kph=50, n=FIRST_PRESS_FRAMES + 200, plan_fresh=False)
    assert self.icbm.cruise_button == SendButtonState.none
    assert self.run_icbm(lp, cluster_kph=50, n=FIRST_PRESS_FRAMES + 200) == SendButtonState.increase


class TestCeilingMemory(OpenpilotTestCase):
  def setup_method(self):
    self.CP = car.CarParams(pcmCruise=True)
    self.helper = VCruiseHelper(self.CP, custom.CarParamsSP(pcmCruiseSpeed=False))
    self.CS_IC = CarStateIC()

  def _lp(self, available=True, long_active=False, event=0):
    lp = custom.LongitudinalPlanSP()
    lp.smartCruiseControl.longControl.available = available
    lp.smartCruiseControl.longControl.active = long_active
    lp.smartCruiseControl.longControl.eventId = event
    return lp

  def step(self, car_kph, buttons=(), enabled=True, n=1, available=True, long_active=False, event=0):
    lp = self._lp(available, long_active, event)
    for i in range(n):
      v = car_kph * CV.KPH_TO_MS
      CS = car.CarState(cruiseState={"available": True, "enabled": enabled, "speed": v, "speedCluster": v})
      CS.buttonEvents = list(buttons) if i == 0 else []
      self.helper.update_speed_limit_assist(True, lp)
      self.helper.update_v_cruise(CS, self.CS_IC, enabled=enabled, is_metric=True)
    return round(self.helper.v_cruise_kph, 1)

  def brake_and_resume(self, button=ButtonType.resumeCruise, available=True, wait=10):
    self.step(90, enabled=False, n=2, available=available)
    self.step(90, n=3, available=available)      # engaged at 90: the driver's set speed
    assert self.step(90, n=5, available=available) == 90
    self.step(60, n=5, available=available)       # ICBM lowered the car to 60 for a bend; openpilot's stays 90
    self.step(60, enabled=False, n=wait, available=available)  # the driver brakes: the ACC cancels
    self.step(60, press(button), enabled=False, available=available)
    self.step(60, press(button, False), enabled=False, available=available)
    return self.step(60, n=CAR_SYNC_FRAMES + 10, available=available)

  def test_resume_brings_back_the_drivers_set_speed(self):
    assert self.brake_and_resume() == 90

  def test_set_engages_at_the_cars_speed_as_always(self):
    assert self.brake_and_resume(ButtonType.setCruise) == 60

  def test_off_without_scc_long(self):
    assert self.brake_and_resume(available=False) == 60

  def test_forgotten_after_a_minute(self):
    assert self.brake_and_resume(wait=6100) == 60

  def test_a_driver_press_after_resume_keeps_theirs(self):
    self.brake_and_resume()
    self.step(90, enabled=False, n=2)
    self.step(90, n=3)
    self.step(60, n=5)
    self.step(60, enabled=False, n=10)
    self.step(60, press(ButtonType.resumeCruise), enabled=False)
    self.step(60, press(ButtonType.resumeCruise, False), enabled=False)
    self.step(60, n=20)
    self.step(60, press(ButtonType.decelCruise))
    self.step(50, press(ButtonType.decelCruise, False))
    assert self.step(50, n=CAR_SYNC_FRAMES + 10) == 50

  def test_plus_or_minus_while_disengaged_forgets_it(self):
    self.step(90, enabled=False, n=2)
    self.step(90, n=3)
    self.step(60, n=5)
    self.step(60, enabled=False, n=10)
    for t in (ButtonType.accelCruise, ButtonType.decelCruise):
      self.step(60, press(t), enabled=False)
      self.step(60, press(t, False), enabled=False)
    self.step(60, press(ButtonType.resumeCruise), enabled=False)
    self.step(60, press(ButtonType.resumeCruise, False), enabled=False)
    assert self.step(60, n=CAR_SYNC_FRAMES + 10) == 60

  def test_never_lowers_what_the_car_resumed(self):
    # the remembered set speed only ever brings the ceiling back up
    self.step(50, enabled=False, n=2)
    self.step(50, n=3)
    self.step(50, enabled=False, n=10)
    self.step(70, press(ButtonType.resumeCruise), enabled=False)
    self.step(70, press(ButtonType.resumeCruise, False), enabled=False)
    assert self.step(70, n=CAR_SYNC_FRAMES + 10) == 70

  def test_first_engagement_is_untouched(self):
    self.step(80, enabled=False, n=5)
    self.step(80, press(ButtonType.resumeCruise), enabled=False)
    self.step(80, press(ButtonType.resumeCruise, False), enabled=False)
    assert self.step(80, n=CAR_SYNC_FRAMES + 10) == 80
    assert not self.helper.ceiling_restore_pending

  def test_repeated_cancel_and_resume(self):
    assert self.brake_and_resume() == 90
    self.step(60, n=5)                        # lowered again for the next bend
    self.step(60, enabled=False, n=10)        # braked again
    self.step(60, press(ButtonType.resumeCruise), enabled=False)
    self.step(60, press(ButtonType.resumeCruise, False), enabled=False)
    assert self.step(60, n=CAR_SYNC_FRAMES + 10) == 90

  def test_resume_then_set_uses_the_last_button(self):
    self.step(90, enabled=False, n=2)
    self.step(90, n=3)
    self.step(60, n=5)
    self.step(60, enabled=False, n=10)
    self.step(60, press(ButtonType.resumeCruise), enabled=False)  # RES while the ACC cannot engage yet
    self.step(60, press(ButtonType.resumeCruise, False), enabled=False)
    self.step(55, press(ButtonType.setCruise), enabled=False)     # then SET at the current speed
    self.step(55, press(ButtonType.setCruise, False), enabled=False)
    assert self.step(55, n=CAR_SYNC_FRAMES + 10) == 55

  def test_main_switch_off_never_arms_it(self):
    # review finding: switching the ACC's main switch off (which clears the car's stored speed) armed the memory
    self.step(90, enabled=False, n=2)
    self.step(90, n=3)
    self.step(60, n=5)
    v = 60 * CV.KPH_TO_MS
    for _ in range(10):  # main switch off: not available
      CS = car.CarState(cruiseState={"available": False, "enabled": False, "speed": v, "speedCluster": v})
      self.helper.update_speed_limit_assist(True, self._lp())
      self.helper.update_v_cruise(CS, self.CS_IC, enabled=False, is_metric=True)
    self.step(60, enabled=False, n=5)
    self.step(60, press(ButtonType.resumeCruise), enabled=False)
    self.step(60, press(ButtonType.resumeCruise, False), enabled=False)
    assert self.step(60, n=CAR_SYNC_FRAMES + 10) == 60

  def test_a_plus_in_a_slowdown_is_for_that_slowdown(self):
    # review finding: + during an SCC-L slowdown left the bend's speed as the set speed for the rest of the drive
    self.step(80, enabled=False, n=2)
    self.step(80, n=3)
    self.step(40, n=5, long_active=True, event=3)             # SCC-L lowered the car to 40 for a bend
    self.step(40, press(ButtonType.accelCruise), long_active=True, event=3)
    self.step(50, press(ButtonType.accelCruise, False), long_active=True, event=3)  # the car's rocker step
    assert self.step(50, n=CAR_SYNC_FRAMES + 10, long_active=True, event=3) == 50   # this bend: theirs
    assert self.step(50, n=5, long_active=False) == 80                              # after it: their set speed again
    # a - press keeps the driver's lower choice
    self.step(80, n=5)
    self.step(40, n=5, long_active=True, event=4)
    self.step(40, press(ButtonType.accelCruise), long_active=True, event=4)
    self.step(50, press(ButtonType.accelCruise, False), long_active=True, event=4)
    self.step(50, n=CAR_SYNC_FRAMES + 10, long_active=True, event=4)
    self.step(50, press(ButtonType.decelCruise), long_active=True, event=4)
    self.step(49, press(ButtonType.decelCruise, False), long_active=True, event=4)
    self.step(49, n=CAR_SYNC_FRAMES + 10, long_active=True, event=4)
    assert self.step(49, n=5, long_active=False) == 49

