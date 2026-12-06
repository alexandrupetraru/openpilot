"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

A stock radar ACC driven by ICBM's presses, for closed-loop tests: the car's set speed answers each press (1 km/h, or
a 10 km/h rocker step to the next multiple of 10 where it lands at or short of ICBM's target, as the VW interface
sends them), and the car's speed answers the set speed after a lag, braking in proportion to how far the set speed is
under the car's speed (as zoompilot measured on Mazda's stock ACC) and following a lead.

Fitted with long_controller's ACC constants, which it mirrors so that the controller's inversion is exact here, by
tools/scc_long/fit_acc_plant.py on the owner's drive of 2026-11-27 (city and local roads at night on snow, up to 72 km/h
engaged): this ACC brakes gently for a lowered set speed (0.7-0.9 m/s^2). A test passing on this plant shows the logic
on that measurement; refit with more drives, above all faster ones.
"""
from collections import deque
from dataclasses import dataclass

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from opendbc.sunnypilot.car.volkswagen.icbm import coarse_step_lands, set_press_landing_kph

SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState

PRESS_FRAMES = 21  # the VW interface sends a press at most every 0.2 s (icbm.py: strictly more than 20 frames)


@dataclass
class AccPlantParams:
  # fitted to the owner's drive with SCC-L's ACC constants (long_controller.py); lag + tau make its ACC_LAG
  lag: float = 0.2                     # s from a set speed change to the ACC's answer
  tau: float = 0.8                     # s, the drivetrain's first-order lag
  gap_base_kph: float = lc.ACC_GAP_BASE_KPH
  gap_kph_per_ms2: float = lc.ACC_GAP_KPH_PER_MS2
  a_dec_max: float = lc.ACC_DECEL_CAP
  coast: float = -0.05                 # m/s^2 with the set speed just under the car's speed
  k_acc: float = 0.05                  # m/s^2 per km/h of set speed over the car's speed (logged: +0.4 at 9, +0.87 at 19)
  a_acc_max: float = 0.9
  time_gap: float = 1.8                # s, the ACC's following distance
  s0: float = 4.
  min_set: int = 20
  # a down press with the set speed this far over the car's speed takes the car's speed (icbm.set_press_landing_kph)
  # instead of a step: the owner's Gen 2 from 4.5 km/h (mixed with -1 up to 7.5; this plant always snaps from 4.5, the
  # harder case for ICBM). None: every press is a step
  set_snap_gap_kph: float | None = 4.5


class StockAccPlant:
  def __init__(self, v_kph: float, set_kph: int, params: AccPlantParams | None = None, lead=None):
    """lead: None, or a function of (time, own distance) giving (distance to the lead, lead speed) or None."""
    self.p = params or AccPlantParams()
    self.v = v_kph * CV.KPH_TO_MS
    self.s = 0.
    self.a = 0.
    self.set_kph = int(set_kph)
    self.frame = 0
    self.last_press = -PRESS_FRAMES
    self.presses = self.coarse_presses = self.snaps = 0
    self.lead = lead
    self.cmd = deque([0.] * max(1, int(self.p.lag / DT_CTRL)))

  @property
  def time(self) -> float:
    return self.frame * DT_CTRL

  @property
  def v_kph(self) -> float:
    return self.v * CV.MS_TO_KPH

  def press(self, button, target_kph) -> None:
    if button == SendButtonState.none or self.frame - self.last_press < PRESS_FRAMES:
      return
    up = button in (SendButtonState.increase, SendButtonState.increaseCoarse)
    coarse = button in (SendButtonState.increaseCoarse, SendButtonState.decreaseCoarse) and \
      coarse_step_lands(self.set_kph, int(round(target_kph)), up, self.p.min_set)
    snap = round(set_press_landing_kph(self.v_kph))
    if not up and self.p.set_snap_gap_kph is not None and self.set_kph - self.v_kph >= self.p.set_snap_gap_kph and \
       snap < self.set_kph:
      self.set_kph = snap
      self.snaps += 1
    elif coarse:
      self.set_kph = (self.set_kph // 10 + 1) * 10 if up else ((self.set_kph - 1) // 10) * 10
      self.coarse_presses += 1
    else:
      self.set_kph += 1 if up else -1
    self.set_kph = max(self.set_kph, self.p.min_set)
    self.presses += 1
    self.last_press = self.frame

  def accel_command(self) -> float:
    gap_kph = self.set_kph - self.v_kph
    if gap_kph >= 0:
      a = min(self.p.k_acc * gap_kph, self.p.a_acc_max)
    elif -gap_kph <= self.p.gap_base_kph:
      a = self.p.coast
    else:
      a = -min((-gap_kph - self.p.gap_base_kph) / self.p.gap_kph_per_ms2, self.p.a_dec_max)
    if self.lead is not None:
      lead = self.lead(self.time, self.s)
      if lead is not None:
        d, v_lead = lead
        a_lead = 0.3 * (d - (self.p.s0 + self.p.time_gap * self.v)) + 0.8 * (v_lead - self.v)
        a = min(a, max(a_lead, -3.5))
    return a

  def step(self, button=SendButtonState.none, target_kph: float = 0.) -> None:
    self.frame += 1
    self.press(button, target_kph)
    self.cmd.append(self.accel_command())
    a_cmd = self.cmd.popleft()
    self.a += (a_cmd - self.a) * min(1., DT_CTRL / self.p.tau)
    self.v = max(0., self.v + self.a * DT_CTRL)
    self.s += self.v * DT_CTRL
