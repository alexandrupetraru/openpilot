"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs, apply_hysteresis
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import down_press_waits, get_minimum_set_speed
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.cruise_ext import CRUISE_BUTTON_TIMER, update_manual_button_timers, CAR_SYNC_FRAMES, V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import profile_for

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
State = custom.IntelligentCruiseButtonManagement.IntelligentCruiseButtonManagementState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState

ButtonType = car.CarState.ButtonEvent.Type
DRIVER_CRUISE_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise, ButtonType.resumeCruise)
# After the driver touches the stalk the car applies its own step and openpilot adopts the result
# (see VCruiseHelperSP.sync_v_cruise_with_car); ICBM stays quiet for the same window so it never fights that.
DRIVER_ADJUST_FRAMES = CAR_SYNC_FRAMES

# Never press below walking speed: on VW the '+' press is RESUME, which makes an ACC that is holding at a stop
# drive off. The car's own standstill flag is not reliable on every platform, so gate on speed as well.
STANDSTILL_SPEED = 2.0  # m/s, ~7 km/h
# Hold mode: wait before raising the set speed back up after a limiter clears, so a curve / limit that flickers
# for a second does not turn into a burst of -/+ presses. Lowering is never delayed. 1.5 s: replayed closed loop on
# 113 min of the owner's drives it cut the pick-up waiting by 10 s with no more flicker bursts than 2.0 s (1.0 s
# doubled them)
RESTORE_DELAY_FRAMES = int(1.5 / DT_CTRL)
# The wait counts from the last lowering demand (the target under the car's set speed) or the last real drop of the
# target: at least this far (display units) under its peak since. Not from the moment the set speed catches up with a
# target that is still rising: leaving a curve the target rises in small steps, and a wait at every step held the car
# under a target it had already been allowed to follow (logged: a quarter of every pick-up spent waiting).
RESTORE_DROP_TOLERANCE = 2

# SCC-L only (longitudinalPlanSP.smartCruiseControl.longControl.available): no 10 km/h rocker steps for this long
# after the distance button, whose open menu can turn a rocker tap into a gap change. SET / RES presses carry on as
# ICBM always has, so a slowdown is never held up by it.
GAP_ADJUST_FRAMES = int(3.0 / DT_CTRL)
# SCC-L only: never raise on a plan older than this (plannerd publishes at 20 Hz)
PLAN_STALE_FRAMES = int(0.5 / DT_CTRL)

ALLOWED_SPEED_THRESHOLD = 1.8  # m/s, ~4 MPH
HYST_GAP = 0.0  # currently disabled; TODO-SP: might need to be brand-specific
INACTIVE_TIMER = 0.4


SEND_BUTTONS = {
  State.increasing: SendButtonState.increase,
  State.decreasing: SendButtonState.decrease,
}
# SCC-L fast steps: the same presses, with 10 km/h steps allowed; the car interface picks a step per press, one that
# lands at or short of the target
SEND_BUTTONS_COARSE = {
  State.increasing: SendButtonState.increaseCoarse,
  State.decreasing: SendButtonState.decreaseCoarse,
}


class IntelligentCruiseButtonManagement:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None):
    self.CP = CP
    self.CP_SP = CP_SP
    self.params = params or Params()
    # Hold Set Speed: track the driver's set speed lowered only by the limiters (SCC / SLA), instead of the
    # planner's MPC speed. Fewer button presses, the stock ACC keeps its own acceleration and lead following,
    # and the car is never asked for more than the driver set.
    self.hold_set_speed = True
    self.driver_adjust_frames = 0
    self.raise_frames = 0
    self.v_target_peak = 0  # the highest target since the last drop, for RESTORE_DROP_TOLERANCE
    # set by selfdrived for the seconds after the Jetlink big model is lost while in control: lower, never raise
    self.raise_hold = False
    # SCC-L (the driving model lowers the set speed): its rules here apply only while the planner says it runs
    self.long_available = False
    self.long_coarse = False
    self.long_veto_event = None  # the SCC-L slowdown the driver overrode with + / RES: ignored until a new one
    self.gap_adjust_frames = 0
    self.plan_fresh = True
    self.restore_delay_frames = RESTORE_DELAY_FRAMES  # SCC-L: the Driving Personality's
    self.overriding = False
    self.down_wait = False
    self.read_params()

    self.v_target = 0
    self.v_cruise_cluster = 0
    self.v_cruise_min = 0
    self.cruise_button = SendButtonState.none
    self.state = State.inactive
    self.pre_active_timer = 0

    self.is_ready = False
    self.is_ready_prev = False
    self.v_target_ms_last = 0.0
    self.is_metric = False

    self.cruise_button_timers = CRUISE_BUTTON_TIMER.copy()  # module-level dict; must not be aliased

  def read_params(self) -> None:
    self.hold_set_speed = bool(self.params.get("IcbmHoldSetSpeed", return_default=True))

  def limiter_target_ms(self, CS: car.CarState, LP_SP: custom.LongitudinalPlanSP, force_decel: bool) -> float:
    # Same selection as LongitudinalPlannerSP.update_targets (min of set speed and limiter outputs), without the MPC.
    if force_decel:
      return 0.
    if not (0 < CS.vCruise < V_CRUISE_UNSET):
      return CS.cruiseState.speedCluster  # nothing valid to track: hold whatever the car has
    scc = LP_SP.smartCruiseControl
    # inactive limiters publish the V_CRUISE_UNSET sentinel; a 0 (message not received yet) must never pull the set speed down
    long_target = 0. if self.long_vetoed(scc.longControl) else scc.longControl.vTarget
    limits = [v for v in (scc.vision.vTarget, scc.map.vTarget, LP_SP.speedLimit.assist.vTarget, long_target) if v > 0]
    return min([min(CS.vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS] + limits)

  def long_vetoed(self, long) -> bool:
    return self.long_veto_event is not None and long.active and long.eventId == self.long_veto_event

  def update_long(self, CS: car.CarState, LP_SP: custom.LongitudinalPlanSP) -> None:
    """SCC-L's rules: the driver's + / RES during an SCC-L slowdown drops it until a new one starts; the distance
    button pauses ICBM for GAP_ADJUST_FRAMES."""
    long = LP_SP.smartCruiseControl.longControl
    self.long_available = bool(long.available)
    self.restore_delay_frames = int(profile_for(long.profile).restore_delay_s / DT_CTRL) if self.long_available else RESTORE_DELAY_FRAMES
    if not self.long_available:
      self.long_coarse = False
      self.long_veto_event = None
      self.gap_adjust_frames = 0
      return
    if self.long_veto_event is not None and not self.long_vetoed(long):
      self.long_veto_event = None
    for b in CS.buttonEvents:
      if b.type == ButtonType.gapAdjustCruise:
        self.gap_adjust_frames = GAP_ADJUST_FRAMES
      elif b.pressed and b.type in (ButtonType.accelCruise, ButtonType.resumeCruise) and long.active:
        self.long_veto_event = long.eventId
    if self.gap_adjust_frames > 0 and not any(b.type == ButtonType.gapAdjustCruise for b in CS.buttonEvents):
      self.gap_adjust_frames -= 1
    self.long_coarse = bool(long.coarseSteps) and self.is_metric and self.CP.brand == "volkswagen" and self.gap_adjust_frames == 0

  @property
  def restore_allowed(self) -> bool:
    if self.raise_hold:
      return False
    if self.long_available and not self.plan_fresh:
      return False
    return not self.hold_set_speed or self.raise_frames >= self.restore_delay_frames

  @property
  def v_cruise_equal(self) -> bool:
    return self.v_target == self.v_cruise_cluster

  def update_calculations(self, CS: car.CarState, LP_SP: custom.LongitudinalPlanSP, force_decel: bool = False) -> None:
    speed_conv = CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH
    ms_conv = CV.KPH_TO_MS if self.is_metric else CV.MPH_TO_MS

    v_target_ms = self.limiter_target_ms(CS, LP_SP, force_decel) if self.hold_set_speed else LP_SP.vTarget
    self.v_target_ms_last = apply_hysteresis(v_target_ms, self.v_target_ms_last, HYST_GAP * ms_conv)

    self.v_target = round(self.v_target_ms_last * speed_conv)
    self.v_cruise_min = get_minimum_set_speed(self.is_metric, self.CP)
    self.update_restore_timer()
    self.v_cruise_cluster = round(CS.cruiseState.speedCluster * speed_conv)
    # a down press far over the car's speed takes the car's speed on some cars: never press under the target that way
    self.down_wait = down_press_waits(self.CP, CS.cruiseState.speedCluster, self.v_target * ms_conv, CS.vEgo)

  def update_restore_timer(self) -> None:
    """raise_frames: how long a raise has been wanted since the last lowering demand or drop of the target. Caught up
    with the target, it holds its count, so the next step of a rising target is followed without a new wait."""
    dropped = self.v_target <= self.v_target_peak - RESTORE_DROP_TOLERANCE
    self.v_target_peak = self.v_target if dropped else max(self.v_target_peak, self.v_target)
    # SCC-L: never counting toward a raise while the driver is on the accelerator (the slowdown is looked at again
    # when they let go, and must not find the set speed already on its way back up)
    if dropped or self.v_target < self.v_cruise_cluster or (self.long_available and self.overriding):
      self.raise_frames = 0
    elif self.v_target > self.v_cruise_cluster:
      self.raise_frames += 1

  def update_state_machine(self) -> custom.IntelligentCruiseButtonManagement.SendButtonState:
    self.pre_active_timer = max(0, self.pre_active_timer - 1)

    # HOLDING, ACCELERATING, DECELERATING, PRE_ACTIVE
    if self.state != State.inactive:
      if not self.is_ready:
        self.state = State.inactive

      else:
        # PRE_ACTIVE
        if self.state == State.preActive:
          if self.pre_active_timer <= 0:
            if self.v_cruise_equal:
              self.state = State.holding

            elif self.v_target > self.v_cruise_cluster and self.restore_allowed:
              self.state = State.increasing

            elif self.v_target < self.v_cruise_cluster and self.v_cruise_cluster > self.v_cruise_min:
              self.state = State.decreasing

        # HOLDING
        elif self.state == State.holding:
          if not self.v_cruise_equal:
            self.state = State.preActive

        # ACCELERATING
        elif self.state == State.increasing:
          # a raise under way stops for a Jetlink hold, and (SCC-L) on a plan that stopped arriving
          if self.v_target <= self.v_cruise_cluster or self.raise_hold or (self.long_available and not self.plan_fresh):
            self.state = State.holding

        # DECELERATING
        elif self.state == State.decreasing:
          if self.v_target >= self.v_cruise_cluster or self.v_cruise_cluster <= self.v_cruise_min:
            self.state = State.holding

    # INACTIVE
    elif self.state == State.inactive:
      if self.is_ready and not self.is_ready_prev:
        self.pre_active_timer = int(INACTIVE_TIMER / DT_CTRL)
        self.state = State.preActive

    send_button = (SEND_BUTTONS_COARSE if self.long_coarse else SEND_BUTTONS).get(self.state, SendButtonState.none)
    if self.down_wait and send_button in (SendButtonState.decrease, SendButtonState.decreaseCoarse):
      # still decreasing, nothing sent: the press goes once the car's speed has come up to where it lands at or over
      # the target, or the target is under the car's speed (helpers.down_press_waits)
      send_button = SendButtonState.none

    return send_button

  def update_readiness(self, CS: car.CarState, CC: car.CarControl) -> None:
    update_manual_button_timers(CS, self.cruise_button_timers)

    ready = CC.enabled and not CC.cruiseControl.override and not CC.cruiseControl.cancel and not CC.cruiseControl.resume
    button_pressed = any(self.cruise_button_timers[k] > 0 for k in self.cruise_button_timers)

    if any(b.type.raw in DRIVER_CRUISE_BUTTONS for b in CS.buttonEvents):
      self.driver_adjust_frames = DRIVER_ADJUST_FRAMES
    elif self.driver_adjust_frames > 0:
      self.driver_adjust_frames -= 1

    moving = CS.vEgo >= STANDSTILL_SPEED and not CS.cruiseState.standstill

    self.is_ready = ready and moving and not button_pressed and self.driver_adjust_frames == 0

  def run(self, CS: car.CarState, CC: car.CarControl, LP_SP: custom.LongitudinalPlanSP, is_metric: bool, force_decel: bool = False,
          hold_raise: bool = False, plan_fresh: bool = True) -> None:
    if self.CP_SP.pcmCruiseSpeed:
      return

    self.is_metric = is_metric
    self.raise_hold = hold_raise
    self.plan_fresh = plan_fresh
    self.overriding = bool(CC.cruiseControl.override)
    self.update_long(CS, LP_SP)

    self.update_calculations(CS, LP_SP, force_decel)
    self.update_readiness(CS, CC)

    self.cruise_button = self.update_state_machine()

    self.is_ready_prev = self.is_ready
