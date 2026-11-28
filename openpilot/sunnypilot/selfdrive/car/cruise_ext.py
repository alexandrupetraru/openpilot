"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import numpy as np

from openpilot.cereal import custom
from opendbc.car.structs import car
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.intelligent_cruise_button_management.helpers import get_minimum_set_speed
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import ACTIVE_STATES as SLA_ACTIVE_STATES
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.helpers import compare_cluster_target

ButtonType = car.CarState.ButtonEvent.Type
SpeedLimitAssistState = custom.LongitudinalPlanSP.SpeedLimit.AssistState
SendButtonState = custom.IntelligentCruiseButtonManagement.SendButtonState

CRUISE_BUTTON_TIMER = {ButtonType.decelCruise: 0, ButtonType.accelCruise: 0,
                       ButtonType.setCruise: 0, ButtonType.resumeCruise: 0,
                       ButtonType.cancel: 0, ButtonType.mainCruise: 0}

V_CRUISE_MIN = 8
# With Intelligent Cruise Button Management the stalk is still wired to the car, which applies its own
# step logic (e.g. the VW MQB Evo rocker jumps to the next multiple of 10 km/h and SET stores the current
# speed). openpilot cannot know that delta, so for a short window after a driver button it adopts whatever
# set speed the car reports instead of guessing - otherwise ICBM would 'correct' the car back to the guess.
CAR_SYNC_FRAMES = 150  # 1.5 s at 100 Hz
ICBM_PRESS_HOLDOFF_FRAMES = 30  # after ICBM itself presses a button, the car's next change is ours, not the driver's
CAR_SYNC_PASSTHROUGH_BUTTONS = (ButtonType.setCruise, ButtonType.resumeCruise)  # accel/decel are handled in VCruiseHelper
CRUISE_BUTTON_STUCK_FRAMES = 15 * 100  # 15 s at 100 Hz; a timer that never saw its release event is dropped
# SCC-L only: after the ACC cancels (the driver braked), RES within this long brings back the driver's set speed
# from before the cancel, not the one ICBM had lowered the car to
CEILING_MEMORY_FRAMES = 60 * 100
CEILING_DRIVER_BUTTONS = (ButtonType.accelCruise, ButtonType.decelCruise, ButtonType.setCruise)
V_CRUISE_MAX = 145
V_CRUISE_UNSET = 255


def update_manual_button_timers(CS: car.CarState, button_timers: dict[car.CarState.ButtonEvent.Type, int]) -> None:
  # increment timer for buttons still pressed
  for k in button_timers:
    if button_timers[k] > 0:
      button_timers[k] += 1
      if button_timers[k] > CRUISE_BUTTON_STUCK_FRAMES:
        button_timers[k] = 0  # missed release: stop reporting the button as held

  for b in CS.buttonEvents:
    if b.type.raw in button_timers:
      # Start/end timer and store current state on change of button pressed
      button_timers[b.type.raw] = 1 if b.pressed else 0


class VCruiseHelperSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> None:
    self.CP = CP
    self.CP_SP = CP_SP
    self.v_cruise_kph = V_CRUISE_UNSET
    self.v_cruise_cluster_kph = V_CRUISE_UNSET
    self.params = Params()
    self.v_cruise_min = 0
    self.enabled_prev = False

    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

    self.enable_button_timers = CRUISE_BUTTON_TIMER.copy()  # module-level dict; must not be aliased
    self.car_sync_frames = 0
    self.icbm_press_frames_left = 0

    # SCC-L ceiling memory (longitudinalPlanSP.smartCruiseControl.longControl.available)
    self.scc_long_available = False
    self.ceiling_memory_kph = 0.
    self.ceiling_memory_frames = 0
    self.ceiling_restore_pending = False
    self.ceiling_enabled_prev = False
    self.ceiling_last_enable_button = None
    # SCC-L: the driver's + / RES during an SCC-L slowdown is for that slowdown: the set speed from before comes back
    # once it is over (otherwise the bend's speed would stay the set speed for the rest of the drive)
    self.scc_long_active = False
    self.scc_long_event = 0
    self.press_restore = None  # (set speed before the press, SCC-L event it was pressed in)

    # Speed Limit Assist
    self.sla_state = SpeedLimitAssistState.disabled
    self.prev_sla_state = SpeedLimitAssistState.disabled
    self.has_speed_limit = False
    self.speed_limit_final_last = 0.
    self.speed_limit_final_last_kph = 0.
    self.prev_speed_limit_final_last_kph = 0.
    self.req_plus = False
    self.req_minus = False

  def read_custom_set_speed_params(self) -> None:
    self.custom_acc_enabled = self.params.get_bool("CustomAccIncrementsEnabled")
    self.short_increment = self.params.get("CustomAccShortPressIncrement", return_default=True)
    self.long_increment = self.params.get("CustomAccLongPressIncrement", return_default=True)

  def update_v_cruise_delta(self, long_press: bool, v_cruise_delta: float) -> tuple[bool, float]:
    if not self.custom_acc_enabled:
      v_cruise_delta = v_cruise_delta * (5 if long_press else 1)
      return long_press, v_cruise_delta

    # Apply user-specified multipliers to the base increment
    short_increment = np.clip(self.short_increment, 1, 10)
    long_increment = np.clip(self.long_increment, 1, 10)

    actual_increment = long_increment if long_press else short_increment
    round_to_nearest = actual_increment in (5, 10)
    v_cruise_delta = v_cruise_delta * actual_increment

    return round_to_nearest, v_cruise_delta

  def get_minimum_set_speed(self, is_metric: bool) -> None:
    if self.CP_SP.pcmCruiseSpeed:
      self.v_cruise_min = V_CRUISE_MIN
      return

    self.v_cruise_min = get_minimum_set_speed(is_metric, self.CP)

  def update_enabled_state(self, CS: car.CarState, enabled: bool) -> bool:
    # special enabled state for non pcmCruiseSpeed, unchanged for non pcmCruise
    if not self.CP_SP.pcmCruiseSpeed:
      update_manual_button_timers(CS, self.enable_button_timers)
      button_pressed = any(self.enable_button_timers[k] > 0 for k in self.enable_button_timers)

      if enabled and not self.enabled_prev:
        self.enabled_prev = not button_pressed
        enabled = False
      elif not enabled:
        self.enabled_prev = enabled

      return enabled and self.enabled_prev

    return enabled

  @property
  def icbm_active(self) -> bool:
    # stock cruise owns the set speed, openpilot only nudges it through the buttons
    return bool(self.CP.pcmCruise and not self.CP_SP.pcmCruiseSpeed)

  def start_car_sync(self) -> None:
    self.car_sync_frames = CAR_SYNC_FRAMES

  def note_driver_buttons(self, CS: car.CarState) -> None:
    # SET / RESUME are not cruise-speed buttons for openpilot, but on the car they still move the set speed
    if any(b.type.raw in CAR_SYNC_PASSTHROUGH_BUTTONS for b in CS.buttonEvents):
      self.start_car_sync()

  def note_icbm_press(self, icbm_send_button) -> None:
    raw = getattr(icbm_send_button, "raw", icbm_send_button)
    if raw not in (None, 0, SendButtonState.none):
      self.icbm_press_frames_left = ICBM_PRESS_HOLDOFF_FRAMES

  def sync_v_cruise_with_car(self, CS: car.CarState, icbm_send_button=None) -> None:
    self.note_icbm_press(icbm_send_button)
    if self.icbm_press_frames_left > 0:
      self.icbm_press_frames_left -= 1
    if self.car_sync_frames <= 0:
      return
    self.car_sync_frames -= 1
    if self.icbm_press_frames_left > 0:
      return  # the car is reacting to our own press; adopting it would drift the set speed the driver chose
    car_kph = CS.cruiseState.speed * CV.MS_TO_KPH
    if car_kph > 0 and abs(car_kph - self.v_cruise_kph) >= 0.5:
      self.v_cruise_kph = float(np.clip(round(car_kph, 1), V_CRUISE_MIN, V_CRUISE_MAX))

  def update_ceiling_memory(self, CS: car.CarState, enabled: bool) -> None:
    """SCC-L only, every frame before the set speed is updated. Braking cancels the ACC; while disengaged openpilot's
    set speed mirrors the car's, which ICBM had lowered for the slowdown, and RES resumes that. Remember the driver's
    set speed at the cancel (before this frame mirrors the car); a RES within CEILING_MEMORY_FRAMES brings it back
    (apply_ceiling_memory) once the car's own resume has been adopted. SET engages at the current speed as always, and
    any + / - / SET after the RES keeps the driver's choice. SCC-L and Speed Limit Assist still cap what ICBM does."""
    if not (self.icbm_active and self.scc_long_available):
      self.ceiling_memory_frames = 0
      self.ceiling_restore_pending = False
      self.ceiling_enabled_prev = enabled
      self.press_restore = None
      return
    if not enabled:
      self.press_restore = None

    if enabled:
      for b in CS.buttonEvents:
        if b.pressed and b.type.raw in (ButtonType.accelCruise, ButtonType.resumeCruise) and self.scc_long_active and \
           self.press_restore is None and self.v_cruise_initialized:
          self.press_restore = (self.v_cruise_kph, self.scc_long_event)
        elif b.pressed and b.type.raw in (ButtonType.decelCruise, ButtonType.setCruise):
          self.press_restore = None  # the driver chose a lower set speed: theirs

    # armed by a cancel with the main switch on (braking); switching the ACC off clears the car's stored speed too
    if self.ceiling_enabled_prev and not enabled and CS.cruiseState.available:
      if self.v_cruise_initialized and self.v_cruise_kph > 0:
        self.ceiling_memory_kph = self.v_cruise_kph
        self.ceiling_memory_frames = CEILING_MEMORY_FRAMES
      self.ceiling_last_enable_button = None
    elif not enabled:
      self.ceiling_memory_frames = max(0, self.ceiling_memory_frames - 1)
      for b in CS.buttonEvents:
        if b.pressed and b.type.raw in (ButtonType.resumeCruise, ButtonType.setCruise):
          self.ceiling_last_enable_button = b.type.raw
        elif b.pressed and b.type.raw in (ButtonType.accelCruise, ButtonType.decelCruise):
          self.ceiling_memory_frames = 0  # the driver touched the speed while disengaged: theirs, not the memory

    if enabled and not self.ceiling_enabled_prev:
      self.ceiling_restore_pending = self.ceiling_memory_frames > 0 and self.ceiling_last_enable_button == ButtonType.resumeCruise
      self.ceiling_memory_frames = 0
    elif self.ceiling_restore_pending and (not enabled or any(b.type.raw in CEILING_DRIVER_BUTTONS for b in CS.buttonEvents)):
      self.ceiling_restore_pending = False
    self.ceiling_enabled_prev = enabled

  def apply_ceiling_memory(self) -> None:
    """In the engaged branch after car sync: the remembered set speed comes back once the car's resume is adopted, and
    the set speed from before a + / RES in an SCC-L slowdown once that slowdown is over."""
    if self.press_restore is not None and self.car_sync_frames <= 0:
      before, event = self.press_restore
      if not self.scc_long_active or self.scc_long_event != event:
        if before > self.v_cruise_kph:
          self.v_cruise_kph = float(np.clip(before, self.v_cruise_min, V_CRUISE_MAX))
        self.press_restore = None
    if self.ceiling_restore_pending and self.car_sync_frames <= 0:
      if self.ceiling_memory_kph > self.v_cruise_kph:
        self.v_cruise_kph = float(np.clip(self.ceiling_memory_kph, self.v_cruise_min, V_CRUISE_MAX))
      self.ceiling_restore_pending = False

  def update_speed_limit_assist(self, is_metric, LP_SP: custom.LongitudinalPlanSP) -> None:
    long = LP_SP.smartCruiseControl.longControl
    self.scc_long_available = bool(long.available)
    self.scc_long_active = bool(long.available and long.active)
    self.scc_long_event = int(long.eventId)
    resolver = LP_SP.speedLimit.resolver
    self.has_speed_limit = resolver.speedLimitValid or resolver.speedLimitLastValid
    self.speed_limit_final_last = LP_SP.speedLimit.resolver.speedLimitFinalLast
    self.speed_limit_final_last_kph = self.speed_limit_final_last * CV.MS_TO_KPH
    self.sla_state = LP_SP.speedLimit.assist.state
    self.req_plus, self.req_minus = compare_cluster_target(self.v_cruise_cluster_kph * CV.KPH_TO_MS,
                                                           self.speed_limit_final_last, is_metric)

  @property
  def update_speed_limit_final_last_changed(self) -> bool:
    return self.has_speed_limit and bool(self.speed_limit_final_last_kph != self.prev_speed_limit_final_last_kph)

  def update_speed_limit_assist_pre_active_confirmed(self, button_type: car.CarState.ButtonEvent.Type) -> bool:
    if self.sla_state == SpeedLimitAssistState.preActive or self.prev_sla_state == SpeedLimitAssistState.preActive:
      if button_type == ButtonType.decelCruise and self.req_minus:
        return True
      if button_type == ButtonType.accelCruise and self.req_plus:
        return True

    return False

  def update_speed_limit_assist_v_cruise_non_pcm(self) -> None:
    if self.icbm_active:
      pass  # the limit is a cap applied by the button manager; the driver's set speed stays the ceiling
    elif self.sla_state in SLA_ACTIVE_STATES and (self.prev_sla_state not in SLA_ACTIVE_STATES or
                                                  self.update_speed_limit_final_last_changed):
      self.v_cruise_kph = np.clip(round(self.speed_limit_final_last_kph, 1), self.v_cruise_min, V_CRUISE_MAX)

    self.prev_sla_state = self.sla_state
    self.prev_speed_limit_final_last_kph = self.speed_limit_final_last_kph
