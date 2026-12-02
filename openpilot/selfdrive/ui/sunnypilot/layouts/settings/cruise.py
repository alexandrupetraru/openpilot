"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from enum import IntEnum

from openpilot.selfdrive.ui.sunnypilot.layouts.settings.cruise_sub_layouts.speed_limit_settings import SpeedLimitSettingsLayout
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp, option_item_sp, simple_button_item_sp
from openpilot.system.ui.widgets import Widget
from openpilot.system.ui.widgets.scroller_tici import Scroller


class PanelType(IntEnum):
  CRUISE = 0
  SLA = 1


ICBM_DESC = tr_noop("When enabled, sunnypilot will attempt to manage the built-in cruise control buttons " +
                    "by emulating button presses for limited longitudinal control.")
ICMB_UNAVAILABLE = tr_noop("Intelligent Cruise Button Management is currently unavailable on this platform.")
ICMB_UNAVAILABLE_LONG_AVAILABLE = tr_noop("Disable the sunnypilot Longitudinal Control (alpha) toggle to allow Intelligent Cruise Button Management.")
ICMB_UNAVAILABLE_LONG_UNAVAILABLE = tr_noop("sunnypilot Longitudinal Control is the default longitudinal control for this platform.")

ACC_ENABLED_DESCRIPTION = tr_noop("Enable custom Short & Long press increments for cruise speed increase/decrease.")
ACC_NOLONG_DESCRIPTION = tr_noop("This feature can only be used with sunnypilot longitudinal control enabled.")
ACC_PCMCRUISE_DISABLED_DESCRIPTION = tr_noop("This feature is not supported on this platform due to vehicle limitations.")
ONROAD_ONLY_DESCRIPTION = tr_noop("Start the vehicle to check vehicle compatibility.")

SCC_L_DESC = tr_noop("The driving model sets the speed: ICBM lowers the car's set speed for bends, slowdowns and stops " +
                     "the model plans ahead, and raises it back to your set speed (and the speed limit with its offset) " +
                     "after. Cars ahead stay with the car's own radar ACC. Replaces Smart Cruise Control - Vision; " +
                     "Smart Cruise Control - Map can stay on for bends beyond the camera's range. The car cannot stop " +
                     "by itself: you brake for stops. Needs ICBM: Hold Set Speed.")
SCC_L_HOLD_REQUIRED = tr_noop("Turn on ICBM: Hold Set Speed to use SCC-L.")
SCC_L_COARSE_DESC = tr_noop("Big speed changes in 10 km/h steps of the stalk's rocker, then 1 km/h presses to land exactly " +
                            "(never past the target). Turn on only after the supervised on-car test in the Tiguan notes.")
SCC_L_CREST_DESC = tr_noop("A bend both maps show (OpenStreetMap and the car's own) is not cancelled by the camera before " +
                           "the camera can see it, as over a hill crest: the slowdown for it carries on. If both maps are " +
                           "wrong about a bend, the car slows more for it before the camera rules it out (in testing 100 to " +
                           "45 km/h instead of 52). Needs Smart Cruise Control - Map.")
SCC_V_REPLACED_DESC = tr_noop("Replaced by SCC-L while SCC-L is on.")


class CruiseLayout(Widget):
  def __init__(self):
    super().__init__()
    self._current_panel = PanelType.CRUISE
    self._speed_limit_layout = SpeedLimitSettingsLayout(lambda: self._set_current_panel(PanelType.CRUISE))

    items = self._initialize_items()
    self._scroller = Scroller(items, line_separator=True, spacing=0)

  def _initialize_items(self):

    self.icbm_toggle = toggle_item_sp(
      title=tr("Intelligent Cruise Button Management (ICBM) (Alpha)"),
      description="",
      param="IntelligentCruiseButtonManagement")

    self.icbm_hold_toggle = toggle_item_sp(
      title=tr("ICBM: Hold Set Speed"),
      description=tr("Keep the cruise set speed you selected and lower it only for Smart Cruise Control or Speed Limit Assist. " +
                     "When off, ICBM follows sunnypilot's planned speed instead (its acceleration profile and vision lead following)."),
      param="IcbmHoldSetSpeed")

    self.scc_v_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Vision"),
      description=tr("Use vision path predictions to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlVision")

    self.scc_m_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Map"),
      description=tr("Use map data to estimate the appropriate speed to drive through turns ahead."),
      param="SmartCruiseControlMap")

    self.scc_l_toggle = toggle_item_sp(
      title=tr("Smart Cruise Control - Model (SCC-L)"),
      description=tr(SCC_L_DESC),
      param="SmartCruiseControlLong")

    self.scc_l_coarse_toggle = toggle_item_sp(
      title=tr("SCC-L: Fast Steps (10 km/h)"),
      description=tr(SCC_L_COARSE_DESC),
      param="SccLongCoarseSteps")

    self.scc_l_crest_toggle = toggle_item_sp(
      title=tr("SCC-L: Keep Map Bends Over Crests"),
      description=tr(SCC_L_CREST_DESC),
      param="SccLongCrestBothMaps")

    self.accel_boost_toggle = toggle_item_sp(
      title=tr("Acceleration Boost"),
      description=tr("Adds a small push on top of sunnypilot's own acceleration, stronger in Aggressive and gentler in Relaxed. " +
                     "Eases off in curves and when sunnypilot slows or stops. Never goes past your set speed, and lead-car following still comes first."),
      param="AccelBoostSP")

    self.custom_acc_toggle = toggle_item_sp(
      title=tr("Custom ACC Speed Increments"),
      description="",
      param="CustomAccIncrementsEnabled",
      callback=self._on_custom_acc_toggle)

    self.custom_acc_short_increment = option_item_sp(
      title=tr("Short Press Increment"),
      param="CustomAccShortPressIncrement",
      min_value=1, max_value=10, value_change_step=1,
      inline=True)

    self.custom_acc_long_increment = option_item_sp(
      title=tr("Long Press Increment"),
      param="CustomAccLongPressIncrement",
      value_map={1: 1, 2: 5, 3: 10},
      min_value=1, max_value=3, value_change_step=1,
      inline=True)

    self.sla_settings_button = simple_button_item_sp(
      button_text=lambda: tr("Speed Limit"),
      button_width=800,
      callback=lambda: self._set_current_panel(PanelType.SLA)
    )

    items = [
      self.icbm_toggle,
      self.icbm_hold_toggle,
      self.scc_v_toggle,
      self.scc_m_toggle,
      self.scc_l_toggle,
      self.scc_l_coarse_toggle,
      self.scc_l_crest_toggle,
      self.accel_boost_toggle,
      self.custom_acc_toggle,
      self.custom_acc_short_increment,
      self.custom_acc_long_increment,
      self.sla_settings_button,
    ]
    return items

  def _render(self, rect):
    if self._current_panel == PanelType.SLA:
      self._speed_limit_layout.render(rect)
    else:
      self._scroller.render(rect)

  def show_event(self):
    self._set_current_panel(PanelType.CRUISE)
    self._scroller.show_event()
    self.icbm_toggle.show_description(True)
    self.custom_acc_toggle.show_description(True)

  def _set_current_panel(self, panel: PanelType):
    self._current_panel = panel
    if panel == PanelType.SLA:
      self._speed_limit_layout.show_event()

  def _update_state(self):
    super()._update_state()

    if ui_state.CP is not None and ui_state.CP_SP is not None:
      has_icbm = ui_state.has_icbm
      has_long = ui_state.has_longitudinal_control

      if ui_state.CP_SP.intelligentCruiseButtonManagementAvailable and not has_long:
        self.icbm_toggle.action_item.set_enabled(ui_state.is_offroad())
        self.icbm_hold_toggle.action_item.set_enabled(ui_state.is_offroad())
        self.icbm_toggle.set_description(tr(ICBM_DESC))
      else:
        ui_state.params.remove("IntelligentCruiseButtonManagement")
        self.icbm_toggle.action_item.set_enabled(False)
        self.icbm_hold_toggle.action_item.set_enabled(False)

        long_desc = ICMB_UNAVAILABLE
        if has_long:
          if ui_state.CP.alphaLongitudinalAvailable:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_AVAILABLE
          else:
            long_desc += " " + ICMB_UNAVAILABLE_LONG_UNAVAILABLE

        new_desc = "<b>" + tr(long_desc) + "</b>\n\n" + tr(ICBM_DESC)
        if self.icbm_toggle.description != new_desc:
          self.icbm_toggle.set_description(new_desc)
          self.icbm_toggle.show_description(True)

      self.accel_boost_toggle.action_item.set_enabled(has_long)

      if has_long or has_icbm:
        self.custom_acc_toggle.action_item.set_enabled(((has_long and not ui_state.CP.pcmCruise) or has_icbm) and ui_state.is_offroad())
        # SCC-L runs only with Hold Set Speed: only then is vision replaced
        scc_l_on = has_icbm and self.scc_l_toggle.action_item.get_state() and self.icbm_hold_toggle.action_item.get_state()
        self.scc_v_toggle.action_item.set_enabled(not scc_l_on)
        self.scc_m_toggle.action_item.set_enabled(True)
        scc_v_desc = tr(SCC_V_REPLACED_DESC) if scc_l_on else tr("Use vision path predictions to estimate the appropriate speed to drive through turns ahead.")
        if self.scc_v_toggle.description != scc_v_desc:
          self.scc_v_toggle.set_description(scc_v_desc)
      else:
        ui_state.params.remove("CustomAccIncrementsEnabled")
        ui_state.params.remove("SmartCruiseControlVision")
        ui_state.params.remove("SmartCruiseControlMap")
        self.custom_acc_toggle.action_item.set_enabled(False)
        self.scc_v_toggle.action_item.set_enabled(False)
        self.scc_m_toggle.action_item.set_enabled(False)

    else:
      has_icbm = has_long = False
      self.icbm_toggle.action_item.set_enabled(False)
      self.accel_boost_toggle.action_item.set_enabled(False)
      self.icbm_toggle.set_description(tr(ONROAD_ONLY_DESCRIPTION))

    self._update_scc_l(has_icbm, has_long)

    show_custom_acc_desc = False

    if ui_state.is_offroad():
      new_custom_acc_desc = tr(ONROAD_ONLY_DESCRIPTION)
      show_custom_acc_desc = True
    else:
      if has_long or has_icbm:
        if has_long and ui_state.CP.pcmCruise:
          new_custom_acc_desc = tr(ACC_PCMCRUISE_DISABLED_DESCRIPTION)
          show_custom_acc_desc = True
        else:
          new_custom_acc_desc = tr(ACC_ENABLED_DESCRIPTION)
      else:
        new_custom_acc_desc = tr(ACC_NOLONG_DESCRIPTION)
        show_custom_acc_desc = True
        self.custom_acc_toggle.action_item.set_state(False)

    if self.custom_acc_toggle.description != new_custom_acc_desc:
      self.custom_acc_toggle.set_description(new_custom_acc_desc)
      if show_custom_acc_desc:
        self.custom_acc_toggle.show_description(True)

    self._on_custom_acc_toggle(self.custom_acc_toggle.action_item.get_state())

  def _update_scc_l(self, has_icbm: bool, has_long: bool) -> None:
    """SCC-L: stock ACC + ICBM only, offroad only, with Hold Set Speed; fast steps only on a VW."""
    icbm_car = ui_state.CP_SP is not None and ui_state.CP_SP.intelligentCruiseButtonManagementAvailable and not has_long
    self.scc_l_toggle.set_visible(icbm_car)
    if not icbm_car:
      self.scc_l_coarse_toggle.set_visible(False)
      self.scc_l_crest_toggle.set_visible(False)
      return
    hold = self.icbm_hold_toggle.action_item.get_state()
    # needs Hold to turn on; can always be turned off
    self.scc_l_toggle.action_item.set_enabled(has_icbm and (hold or self.scc_l_toggle.action_item.get_state()) and ui_state.is_offroad())
    desc = tr(SCC_L_DESC) if hold else "<b>" + tr(SCC_L_HOLD_REQUIRED) + "</b>\n\n" + tr(SCC_L_DESC)
    if self.scc_l_toggle.description != desc:
      self.scc_l_toggle.set_description(desc)
    vw = ui_state.CP is not None and ui_state.CP.brand == "volkswagen"
    self.scc_l_coarse_toggle.set_visible(vw and self.scc_l_toggle.action_item.get_state())
    self.scc_l_coarse_toggle.action_item.set_enabled(ui_state.is_offroad())
    # the car's own map (the second of the two maps) is a VW's
    self.scc_l_crest_toggle.set_visible(vw and self.scc_l_toggle.action_item.get_state())
    self.scc_l_crest_toggle.action_item.set_enabled(ui_state.is_offroad())

  def _on_custom_acc_toggle(self, state):
    self.custom_acc_short_increment.set_visible(state)
    self.custom_acc_long_increment.set_visible(state)
    self.custom_acc_short_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
    self.custom_acc_long_increment.action_item.set_enabled(self.custom_acc_toggle.action_item.enabled)
