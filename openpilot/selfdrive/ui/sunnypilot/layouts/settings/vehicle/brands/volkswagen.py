"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.selfdrive.ui.sunnypilot.layouts.settings.vehicle.brands.base import BrandSettings
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.sunnypilot.widgets.list_view import toggle_item_sp
from opendbc.car.volkswagen.values import CAR, VolkswagenFlags


class VolkswagenSettings(BrandSettings):
  def __init__(self):
    super().__init__()
    self.has_gateway_harness = False
    self.gateway_harness_toggle = toggle_item_sp(tr("Harness at the Gateway (J533)"), "", param="VolkswagenGatewayHarness",
                                                 callback=self._on_toggle_changed)
    self.items = [self.gateway_harness_toggle]

  def _on_toggle_changed(self, _):
    self.update_settings()

  def _disabled_msg(self) -> str:
    if not self.has_gateway_harness:
      return tr("This feature is currently not available on this platform.")
    elif not ui_state.is_offroad():
      return tr("Enable \"Always Offroad\" in Device panel, or turn vehicle off to toggle.")
    return ""

  def update_settings(self):
    flags = 0
    bundle = ui_state.params.get("CarPlatformBundle")
    if bundle:
      try:
        flags = int(CAR[bundle.get("platform")].config.flags)
      except KeyError:
        flags = 0
    elif ui_state.CP is not None:
      flags = int(ui_state.CP.flags)
    self.has_gateway_harness = bool(flags & (VolkswagenFlags.MEB | VolkswagenFlags.MQB_EVO))

    desc = tr("Turn on when the harness sits at the gateway (J533), the ADAS CAN cut there: CAN0 to the gateway, CAN2 to the " +
              "radar and camera. Off for the camera harness. Openpilot longitudinal then keeps the car's radar on, with its " +
              "emergency braking. Takes effect at the next start.")
    disabled_msg = self._disabled_msg()
    self.gateway_harness_toggle.action_item.set_enabled(self.has_gateway_harness and ui_state.is_offroad())
    self.gateway_harness_toggle.set_description(f"<b>{disabled_msg}</b><br><br>{desc}" if disabled_msg else desc)
