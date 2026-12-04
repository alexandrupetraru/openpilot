"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

ICBM raising never takes selfdrived down: it is built afresh (inactive: no presses, the car's ACC keeps its set speed),
run again after ICBM_RETRY_S, and the driver is told while engaged.
"""
from types import MethodType, SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived import selfdrived as sd
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

EventNameSP = custom.OnroadEventSP.EventName


class BrokenIcbm:
  runs = 0

  def run(self, *args, **kwargs):
    BrokenIcbm.runs += 1
    raise ValueError("a bug")


class FreshIcbm:
  built = 0

  def __init__(self, CP, CP_SP):
    FreshIcbm.built += 1
    self.state, self.cruise_button = 0, 0

  def run(self, *args, **kwargs):
    pass


def fake_selfdrived(enabled=True):
  sm = {'carControl': SimpleNamespace(), 'longitudinalPlanSP': SimpleNamespace(),
        'controlsState': SimpleNamespace(forceDecel=False)}
  s = SimpleNamespace(icbm=BrokenIcbm(), CP=None, CP_SP=None, sm=sm, is_metric=True, enabled=enabled, events_sp=EventsSP(),
                      jetlink_events=SimpleNamespace(link_lost=False), icbm_retry_frames=0, icbm_fault_frames=0,
                      sp_failure_log_t={})
  s._log_sp_failure = MethodType(sd.SelfdriveD._log_sp_failure, s)
  return s


class TestSelfdrivedIcbmGuard(OpenpilotTestCase):
  def setup_method(self):
    BrokenIcbm.runs = FreshIcbm.built = 0
    self.orig = sd.IntelligentCruiseButtonManagement
    sd.IntelligentCruiseButtonManagement = FreshIcbm

  def teardown_method(self):
    sd.IntelligentCruiseButtonManagement = self.orig

  def test_a_raising_icbm_is_rebuilt_not_fatal(self):
    s = fake_selfdrived()
    sd.SelfdriveD._run_icbm(s, None, True)  # never raises
    assert BrokenIcbm.runs == 1 and FreshIcbm.built == 1 and isinstance(s.icbm, FreshIcbm)
    assert EventNameSP.sccFault in s.events_sp.names

  def test_retried_after_a_second_alert_for_three(self):
    s = fake_selfdrived()
    sd.SelfdriveD._run_icbm(s, None, True)
    s.icbm = BrokenIcbm()  # still broken when it runs again
    frames = 0
    while BrokenIcbm.runs < 2 and frames < 1000:
      s.events_sp.clear()
      sd.SelfdriveD._run_icbm(s, None, True)
      frames += 1
    assert abs(frames - sd.ICBM_RETRY_S / DT_CTRL) <= 2, frames
    s.icbm = FreshIcbm(None, None)
    for _ in range(int(sd.ICBM_FAULT_ALERT_S / DT_CTRL) + 2):
      s.events_sp.clear()
      sd.SelfdriveD._run_icbm(s, None, True)
    assert EventNameSP.sccFault not in s.events_sp.names  # the alert ends once it runs cleanly

  def test_no_alert_while_disengaged(self):
    s = fake_selfdrived(enabled=False)
    sd.SelfdriveD._run_icbm(s, None, True)
    assert EventNameSP.sccFault not in s.events_sp.names
