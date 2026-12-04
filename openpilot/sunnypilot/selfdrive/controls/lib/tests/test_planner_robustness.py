"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The sunnypilot planner never takes plannerd down. On 2026-12-04 plannerd died at the first map bend of two drives and
stayed dead until the ignition was cycled: openpilot's planner hands SCC its speed as a numpy scalar once it has run
engaged (np.clip), the map bends' distances carried it, SCC-L's `active` became numpy.bool, and capnp refused it.
Now: plain numbers from every entry point, every published field coerced, a feature that raises paused with an alert
(ICBM holding the set speed) and built afresh once disengaged, plannerd skipping a bad frame and manager restarting it.
"""
import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.car_map_bends import CarMapBends
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.map_bends import MapBends, Fix
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_scc_long_wiring import SM, icbm_cp, \
  mapd_params, put_fix
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventNameSP

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class PlannerSM(SM):
  """The wiring tests' SubMaster with everything update_targets reads."""
  def __init__(self):
    super().__init__()
    for s in ('carControl', 'carStateSP', 'liveMapDataSP'):
      self.msgs[s] = messaging.new_message(s)
      self.alive[s] = self.valid[s] = True
    self.logMonoTime = dict.fromkeys(self.msgs, 0)

  def all_checks(self, service_list=None):
    return True

  def engage(self, on: bool):
    self.msgs['carControl'].carControl.enabled = on


class PM:
  def __init__(self):
    self.sent = None

  def send(self, service, msg):
    self.sent = msg.as_reader().longitudinalPlanSP


def planner_for_map_bends() -> LongitudinalPlannerSP:
  params = Params()
  params.put_bool("SmartCruiseControlLong", True, block=True)
  params.put_bool("SmartCruiseControlMap", True, block=True)
  planner = LongitudinalPlannerSP(icbm_cp(), custom.CarParamsSP(pcmCruiseSpeed=False), None)
  planner.scc.map.mem_params = mapd_params()
  return planner


def step(planner, sm, v, a=0., engaged=True, numpy=True):
  """One plannerd frame, with the speed and acceleration as openpilot's planner hands them over once engaged."""
  sm.engage(engaged)
  v_ego = np.float64(v) if numpy else v
  a_ego = np.clip(a, -3.5, 2.0) if numpy else a
  planner.update(sm)
  planner.update_targets(sm, v_ego, a_ego, 100 / 3.6)
  pm = PM()
  planner.publish_longitudinal_plan_sp(sm, pm)
  return pm.sent


class TestPlannerRobustness(OpenpilotTestCase):
  def drive_to_map_bend(self, planner, sm, numpy=True):
    """Toward the R50 bend 500 m on (test_scc_long_wiring.MAP_ROAD) at 20 m/s: SCC-L starts slowing for it."""
    v, s, sent = 20., 100., []
    sm.set(v, s, lambda x: 0., vcruise_kph=100.)
    put_fix(sm, s)
    step(planner, sm, v, engaged=False, numpy=numpy)  # the toggles are latched while disengaged
    for _ in range(400):
      sm.set(v, s, lambda x: 0., vcruise_kph=100.)
      put_fix(sm, s)
      msg = step(planner, sm, v, numpy=numpy)
      sent.append(msg)
      s += v * 0.05
      if s > 520.:
        break
    return sent

  def test_numpy_speed_into_a_map_bend_publishes(self):
    # the 2026-12-04 crash: a map bend starting SCC-L's slowdown with plannerd's numpy speed
    planner, sm = planner_for_map_bends(), PlannerSM()
    sent = self.drive_to_map_bend(planner, sm)
    long = [m.smartCruiseControl.longControl for m in sent]
    assert any(lc.active and lc.mapBend and lc.vTarget < 20. for lc in long), "SCC-L never slowed for the map bend"
    assert planner.faulted == set(), planner.faulted
    assert all(EventNameSP.sccFault not in [e.name for e in m.events] for m in sent)
    assert type(planner.scc.long.active) is bool
    assert all(type(p[0]) is float for p in planner.scc.map_pts)

  def test_numpy_speed_changes_nothing(self):
    a = [m.smartCruiseControl.longControl.vTarget for m in self.drive_to_map_bend(planner_for_map_bends(), PlannerSM())]
    b = [m.smartCruiseControl.longControl.vTarget for m in self.drive_to_map_bend(planner_for_map_bends(), PlannerSM(), numpy=False)]
    assert a == b

  def test_map_bend_sources_give_plain_floats(self):
    bends = MapBends()
    bends.set_curvatures([(46.77, 23.6 + i * 1e-4, 0.02) for i in range(20)])
    fix = Fix(46.77, 23.6, 90., 20., 3., 5., True)
    for _ in range(3):
      out = bends.ahead(fix, np.float64(20.), np.float64(0.05))
    assert out and all(type(p[0]) is float for p in out)
    car = CarMapBends()
    for _ in range(3):
      out = car.ahead(True, [100., 150.], [0.02, 0.02], np.float64(20.), np.float64(0.05))
    assert out and all(type(p[0]) is float for p in out) and type(car.odo) is float

  def test_publish_coerces_numpy_values(self):
    planner, sm = planner_for_map_bends(), PlannerSM()
    step(planner, sm, 20., engaged=False)
    step(planner, sm, 20.)
    long = planner.scc.long
    long.active, long.enabled, long.stop_ahead = np.bool_(True), np.bool_(True), np.bool_(False)
    long.output_v_target, long.event_id = np.float64(10.), np.int64(7)
    planner.output_v_target = np.float32(12.)
    pm = PM()
    planner.publish_longitudinal_plan_sp(sm, pm)
    lc = pm.sent.smartCruiseControl.longControl
    assert lc.active and lc.available and abs(lc.vTarget - 10.) < 1e-6 and lc.eventId == 7
    assert planner.faulted == set()

  def test_a_value_capnp_refuses_pauses_scc_not_plannerd(self):
    planner, sm = planner_for_map_bends(), PlannerSM()
    sm.set(20., 100., lambda x: 0., vcruise_kph=100.)
    step(planner, sm, 20., engaged=False)
    step(planner, sm, 20.)
    planner.scc.long.output_v_target = 10.
    planner.scc.long.state = object()  # nothing capnp can take
    pm = PM()
    planner.publish_longitudinal_plan_sp(sm, pm)  # never raises
    lc = pm.sent.smartCruiseControl.longControl
    assert 'scc' in planner.faulted
    assert not lc.available  # the half-filled SCC-L section was thrown away: ICBM sees no SCC-L slowdown
    # ...and holds the set speed where it is while engaged (cluster 100 km/h in PlannerSM)
    assert abs(lc.vTarget - 100 / 3.6) < 0.01

  def test_raising_feature_is_paused_alerted_and_rebuilt_once_disengaged(self):
    planner, sm = planner_for_map_bends(), PlannerSM()
    sm.set(20., 100., lambda x: 0., vcruise_kph=100.)
    step(planner, sm, 20., engaged=False)
    broken = planner.scc

    def boom(*args, **kwargs):
      raise RuntimeError("a bug")
    broken.update = boom
    for _ in range(5):
      msg = step(planner, sm, 20.)  # never raises
    assert planner.faulted == {'scc'}
    assert EventNameSP.sccFault in [e.name for e in msg.events]
    assert LongitudinalPlanSource.sccLong not in (msg.longitudinalPlanSource, )
    lc = msg.smartCruiseControl.longControl
    assert not lc.available and abs(lc.vTarget - 100 / 3.6) < 0.01  # ICBM holds the set speed, never raising it
    assert planner.scc is broken  # paused, not rebuilt, while engaged

    msg = step(planner, sm, 20., engaged=False)
    assert planner.scc is not broken and planner.faulted == set()  # built afresh once disengaged
    assert EventNameSP.sccFault not in [e.name for e in msg.events]
    for _ in range(5):
      msg = step(planner, sm, 20.)
    assert planner.faulted == set() and msg.smartCruiseControl.longControl.available

  def test_a_feature_failing_while_disengaged_is_retried_at_most_every_second(self):
    planner, sm = planner_for_map_bends(), PlannerSM()
    builds = []
    orig = planner._build

    def build(name):
      builds.append(name)
      orig(name)
      if name == 'resolver':
        planner.resolver.update = lambda *a: (_ for _ in ()).throw(RuntimeError("still broken"))
    planner._build = build
    planner.resolver.update = lambda *a: (_ for _ in ()).throw(RuntimeError("a bug"))
    for _ in range(60):  # 3 s disengaged
      step(planner, sm, 20., engaged=False)
    assert 2 <= builds.count('resolver') <= 4, builds
    assert 'resolver' in planner.faulted

  def test_every_feature_failing_still_publishes_the_plan(self):
    planner, sm = planner_for_map_bends(), PlannerSM()
    step(planner, sm, 20., engaged=False)

    def boom(*args, **kwargs):
      raise RuntimeError("a bug")
    planner.scc.update = planner.resolver.update = planner.sla.update = planner.e2e_alerts_helper.update = boom
    msg = step(planner, sm, 20.)
    assert planner.faulted == {'scc', 'resolver', 'sla', 'e2e'}
    assert msg.longitudinalPlanSource == LongitudinalPlanSource.cruise
    assert msg.speedLimit.assist.vTarget == V_CRUISE_UNSET
    assert EventNameSP.sccFault in [e.name for e in msg.events]


class TestPlannerdRestart(OpenpilotTestCase):
  def test_manager_restarts_plannerd(self):
    # read from the source: process_config imports half the device (sunnylink, hardware) to build its list
    import ast
    import importlib.util
    tree = ast.parse(open(importlib.util.find_spec('openpilot.system.manager.process_config').origin).read())
    kinds = {node.args[0].value: node.func.id for node in ast.walk(tree)
             if isinstance(node, ast.Call) and isinstance(node.func, ast.Name) and node.args and
             isinstance(node.args[0], ast.Constant) and node.args[0].value == 'plannerd'}
    assert kinds == {'plannerd': 'RestartingPythonProcess'}, kinds
