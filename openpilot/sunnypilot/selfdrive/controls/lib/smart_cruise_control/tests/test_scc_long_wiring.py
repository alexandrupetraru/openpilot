"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

SCC-L in the planner: built only for stock ACC + ICBM cars; with its toggle off everything runs exactly as before
(SCC-Vision, SCC-Map and what is published); with it on (and Hold Set Speed), SCC-Vision idles with its own toggle
untouched, the camera-gated map still runs, and SCC-L publishes. The toggle is read only while disengaged.
"""
import random

from opendbc.car.structs import car
import openpilot.cereal.messaging as messaging
from openpilot.cereal import custom
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import T, road_plan, bend

VisionState = custom.LongitudinalPlanSP.SmartCruiseControl.VisionState


class SM:
  def __init__(self):
    self.msgs = {s: messaging.new_message(s) for s in ('modelV2', 'carState', 'radarState', 'controlsState', 'selfdriveState',
                                                        'gpsLocation', 'gpsLocationExternal', 'gpsLocationSP')}  # the map's position
    self.msgs['selfdriveState'].selfdriveState.personality = 'standard'
    self.alive = dict.fromkeys(self.msgs, True)
    self.valid = dict.fromkeys(self.msgs, True)

  def __getitem__(self, k):
    return getattr(self.msgs[k], k)

  def set(self, v, s, curvature, vcruise_kph=70.):
    p = road_plan(v, s, curvature)
    model = self.msgs['modelV2'].modelV2
    model.position.t, model.position.x = p["t"], p["x"]
    model.velocity.t, model.velocity.x = T, p["v"]
    model.orientationRate.t, model.orientationRate.z = T, p["rate_z"]
    cs = self.msgs['carState'].carState
    cs.vEgo, cs.vCruise = v, vcruise_kph
    cs.cruiseState.speedCluster = vcruise_kph / 3.6
    self.msgs['controlsState'].controlsState.curvature = curvature(s)


def icbm_cp(op_long=False, pcm=True):
  return car.CarParams(openpilotLongitudinalControl=op_long, pcmCruise=pcm)


class TestSccLongWiring(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put_bool("SmartCruiseControlVision", True, block=True)

  def test_only_on_stock_acc_with_icbm(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    for op_long, pcm, pcm_speed, built in ((False, True, False, True), (False, True, True, False),
                                           (True, True, False, False), (True, False, True, False)):
      planner = LongitudinalPlannerSP(icbm_cp(op_long, pcm), custom.CarParamsSP(pcmCruiseSpeed=pcm_speed), None)
      assert (planner.scc.long is not None) == built, (op_long, pcm, pcm_speed)

  def drive_both(self, frames, engaged=True, seed=1):
    """The same random curvy road into a SmartCruiseControl without SCC-L and one that may run it."""
    rng = random.Random(seed)
    without, with_ = SmartCruiseControl(camera_gate=True), SmartCruiseControl(camera_gate=True, long_available=True)
    sm, v, s = SM(), 17., 0.
    road = bend(150., 60., 40.)
    trace = []
    for i in range(frames):
      v = max(5., min(30., v + rng.uniform(-0.3, 0.3)))
      sm.set(v, s, road)
      for scc in (without, with_):
        scc.update(sm, engaged and i > 0, False, v, 0., 70 / 3.6)  # a drive starts disengaged
      trace.append(((without.vision.state, without.vision.output_v_target, without.map.output_v_target),
                    (with_.vision.state, with_.vision.output_v_target, with_.map.output_v_target)))
      s += v * 0.05
    return without, with_, trace

  def test_toggle_off_runs_exactly_as_before(self):
    _, with_, trace = self.drive_both(400)
    assert not with_.long_active_mode
    assert all(a == b for a, b in trace)
    assert any(a[0] != VisionState.disabled for a, _ in trace)  # vision did run

  def test_toggle_on_replaces_vision(self):
    self.params.put_bool("SmartCruiseControlLong", True, block=True)
    _, with_, trace = self.drive_both(400)
    assert with_.long_active_mode
    assert all(b[0] == VisionState.disabled and b[1] == V_CRUISE_UNSET for _, b in trace)
    assert self.params.get_bool("SmartCruiseControlVision")  # its own toggle untouched
    assert with_.long.enabled

  def test_needs_hold_set_speed(self):
    self.params.put_bool("SmartCruiseControlLong", True, block=True)
    self.params.put_bool("IcbmHoldSetSpeed", False, block=True)
    _, with_, _ = self.drive_both(10)
    assert not with_.long_active_mode

  def test_toggle_read_only_while_disengaged(self):
    scc = SmartCruiseControl(camera_gate=True, long_available=True)
    sm = SM()
    sm.set(15., 0., lambda s: 0.)
    scc.update(sm, True, False, 15., 0., 20.)
    self.params.put_bool("SmartCruiseControlLong", True, block=True)
    for _ in range(200):
      scc.update(sm, True, False, 15., 0., 20.)
    assert not scc.long_active_mode  # engaged the whole time
    for _ in range(61):
      scc.update(sm, False, False, 15., 0., 20.)
    assert scc.long_active_mode

  def publish(self, planner, sm):
    sent = {}

    class PM:
      def send(self, service, msg):
        sent[service] = msg.as_reader()
    sm.all_checks = lambda service_list=None: True
    planner.resolver.distance = 0.  # set by the resolver's first update, which needs map data this test has none of
    planner.publish_longitudinal_plan_sp(sm, PM())
    return sent['longitudinalPlanSP'].longitudinalPlanSP

  def test_planner_publishes(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    sm = SM()
    sm.set(15., 0., bend(60., 40., 30.))
    planner = LongitudinalPlannerSP(icbm_cp(), custom.CarParamsSP(pcmCruiseSpeed=False), None)
    planner.scc.update(sm, False, False, 15., 0., 20.)
    long = self.publish(planner, sm).smartCruiseControl.longControl
    assert not long.available and long.vTarget == V_CRUISE_UNSET  # off: unavailable, never a target

    self.params.put_bool("SmartCruiseControlLong", True, block=True)
    planner = LongitudinalPlannerSP(icbm_cp(), custom.CarParamsSP(pcmCruiseSpeed=False), None)
    planner.scc.update(sm, False, False, 15., 0., 20.)
    for _ in range(150):
      planner.scc.update(sm, True, False, 15., 0., 20.)
    msg = self.publish(planner, sm)
    long = msg.smartCruiseControl.longControl
    assert long.available and long.enabled and long.trusted
    assert msg.smartCruiseControl.vision.state == VisionState.disabled
    assert long.profile == 1  # standard

  def test_driving_personality_reaches_scc_long(self):
    from openpilot.cereal import log
    self.params.put_bool("SmartCruiseControlLong", True, block=True)
    for name, raw in (('aggressive', 0), ('standard', 1), ('relaxed', 2)):
      scc = SmartCruiseControl(camera_gate=True, long_available=True)
      sm = SM()
      sm.set(15., 0., lambda s: 0.)
      sm.msgs['selfdriveState'].selfdriveState.personality = name
      scc.update(sm, False, False, 15., 0., 20.)
      scc.update(sm, True, False, 15., 0., 20.)
      assert scc.long.profile_raw == raw and scc.long.profile.name == name
      assert int(log.LongitudinalPersonality.schema.enumerants[name]) == raw
