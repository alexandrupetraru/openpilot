"""
"Prepare to Take Over If Needed" (steer_limit_warning.py): at or past the MQB Evo Gen 2 rack's tested 2.5 m/s^2, asked
now or needed within the plan's next 2 s, wherever openpilot steers; one short chime per bend; a warning, never a limit.
"""
import unittest
from types import SimpleNamespace

from opendbc.car.volkswagen.values import RACK_TESTED_LATERAL_ACCEL, VolkswagenFlags
from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.selfdrived.events import ET, Priority
from openpilot.sunnypilot.selfdrive.selfdrived import steer_limit_warning as slw
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP
from openpilot.sunnypilot.selfdrive.selfdrived.steer_limit_warning import SteerLimitWarning, needed_lateral_accel

DT = 0.01  # selfdrived's rate
KPH = CV.KPH_TO_MS
GEN2 = SimpleNamespace(brand='volkswagen', flags=int(VolkswagenFlags.MQB_EVO_GEN2))


def plan(v, curvature_at=lambda t: 0.):
  """A modelV2-like plan at constant speed v with the path's curvature at each plan time."""
  t = list(ModelConstants.T_IDXS)
  return SimpleNamespace(orientationRate=SimpleNamespace(t=t, z=[curvature_at(ti) * v for ti in t]),
                         velocity=SimpleNamespace(x=[v] * len(t)))


def run(w, seconds, v, requested_lat=0., model=None, a_ego=0., lat=True):
  """Runs the warning for `seconds`; returns whether it was on at each step."""
  model = model or plan(v)
  out = []
  for _ in range(round(seconds / DT)):
    out.append(w.update(lat, v, a_ego, requested_lat / v ** 2, model))
  return out


class TestSteerLimitWarning(unittest.TestCase):
  def test_the_limit_is_the_racks_tested_range(self):
    assert SteerLimitWarning(GEN2, DT).limit == RACK_TESTED_LATERAL_ACCEL == 2.5

  def test_only_on_mqb_evo_gen2(self):
    for CP in (SimpleNamespace(brand='volkswagen', flags=0), SimpleNamespace(brand='toyota', flags=0xFFFFFFFF)):
      w = SteerLimitWarning(CP, DT)
      assert not any(run(w, 3., 50 * KPH, requested_lat=3.5))

  def test_asked_for_the_limit_warns_after_a_moment(self):
    w = SteerLimitWarning(GEN2, DT)
    on = run(w, 1., 50 * KPH, requested_lat=2.5)  # exactly at it counts
    first = on.index(True)
    assert abs(first * DT - (slw.ON_S - DT)) < 1.5 * DT, first * DT

  def test_a_moment_of_noise_never_warns(self):
    w = SteerLimitWarning(GEN2, DT)
    for _ in range(20):  # a 0.2 s spike every 2 s
      assert not any(run(w, 0.2, 50 * KPH, requested_lat=3.5))
      assert not any(run(w, 1.8, 50 * KPH, requested_lat=1.0))

  def test_a_need_jittering_around_the_limit_still_warns(self):
    # route 94, a roundabout at 24 km/h: asked for up to 2.54 m/s^2, at 2.5 or more in short runs between dips under it
    w = SteerLimitWarning(GEN2, DT)
    v = 24 * KPH
    on = []
    for _ in range(40):
      on += run(w, 0.06, v, requested_lat=2.53)
      on += run(w, 0.02, v, requested_lat=2.47)
    assert any(on)

  def test_speeding_up_through_a_roundabout_does_not_warn(self):
    # pulling out of an R 16 m roundabout at 20 km/h (1.9 m/s^2) and speeding up at 1.2 m/s^2, the model planning the
    # same speed through it: not taken to keep speeding up through the bend
    v = 20 * KPH
    w = SteerLimitWarning(GEN2, DT)
    assert not any(run(w, 3., v, requested_lat=v ** 2 / 16, model=plan(v, lambda t: 1 / 16), a_ego=1.2))

  def test_under_the_limit_never_warns(self):
    w = SteerLimitWarning(GEN2, DT)
    # the owner's hardest bend: 2.47 m/s^2 at 53 km/h, and his roundabouts (R 20 m at 22 km/h, 1.9 m/s^2)
    assert not any(run(w, 10., 53 * KPH, requested_lat=2.47))
    v = 22 * KPH
    assert not any(run(w, 10., v, requested_lat=v ** 2 / 20, model=plan(v, lambda t: 1 / 20)))

  def test_warns_before_the_bend(self):
    # 50 km/h toward an R 60 m ramp 1.5 s ahead (3.2 m/s^2 at this speed): warned while still on the straight
    v = 50 * KPH
    w = SteerLimitWarning(GEN2, DT)
    on = run(w, 0.5, v, model=plan(v, lambda t: 1 / 60 if t >= 1.5 else 0.))
    assert on[-1]
    # past the plan's 2 s it is SCC-L's (its "Slow Down"), not this
    w = SteerLimitWarning(GEN2, DT)
    assert not any(run(w, 0.5, v, model=plan(v, lambda t: 1 / 60 if t >= 2.5 else 0.)))

  def test_a_car_braking_for_the_bend_is_not_warned(self):
    # the same ramp 1.5 s ahead, but the car braking hard enough to be at 2.2 m/s^2 by then
    v = 50 * KPH
    bend_r = 60.
    v_at = (2.2 * bend_r) ** 0.5
    a = (v_at - v) / 1.5
    w = SteerLimitWarning(GEN2, DT)
    model = plan(v, lambda t: 1 / bend_r if t >= 1.5 else 0.)
    assert needed_lateral_accel(v, a, 0., model) < 2.5
    assert not any(run(w, 0.5, v, model=model, a_ego=a))

  def test_one_chime_per_bend(self):
    w = SteerLimitWarning(GEN2, DT)
    v = 40 * KPH
    run(w, 0.5, v, requested_lat=2.6)
    # the need wobbling around the limit inside the bend never drops the alert (a new alert would chime again)
    for lat in (2.45, 2.55, 2.42, 2.6, 2.45):
      assert all(run(w, 0.4, v, requested_lat=lat))
    # out of the bend: it stays HOLD_S, then goes
    after = run(w, 3., v, requested_lat=0.5)
    assert all(after[:round(slw.HOLD_S / DT) - 1]) and not any(after[round(slw.HOLD_S / DT) + 1:])

  def test_only_while_openpilot_steers(self):
    w = SteerLimitWarning(GEN2, DT)
    assert not any(run(w, 2., 40 * KPH, requested_lat=3.0, lat=False))
    assert any(run(w, 2., 40 * KPH, requested_lat=3.0))
    assert not run(w, 0.01, 40 * KPH, requested_lat=3.0, lat=False)[-1]  # gone the moment openpilot stops steering

  def test_a_short_chime_alert(self):
    alert = EVENTS_SP[custom.OnroadEventSP.EventName.steerBeyondTested][ET.WARNING]
    assert alert.alert_text_1 == "Prepare to Take Over If Needed"
    assert alert.audible_alert == log.SelfdriveState.AudibleAlert.prompt  # a single short chime, not a repeating one
    assert alert.alert_status == log.SelfdriveState.AlertStatus.userPrompt
    assert alert.priority == Priority.LOW  # never in front of a take-over alert (equal priorities show the newest)
    assert set(EVENTS_SP[custom.OnroadEventSP.EventName.steerBeyondTested]) == {ET.WARNING}  # never disengages


if __name__ == "__main__":
  unittest.main()
