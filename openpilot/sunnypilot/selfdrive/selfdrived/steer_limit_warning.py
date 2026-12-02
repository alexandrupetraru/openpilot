"""
"Prepare to Take Over If Needed": openpilot asks the steering, or its plan will ask it within AHEAD_S, for at least as
much lateral acceleration as the rack is known to follow (MQB Evo Gen 2: opendbc values.RACK_TESTED_LATERAL_ACCEL,
2.5 m/s^2). A warning, not a limit: openpilot keeps steering as hard as the bend needs. It shows wherever openpilot
steers (engaged, MADS lateral only, with or without SCC-L), with one short chime per bend.

Why: on the owner's Tiguan Mk3 the rack followed every request up to 2.47 m/s^2 and came back from all of its
once-a-second releases, but nothing above that has been seen, and another Tiguan Mk3's rack latched a fault on such a
release at 2.6 (2026-12-02, docs/MQBEVO_GEN2_TIGUAN.md).
"""
from opendbc.car.volkswagen.values import RACK_TESTED_LATERAL_ACCEL, VolkswagenFlags
from openpilot.selfdrive.modeld.constants import ModelConstants

AHEAD_S = 2.0     # s of the model's plan judged: it reads a bend right to 3 s, and 2 s is time to get a hand ready
ON_S = 0.3        # how long the need must hold before the alert; frames under it in between only slow the count
LEAK = 0.5        # the count falls at this share of the time under the limit: a need jittering around it still adds up
HOLD_S = 2.0      # the alert stays this long after the need ends: one chime per bend, not one per wobble
OFF_MARGIN = 0.1  # m/s^2 under the limit that counts as the need having ended
# m/s^2: the car's speed change carried into the plan's next AHEAD_S. Braking as it is; speeding up only a little, and
# never past the speed the model plans there: a car pulling out of a roundabout is not taken to keep speeding up
# through it (the request itself still counts the moment it rises)
ACCEL_MIN, ACCEL_MAX = -3., 0.5


def applies(CP) -> bool:
  return CP.brand == 'volkswagen' and bool(CP.flags & VolkswagenFlags.MQB_EVO_GEN2)


def plan_curvatures(model) -> list[tuple[float, float, float]]:
  """(time, |curvature|, the model's speed there) for the plan's first AHEAD_S: the path's own curvature, yaw rate over
  the model's speed along it."""
  t = list(model.orientationRate.t) or ModelConstants.T_IDXS
  out = []
  for ti, ri, vi in zip(t, model.orientationRate.z, model.velocity.x, strict=False):
    if ti > AHEAD_S:
      break
    out.append((ti, abs(ri) / max(vi, 1.), vi))
  return out


def needed_lateral_accel(v_ego: float, a_ego: float, requested_curvature: float, plan) -> float:
  """m/s^2: the most lateral acceleration the steering is asked for now (requested_curvature at v_ego) or that the
  model's path needs within AHEAD_S at the speed the car is on its way to (plan: plan_curvatures(), or a modelV2)."""
  if not isinstance(plan, list):
    plan = plan_curvatures(plan)
  need = abs(requested_curvature) * v_ego ** 2
  a = min(max(a_ego, ACCEL_MIN), ACCEL_MAX)
  for ti, curvature, v_model in plan:
    v = max(v_ego + a * ti, 0.)
    if a > 0.:
      v = min(v, max(v_ego, v_model))
    need = max(need, curvature * v ** 2)
  return need


class SteerLimitWarning:
  def __init__(self, CP, dt: float, limit: float = RACK_TESTED_LATERAL_ACCEL):
    self.enabled = applies(CP)
    self.dt = dt
    self.limit = limit
    self.need = 0.
    self.plan: list[tuple[float, float, float]] = []
    self.over_t = 0.   # time at the limit, leaking away while under it: a jittery need still adds up
    self.under_t = 0.  # how long it has been under it, once the alert is up
    self.active = False

  def reset(self):
    self.over_t = self.under_t = 0.
    self.active = False

  def update(self, lat_active: bool, v_ego: float, a_ego: float, requested_curvature: float, model,
             model_updated: bool = True) -> bool:
    """True while the alert should show. The plan is read again only when the model sent a new one."""
    if not self.enabled:
      return False
    if model_updated or not self.plan:
      self.plan = plan_curvatures(model)
    if not lat_active:
      self.need = 0.
      self.reset()
      return False
    self.need = needed_lateral_accel(v_ego, a_ego, requested_curvature, self.plan)
    if self.need >= self.limit:
      self.over_t += self.dt
      self.under_t = 0.
      if self.over_t >= ON_S - 1e-9:
        self.active = True
    else:
      self.over_t = max(self.over_t - LEAK * self.dt, 0.)
      if self.active:
        self.under_t = self.under_t + self.dt if self.need < self.limit - OFF_MARGIN else 0.
        if self.under_t >= HOLD_S - 1e-9:
          self.active = False
          self.under_t = 0.
          self.over_t = 0.
    return self.active
