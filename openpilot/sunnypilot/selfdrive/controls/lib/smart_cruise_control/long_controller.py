"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

SCC-L: the driving model's plan sets a stock ACC's speed, through ICBM's +/- presses (stock ACC + ICBM cars only).

It only ever lowers the target under the ceiling (the driver's set speed, and Speed Limit Assist's limit + offset).
Raising back up is ICBM's restore. The stock radar ACC keeps its own acceleration and lead following.

Why it reads the model and not the planner: without openpilot longitudinal the long MPC is lead-only (the car's own
e2e mode is blocked), and a set speed chasing the MPC dipped after every press and hunted (docs/MQBEVO_GEN2_TIGUAN.md).
zoompilot measured, on Mazda's stock ACC, that with no car ahead the model cruises ~9 km/h under the set speed and that
its plan 10 s out swings ~4 km/h per 0.5 s; a design handing speed back whenever the plan slowed pumped ~5 times a
minute. So:

* Only the near plan (T_MAX), each point by its distance, its speed anchored to the measured vEgo (no model speed bias).
* Three terms, each a target speed at a plan point:
  - model: the plan's own speed there. Only for drops of MIN_DROP_KPH that persist and whose point approaches as the
    car drives (a phantom jumps), on a model trusted for TRUST_FRAMES, never started in a lane change / overtake, at
    first only under MODEL_MAX_KPH and at most MODEL_DEPTH_KPH under the starting speed unless the curve or stop term
    agrees. Behind a lead it is floored at the lead's speed + LEAD_MARGIN_KPH: the radar follows, the car keeps up.
  - curve: the bend's speed at A_LAT(v), from the plan's curvature. Always on, trusted or not: the safety net.
  - stop: the model plans to stop with no car ahead. Under STOP_LOWER_MAX_KPH it lowers to STOP_TARGET_KPH (the ACC
    cannot go below 20 km/h, the driver brakes); always a "Stop ahead" chime.
* When to act and what to command come from the stock ACC: it brakes by how far the set speed is under the car's
  speed (acc_gap). A term acts once the binding point needs A_START, and commands max(target, vEgo - gap(a_req)):
  the set speed follows the car down at the plan's timing rather than dropping at once, which the ACC would answer late
  and hard. The presses the cluster still needs before a lower set speed bites count as lag (L_eff).
* Within an event the output only goes down; it rises when the demand has been RELEASE_KPH above it for RELEASE_S,
  and then only as far as the next dip in the horizon. ICBM's 1.5 s restore delay applies after that. At the driver's
  set speed the same hysteresis: an event starts only RELEASE_KPH under it and ends at it only after the release time.
* The driver wins: on the accelerator the current event is dropped until its point has passed.

Driving Personality (Settings -> Toggles; on a stock-ACC car it has nothing else to tune) picks a profile (PROFILES):
how early and how far SCC-L slows for bends and planned slowdowns, how far it keeps the set speed over a lead, where
a stop takes it, and how quickly it lets the speed back up. The phantom guards (persistence, the approach check, the
planned deceleration, trust, lane changes, the speed and depth limits) are the same in every profile. The profile is
applied after the model, so it acts the same on the built-in model and on Jetlink's big model.

The constants marked PROVISIONAL are starting values; tools/scc_long fits them to the owner's drive logs (stock ACC
response, plan swing per horizon, braked curves) and the fitted values replace them with their provenance here. The
stock ACC's response is fitted (2026-11-28, below); the rest was checked on that drive and kept (comments).
"""
from dataclasses import dataclass, field
import math

import numpy as np

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import MIN_V
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.camera_gate import NEAR_T, NEAR_T_BIG, TRUST_FRAMES

LongState = custom.LongitudinalPlanSP.SmartCruiseControl.LongState
LongReason = custom.LongitudinalPlanSP.SmartCruiseControl.LongReason
LaneChangeState = log.LaneChangeState

KPH = CV.KPH_TO_MS

# --- horizon -----------------------------------------------------------------------------------------------------------
T_MAX = 5.0       # s, the model term's horizon on the small model; PROVISIONAL (plan swing)
T_MAX_BIG = 6.0   # s, on the big model (Jetlink): its 3-4 s reads like the small model's 2-3 s; PROVISIONAL. On the
                  # owner's first drive (all big model) its plan swung more per horizon than the small one's (p90
                  # 1.1 km/h per frame at 6 s), yet 4, 5 and 6 s gave the same phantoms; 6 s started the real slowdowns
                  # earliest (up to 3.1 s before the driver braked)
T_MAX_CURVE = 10.  # s: bends and stops over the whole plan, or a 70 -> 36 km/h bend is first seen needing 2.9 m/s^2.
                   # Far curvature reads low (zoompilot), which slows less, never more.
V_KAPPA_MIN = 5.0  # m/s: curvature = yaw rate / plan speed, never divided by a plan that has nearly stopped
ANCHOR_MAX = 3.0   # m/s the plan is shifted at most to the measured speed: the model's speed bias is ~2 km/h; a plan
                   # far off the car's speed is not shifted into something else (a stop into a slowdown)

# --- model term --------------------------------------------------------------------------------------------------------
MIN_DROP_KPH = 5.        # a planned drop smaller than this is the model's cruise drift, never acted on
MODEL_PERSIST_S = 0.5
MODEL_MAX_KPH = 90.      # starts only under this until highway logs show its phantom rate; PROVISIONAL
MODEL_DEPTH_KPH = 15.    # at most this far under the starting speed unless the curve or stop term agrees
MODEL_CONTINUE_DROP_KPH = 3.  # a running slowdown follows the plan down while it still drops this much
MODEL_PLAN_DECEL = 0.5   # m/s^2: a point counts only if the plan slows to it at least this hard on average; the model's
                         # cruise drift (planning a few km/h under the current speed) stays under it; PROVISIONAL
MODEL_CONTINUE_DECEL = 0.4  # m/s^2, the same while a slowdown runs; PROVISIONAL
MODEL_HOLD_MAX_S = 20.   # a model-only slowdown ends after this: the model's cruise preference never holds the car down
LEAD_TIME_GAP = 3.5      # s: a lead within this (or LEAD_MIN_DIST) floors the model term
LEAD_MIN_DIST = 20.      # m
LEAD_MARGIN_KPH = 7.
LANE_CHANGE_SPEED_KPH = 50.  # a blinker above this is a lane change / overtake; below it a turn, which may slow
LANE_CHANGE_HOLD_S = 8.      # no new model slowdown this long after one (oncoming traffic in an overtake)

# --- curve term --------------------------------------------------------------------------------------------------------
A_LAT_BP = [40. * KPH, 130. * KPH]
A_LAT_V = [2.4, 1.8]     # m/s^2; PROVISIONAL (the owner's braked curves). The safety net: on the owner's snowy night
                         # drive the model's own plan was under it in 96 % of bends and matched the driver's speed
                         # there (39 / 39 km/h median), so the model term, not this, follows the road's conditions
CURVE_PERSIST_NEAR_S = 0.3
CURVE_PERSIST_FAR_S = 0.5
# The model reads a bend gentler the further ahead it is (zoompilot saw the same). Fitted 2026-12-01 on 252 bends the
# owner drove (routes 94-97, a8, a9: Cluj on snow, national roads and motorway at night, the big model nearly always):
# the model's curvature for a bend's tightest spot against the curvature measured there (yaw rate / speed), median by
# how far ahead in plan time: 1.0 up to 3 s, 0.95 at 4, 0.90 at 5, 0.84 at 6, 0.77 at 7, 0.70 at 8, 0.53 at 10. So at the
# 7-8 s this ACC needs to slow from, a 50 km/h bend read as 56-60 km/h (a8 2319-2325 s: first seen 117 m out at 57 km/h,
# started 1 s before the bend at 51). The curve term divides by the median, held from 8 s (further out it is mostly noise)
CURVE_GAIN_T = [3., 4., 5., 6., 7., 8.]
CURVE_GAIN = [1., 1.05, 1.11, 1.19, 1.30, 1.43]
ENTRY_S = 1.0              # s: a bend's speed is reached this long before its point, so the car slows before the bend,
                           # not in it
# Bend hold: following a car at 50 with the set speed at 70, the radar loses it in the bend and the ACC goes for 70 in
# the bend (the owner, 2026-11-30). So while following a car close, with the set speed well over the car's speed, a
# bend coming within HOLD_T that the set speed would take too fast (over its speed at the profile's limit) takes the set
# speed down to the speed the car has (plus a margin), or to the speed the bend takes gently (HOLD_FRACTION of the
# limit) if that is higher. Once on, it lasts, lead or not, until no such bend has been in view for HOLD_RELEASE_S.
# Narrow on purpose: on the owner's drives a hold in every bend under the set speed was 3x the slowdowns and presses
# (82 events in 1.5 h, against 26), nearly all of them gentle town bends behind traffic
HOLD_T = 4.0               # s of plan: inside the near field the model reads bends right (1.0 +- 0.1 to 3 s)
HOLD_FRACTION = 0.7        # of the profile's lateral limit: the speed a bend takes gently
HOLD_MARGIN_KPH = 2.
HOLD_RAISE_KPH = 2.        # a hold goes up (a gentler stretch of the bend) only by this much at a time
HOLD_RELEASE_S = 2.0       # no bend in view this long: the hold lets go (a winding road keeps one hold, not one a bend)
HOLD_MIN_GAP_KPH = 8.      # the set speed this far over the car's speed: what a lost lead would surge toward
HOLD_OVER_KPH = 5.         # the set speed this far over the bend's speed: a surge would take the bend too fast
HOLD_MIN_V_KPH = 30.       # under this the ACC's surge is mild; town traffic is not held
HOLD_LEAD_GAP_S = 2.5      # following: a lead this close (time gap)
HOLD_LEAD_RECENT_S = 3.    # ... now or this recently (the radar loses it in the bend)

# --- stop term ---------------------------------------------------------------------------------------------------------
STOP_PLAN_KPH = 15.          # a plan under this is a stop
STOP_LEAD_DIST = 40.         # m: a car this close is what the model stops for, and the radar ACC follows it
STOP_LOWER_MAX_KPH = 70.     # owner choice: lower only under this, a chime only above
STOP_TARGET_KPH = 30.
STOP_PERSIST_S = 1.0

# --- stock ACC response (inverted to command the set speed) ------------------------------------------------------------
# Fitted 2026-11-28 to the owner's drive (route 94, 102 min, Cluj and surroundings at night on snow, up to 93 km/h): 42
# engaged stretches with no pedal and no car within 80 m (15.5 min), the stock-ACC plant simulated on the logged set
# speeds against the logged acceleration (rms 0.14 m/s^2, against 0.34 with the earlier guesses), bootstrapped over
# the stretches: lag 0.2-0.3 s plus a 0.3-0.8 s drivetrain response, braking from a 0-1 km/h gap at 6-12 km/h per
# m/s^2 up to 0.7-0.9 m/s^2. This ACC slows gently for a lowered set speed (the 5 clean drops of >= 8 km/h braked at
# 0.6 m/s^2 median, 1.23 at most). Only 14 s of that braking was clean, and none over 72 km/h: refit with more drives.
ACC_LAG = 1.0              # s from a set speed change to the ACC's response (lag + drivetrain; median 1.0 s to -0.2)
ACC_GAP_BASE_KPH = 1.      # set speed this far under vEgo only coasts
ACC_GAP_KPH_PER_MS2 = 8.   # each further m/s^2 of braking needs this much more gap
ACC_DECEL_CAP = 0.8        # m/s^2 the stock ACC gives for a lowered set speed
PRESS_RATE_KPH = 5.        # km/h per s: one 1 km/h press per 0.2 s
PRESS_RATE_COARSE_KPH = 15.  # km/h per s with 10 km/h steps: taps confirmed one by one, the last 10 km/h by 1 km/h
A_START = 0.3              # m/s^2: a term acts once its point needs this (Standard)

# --- output ------------------------------------------------------------------------------------------------------------
CONFIRM_S = 0.2            # a lower demand must hold this long before the output follows it (one frame never counts)
APPROACH_TOL_M = 2.        # a slowdown ahead may sit this much, plus this fraction of its first distance, further than
APPROACH_TOL_FRAC = 0.05   # where the car's driving should have brought it
APPROACH_MIN_FRAC = 0.7    # it must come at least this much closer than the car has driven
NOW_T = 1.0                # s: a slowdown beginning this close is happening now; no approach to see, it persists longer
MODEL_PERSIST_NOW_S = 1.0
RELEASE_KPH = 2.
RELEASE_S = 0.5
SLOW_DOWN_MARGIN = 0.3     # m/s^2 over ACC_DECEL_CAP
SLOW_DOWN_DROP_KPH = 10.
SLOW_DOWN_PERSIST_S = 0.3
CURVE_AHEAD_KPH = 20.      # after engaging: set speed this far over a bend's target
CURVE_AHEAD_WINDOW_S = 3.
VETO_MARGIN = 10.          # m past the vetoed point before the driver's veto lifts
EVENT_JUMP_M = 30.         # the binding point jumping this far ahead of where it was is the next bend: a new event
COARSE_MIN_EVENT_S = 1.0   # 10 km/h steps only once a slowdown has held this long (a short glitch never gets one)
OPEN_DECEL = 0.3           # m/s^2 the plan still slows at its last point: a slowdown whose end is not in view
TOO_TIGHT_MARGIN = 0.8     # m/s^2 over the profile's limit, at the lowest speed the ACC reaches: the driver must brake
A_TARGET_MIN = -3.5        # m/s^2: what is published as aTarget stays in the planner's range
REQUIRED_DECEL_MAX = 10.


def frames(seconds: float) -> int:
  return max(1, int(round(seconds / DT_MDL)))


def acc_gap(a_req: float) -> float:
  """m/s the set speed must sit under vEgo for the stock ACC to brake at a_req."""
  return (ACC_GAP_BASE_KPH + ACC_GAP_KPH_PER_MS2 * max(a_req, 0.)) * KPH


Personality = log.LongitudinalPersonality


@dataclass(frozen=True)
class Profile:
  name: str
  a_lat_v: tuple[float, float]  # m/s^2 at A_LAT_BP: the speed a bend is taken at
  a_start: float                # m/s^2 a point must need before a slowdown starts: lower starts earlier and gentler
  min_drop_kph: float           # smallest planned drop acted on
  lead_margin_kph: float        # behind a lead the model term stays this far over its speed
  stop_target_kph: float        # where a planned stop takes the set speed (the driver brakes)
  release_s: float              # a running slowdown lets go once the demand has been above it this long
  restore_delay_s: float        # ICBM's wait before raising the set speed back (SCC-L only)
  entry_s: float = ENTRY_S      # s before a bend's point its speed is reached


# Standard is SCC-L with no profile chosen and is never tuned. Relaxed and Aggressive were searched in closed loop
# (tools/scc_long/tune_profiles.py, 2026-11-28, on the PROVISIONAL ACC model): 451 candidates each, each kept on its own
# side of Standard, scored on reaching the profile's target lateral acceleration in bends (calm 2.0 -> 1.4 m/s^2 from
# 40 to 130 km/h, brisk 3.0 -> 2.0) with no phantom press, no unwarned over-target bend, alerts, progress and presses;
# checked on held-out bends and roads and on unseen mountain and motorway roads on both models. The stop target and the
# margin over a lead are preferences, not tuned. Re-searched on the fitted ACC (2026-11-28, 501 candidates each): the
# best was no better on held-out roads (Relaxed 9.67 vs 9.69, only by taking bends faster than its calm target;
# Aggressive 10.68 vs 10.63), so these stand, and pass every hard rule there. Re-run the search after each refit.
# entry_s (2026-12-01, the owner on Relaxed: "slow before the curve, not in it"): a preference like the stop target.
PROFILES = {
  Personality.relaxed: Profile("relaxed", (2.2, 1.8), 0.23, 4.5, 5., 25., 0.9, 1.6, 1.5),
  Personality.standard: Profile("standard", (A_LAT_V[0], A_LAT_V[1]), A_START, MIN_DROP_KPH, LEAD_MARGIN_KPH,
                                STOP_TARGET_KPH, RELEASE_S, 1.5, ENTRY_S),
  Personality.aggressive: Profile("aggressive", (3.0, 2.0), 0.42, 5., 10., 35., 0.12, 1.4, 0.5),
}
STANDARD = PROFILES[Personality.standard]


def profile_for(personality) -> Profile:
  """The profile for a LongitudinalPersonality (enum or raw int); Standard for anything else."""
  raw = getattr(personality, 'raw', personality)
  for k, v in PROFILES.items():
    if raw == k:
      return v
  return STANDARD


def landing(v_ego: float, target: float) -> float:
  """The set speed that brings the car down to target. The stock ACC only coasts while its set speed is within
  ACC_GAP_BASE_KPH under the car's speed, so a set speed of exactly the target leaves the car that much too fast (a
  hairpin from 50 km/h was entered at 25-27 instead of 22, 3.0-3.8 m/s^2): while the car is still faster than the
  target the set speed sits that far under it, once there it is the target."""
  return target - ACC_GAP_BASE_KPH * KPH if v_ego > target + 0.5 * KPH else target


def a_lat_limit(v: float, profile: Profile = STANDARD) -> float:
  return float(np.interp(v, A_LAT_BP, profile.a_lat_v))


@dataclass
class LongInputs:
  """Everything SCC-L reads for one model frame (inputs_from_sm builds it from plannerd's SubMaster)."""
  long_enabled: bool = False
  long_override: bool = False
  v_ego: float = 0.
  a_ego: float = 0.
  cluster: float = 0.        # m/s, the car's set speed now
  ceiling: float = V_CRUISE_UNSET  # m/s, the driver's set speed
  left_blinker: bool = False
  right_blinker: bool = False
  model_ok: bool = False
  big: bool = False
  t: list = field(default_factory=list)
  x: list = field(default_factory=list)       # m, plan position
  v: list = field(default_factory=list)       # m/s, plan speed
  rate_z: list = field(default_factory=list)  # rad/s, plan yaw rate
  lane_change_state: int = LaneChangeState.off
  should_stop: bool = False
  lead: bool = False
  lead_d: float = 0.
  lead_v: float = 0.
  coarse_steps: bool = False
  personality: int = Personality.standard


def inputs_from_sm(sm, long_enabled: bool, long_override: bool, coarse_steps: bool = False) -> LongInputs:
  CS = sm['carState']
  model = sm['modelV2']
  lead = sm['radarState'].leadOne
  ceiling = CS.vCruise * KPH if 0 < CS.vCruise < V_CRUISE_UNSET else V_CRUISE_UNSET
  return LongInputs(
    long_enabled=long_enabled, long_override=long_override, v_ego=CS.vEgo, a_ego=CS.aEgo,
    cluster=CS.cruiseState.speedCluster, ceiling=ceiling, left_blinker=CS.leftBlinker, right_blinker=CS.rightBlinker,
    model_ok=bool(sm.alive['modelV2'] and sm.valid['modelV2']), big=bool(model.big),
    t=list(model.position.t), x=list(model.position.x), v=list(model.velocity.x), rate_z=list(model.orientationRate.z),
    lane_change_state=model.meta.laneChangeState.raw, should_stop=bool(model.action.shouldStop),
    lead=bool(lead.present), lead_d=float(lead.dRel), lead_v=float(lead.vLead), coarse_steps=coarse_steps,
    personality=sm['selfdriveState'].personality.raw)


@dataclass
class Candidate:
  target: float      # m/s at the point
  a_req: float       # m/s^2 the point needs from the car
  dist: float        # m to the point
  near: bool = True  # inside the camera's near field
  drop: float = 0.   # m/s the car would be over the target there
  left: bool = False  # a bend to the left (for the blinker)


def read_plan(inp: LongInputs):
  """(distance, anchored speed, curvature, near, t, left, plan speed) per plan point ahead, or [] for a plan it cannot
  read."""
  try:
    n = min(len(inp.t), len(inp.x), len(inp.v), len(inp.rate_z))
    t = np.asarray(inp.t[:n], dtype=float)
    x = np.asarray(inp.x[:n], dtype=float)
    v = np.asarray(inp.v[:n], dtype=float)
    r = np.asarray(inp.rate_z[:n], dtype=float)
  except (TypeError, ValueError):
    return []
  if n == 0 or not (np.isfinite(t).all() and np.isfinite(x).all() and np.isfinite(v).all() and np.isfinite(r).all()):
    return []
  near_t = NEAR_T_BIG if inp.big else NEAR_T
  anchored = v + float(np.clip(inp.v_ego - v[0], -ANCHOR_MAX, ANCHOR_MAX))
  kappa = np.abs(r) / np.maximum(v, V_KAPPA_MIN) * np.interp(t, CURVE_GAIN_T, CURVE_GAIN)
  return [(float(x[i]), float(anchored[i]), float(kappa[i]), bool(t[i] <= near_t), float(t[i]), bool(r[i] > 0.), float(v[i]))
          for i in range(n) if 0. < t[i] <= T_MAX_CURVE]


def l_eff(inp: LongInputs, profile: Profile = STANDARD) -> float:
  """s before a lowered set speed bites: the ACC's lag plus the presses the cluster still needs to get under vEgo."""
  rate = (PRESS_RATE_COARSE_KPH if inp.coarse_steps else PRESS_RATE_KPH) * KPH
  return ACC_LAG + max(0., inp.cluster - (inp.v_ego - acc_gap(profile.a_start))) / rate


def required_decel(v_ego: float, target: float, dist: float, lag: float) -> float:
  if target >= v_ego:
    return 0.
  return (v_ego ** 2 - target ** 2) / (2. * max(dist - v_ego * lag, 1.))


ACCEL_PROJECT_MAX = 1.5  # m/s^2: the most of the car's measured acceleration carried forward to a point


def projected(inp: LongInputs, dist: float) -> float:
  """The car's speed when it reaches a point dist ahead: still accelerating toward the ACC's set speed. Leaving a slow
  section with the set speed back up, the car can reach a bend faster than it is now (logged in the profile search:
  an R 183 m bend entered at 77-85 km/h from 71 and accelerating, with no slowdown, because nothing was over the
  bend's speed yet)."""
  # toward the higher of the car's set speed and the driver's: ICBM may still be raising the one toward the other
  heading = max(inp.cluster, inp.ceiling if inp.ceiling < V_CRUISE_UNSET else 0.)
  if inp.a_ego <= 0. or heading <= inp.v_ego:
    return inp.v_ego
  t = dist / max(inp.v_ego, 1.)
  return min(heading, inp.v_ego + min(inp.a_ego, ACCEL_PROJECT_MAX) * t)


def binding(points, inp: LongInputs, lag: float, min_drop: float = 0., project: bool = False) -> Candidate | None:
  """The point that needs the hardest braking among (dist, target, near) points the car would be at least min_drop
  over: at its speed now, or (project) at the speed it will have reached there."""
  best = None
  for pt in points:
    dist, target, near = pt[:3]
    v_ref = max(inp.v_ego, projected(inp, dist)) if project else inp.v_ego
    if v_ref - target < max(min_drop, 1e-3):
      continue
    a = required_decel(v_ref, target, dist, lag)
    if best is None or a > best.a_req:
      best = Candidate(target, a, dist, near, v_ref - target, pt[3] if len(pt) > 3 else False)
  return best


def envelope(points, inp: LongInputs, lag: float) -> tuple[float, Candidate | None]:
  """The lowest set speed any point asks for now: max(its target, vEgo - gap(what it needs)), and that point.
  A point already at or over vEgo asks for its own target, so a bend being driven keeps its speed."""
  best, best_cand = V_CRUISE_UNSET, None
  for pt in points:
    dist, target, near = pt[:3]
    if target >= inp.ceiling:
      continue
    a = required_decel(inp.v_ego, target, dist, lag)
    want = max(landing(inp.v_ego, target), inp.v_ego - acc_gap(a))
    if want < best:
      best, best_cand = want, Candidate(target, a, dist, near, max(0., inp.v_ego - target), pt[3] if len(pt) > 3 else False)
  return best, best_cand


class Term:
  """One SCC-L term's event. It starts on a candidate that persists and, if it lies ahead, approaches; while active it
  follows the demand the caller gives it, going down once a lower demand has held CONFIRM_S, and up (or ending, for
  an unset demand) once the demand has been RELEASE_KPH above it for RELEASE_S."""

  def __init__(self, persist_s: float, persist_near_s: float | None = None, persist_now_s: float | None = None):
    self.persist = frames(persist_s)
    self.persist_near = frames(persist_near_s) if persist_near_s is not None else self.persist
    self.persist_now = frames(persist_now_s) if persist_now_s is not None else self.persist_near
    self.reset()

  def reset(self) -> None:
    self.count = 0
    self.first_onset = None  # where the slowdown was first seen to begin, and how far the car has driven since
    self.last_onset = None
    self.travelled = 0.
    self.active = False
    self.output = V_CRUISE_UNSET
    self.candidate: Candidate | None = None
    self.recent: list[float] = []
    self.release_count = 0
    self.v_start = 0.
    self.active_frames = 0

  def _approaching(self, onset: float, v_ego: float) -> bool:
    """A slowdown ahead begins at a place on the road, which the car drives toward. A phantom jumps away, or keeps the
    same distance ahead (the model forever expecting to slow a few seconds out). One-sided: a slowdown may come closer
    faster than the car drives (the car is late), never recede."""
    self.travelled += v_ego * DT_MDL
    tol = APPROACH_TOL_M + APPROACH_TOL_FRAC * self.first_onset
    return onset <= self.last_onset + tol and onset <= self.first_onset - APPROACH_MIN_FRAC * self.travelled + tol

  def update(self, start: Candidate | None, onset: float | None, demand: float, cand: Candidate | None, v_ego: float,
             may_start: bool, profile: Profile = STANDARD) -> float:
    """start: the candidate that may start an event, onset: the distance at which its slowdown begins (None: no
    slowdown); demand / cand: the set speed it asks for while active (unset: nothing to lower for) and its point.
    Returns the output (m/s, V_CRUISE_UNSET when idle)."""
    if not self.active:
      startable = start is not None and may_start and start.drop >= profile.min_drop_kph * KPH and \
        start.a_req >= profile.a_start
      now = onset is None or onset <= v_ego * NOW_T
      if not startable:
        self.count = 0
        self.first_onset = self.last_onset = None
      elif now:
        self.count += 1
        self.first_onset = None
      elif self.first_onset is not None and self._approaching(onset, v_ego):
        self.count += 1
      else:  # first seen ahead, or it jumped: start watching it from here
        self.count = 1
        self.first_onset = onset
        self.travelled = 0.
      self.last_onset = onset if startable else None
      self.candidate = start
      needed = self.persist_now if now else (self.persist_near if (start is not None and start.near) else self.persist)
      if not startable or self.count < needed:
        return V_CRUISE_UNSET
      self.active = True
      self.v_start = v_ego
      self.recent = []
      self.release_count = 0
      self.active_frames = 0
      self.output = min(demand, V_CRUISE_UNSET)
      if self.output >= V_CRUISE_UNSET:  # started on a point the demand does not see: hold the speed it asks for
        self.output = max(landing(v_ego, start.target), v_ego - acc_gap(start.a_req))
      self.candidate = cand or start
      return self.output

    self.active_frames += 1
    self.candidate = cand
    self.recent = (self.recent + [demand])[-frames(CONFIRM_S):]
    confirmed = max(self.recent)  # the highest of the last few frames: a lower demand must hold
    if confirmed < self.output:
      self.output = confirmed
      self.release_count = 0
    elif confirmed >= self.output + RELEASE_KPH * KPH:
      self.release_count += 1
      if self.release_count >= frames(profile.release_s):
        if confirmed >= V_CRUISE_UNSET:
          self.reset()
        else:
          self.output = confirmed
          self.release_count = 0
    else:
      self.release_count = 0
    return self.output


def onset_distance(pairs, threshold: float) -> float | None:
  """The distance at which (distance, speed) pairs, nearest first, first fall to threshold, interpolated between plan
  points so it moves smoothly as the car approaches; None when they never do."""
  prev = None
  for d, v in pairs:
    if v <= threshold:
      if prev is None or prev[1] == v:
        return d
      frac = (prev[1] - threshold) / (prev[1] - v)
      return prev[0] + frac * (d - prev[0])
    prev = (d, v)
  return None


class SmartCruiseControlLong:
  def __init__(self):
    self.model = Term(MODEL_PERSIST_S, persist_now_s=MODEL_PERSIST_NOW_S)
    self.curve = Term(CURVE_PERSIST_FAR_S, CURVE_PERSIST_NEAR_S)
    self.stop = Term(STOP_PERSIST_S, persist_now_s=STOP_PERSIST_S)
    self.terms = (self.model, self.curve, self.stop)

    self.trusted_frames = 0
    self.big = None
    self.lane_change_frames = 0
    self.slow_down_frames = 0
    self.stop_frames = 0
    self.engaged_frames = 0
    self.veto_remaining = 0.   # m still to drive past a point the driver overrode
    self.was_active = False
    self.event_id = 0
    self.event_reason = LongReason.none
    self.event_dist = None
    self.event_frames = 0
    self.plan_consistent = True
    self.ceiling_frames = 0   # frames the running event's output has been held at the ceiling
    self.last_out = V_CRUISE_UNSET
    self.hold_v = V_CRUISE_UNSET     # the bend hold's cap
    self.hold_entry = None           # the lowest speed the car has had since the hold began
    self.hold_release_frames = 0
    self.bend_hold = False           # published: the hold is what SCC-L asks for now
    self.lead_recent_frames = 10 ** 6  # frames since a lead was last seen

    # published
    self.state = LongState.disabled
    self.enabled = False
    self.active = False
    self.output_v_target = V_CRUISE_UNSET
    self.output_a_target = 0.
    self.reason = LongReason.none
    self.v_model = V_CRUISE_UNSET
    self.v_curve = V_CRUISE_UNSET
    self.lead_floor = 0.
    self.required_decel = 0.
    self.target_distance = 0.
    self.max_pred_lat_accel = 0.
    self.suppressed = False
    self.stop_ahead = False
    self.slow_down = False
    self.curve_ahead = False
    self.coarse_steps = False
    self.profile = STANDARD
    self.profile_raw = Personality.standard

  @property
  def trusted(self) -> bool:
    return self.trusted_frames >= TRUST_FRAMES

  def reset(self) -> None:
    for term in self.terms:
      term.reset()
    self.slow_down_frames = 0
    self.stop_frames = 0
    self.hold_v = V_CRUISE_UNSET
    self.hold_entry = None
    self.hold_release_frames = 0
    self.bend_hold = False

  def _bend_hold(self, curve_pts, inp: LongInputs, prof: Profile, lane_change: bool) -> float:
    """The cap that keeps a car following another from speeding up into or through a bend when the radar loses the
    lead there: the lowest speed it has had since the bend came within HOLD_T (plus a margin), or the speed the bend
    takes gently if that is higher. V_CRUISE_UNSET when not holding. Starts only while following a car close, over
    HOLD_MIN_V_KPH, with the set speed HOLD_MIN_GAP_KPH over the car's speed and over the bend's speed; once on, it lasts
    until no such bend has been in view for HOLD_RELEASE_S, lead or not. Not in a lane change or overtake."""
    lead_close = inp.lead and inp.lead_d <= max(HOLD_LEAD_GAP_S * inp.v_ego, LEAD_MIN_DIST)
    self.lead_recent_frames = 0 if lead_close else self.lead_recent_frames + 1
    following = self.lead_recent_frames <= frames(HOLD_LEAD_RECENT_S)
    # the driver's set speed: where the ACC goes once the lead is gone and ICBM has raised the set speed back. Not the
    # car's set speed now, which the hold itself lowers (judged on that, the hold let go of itself in the bend)
    surge_v = inp.ceiling if inp.ceiling < V_CRUISE_UNSET else inp.cluster
    gentle_v = None
    for _, target, _, _, kappa, t in curve_pts:
      # target: the point's speed at the profile's limit. A bend counts when the set speed would take it too fast
      if t > HOLD_T or target >= surge_v - HOLD_OVER_KPH * KPH:
        continue
      v_gentle = math.sqrt(HOLD_FRACTION * a_lat_limit(target, prof) / kappa)
      gentle_v = v_gentle if gentle_v is None else min(gentle_v, v_gentle)
    starts = following and inp.v_ego >= HOLD_MIN_V_KPH * KPH and surge_v - inp.v_ego >= HOLD_MIN_GAP_KPH * KPH
    if gentle_v is not None and not lane_change and (self.hold_v < V_CRUISE_UNSET or starts):
      self.hold_release_frames = 0
      # the lowest speed the car has had since the hold began: slowed for a bend's apex, it does not speed back up to
      # where it came from on the way out, only to what the rest of the bend takes gently
      v_now = max(inp.v_ego, MIN_V)
      self.hold_entry = v_now if self.hold_entry is None else min(self.hold_entry, v_now)
      # never under the speed the car has: a hold stops speeding up, it never brakes (following a car that speeds up
      # again in the bend, the car keeps up with it; the set speed is not raced ahead of it)
      cap = max(self.hold_entry + HOLD_MARGIN_KPH * KPH, gentle_v, inp.v_ego)
      # down at once, up only by a step (a gentler stretch of the bend) so the presses do not hunt
      if self.hold_v >= V_CRUISE_UNSET or cap < self.hold_v or cap >= self.hold_v + HOLD_RAISE_KPH * KPH:
        self.hold_v = cap
    elif self.hold_v < V_CRUISE_UNSET:
      self.hold_release_frames += 1
      if lane_change or self.hold_release_frames >= frames(HOLD_RELEASE_S):
        self.hold_v = V_CRUISE_UNSET
        self.hold_entry = None
    if self.hold_v < V_CRUISE_UNSET:
      self.hold_v = max(self.hold_v, inp.v_ego)  # a hold never brakes, letting go included
    return self.hold_v

  def _update_trust(self, inp: LongInputs) -> None:
    if not inp.model_ok or inp.big != self.big:
      self.trusted_frames = 0
    else:
      self.trusted_frames += 1
    self.big = inp.big if inp.model_ok else None

  def _lane_change(self, inp: LongInputs) -> bool:
    changing = inp.lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing) or \
               ((inp.left_blinker or inp.right_blinker) and inp.v_ego > LANE_CHANGE_SPEED_KPH * KPH)
    self.lane_change_frames = frames(LANE_CHANGE_HOLD_S) if changing else max(0, self.lane_change_frames - 1)
    return self.lane_change_frames > 0

  def _lead_floor(self, inp: LongInputs) -> float:
    if inp.lead and inp.lead_d <= max(LEAD_TIME_GAP * inp.v_ego, LEAD_MIN_DIST):
      return min(inp.ceiling, inp.lead_v + self.profile.lead_margin_kph * KPH)
    return 0.

  def update(self, inp: LongInputs) -> None:
    self._update_trust(inp)
    self.profile = prof = profile_for(inp.personality)
    self.profile_raw = next(k for k, v in PROFILES.items() if v is prof)
    self.enabled = inp.long_enabled
    self.engaged_frames = self.engaged_frames + 1 if inp.long_enabled else 0
    lane_change = self._lane_change(inp)

    if not inp.long_enabled:
      self.reset()
      self.veto_remaining = 0.
      self._publish(inp, None, LongState.disabled, lane_change)
      return

    points = read_plan(inp)
    lag = l_eff(inp, prof)
    self.max_pred_lat_accel = max((p[2] * p[1] ** 2 for p in points), default=0.)
    # the driver's veto on the model's own slowdown counts down with every metre driven, on the pedal or not
    self.veto_remaining = max(0., self.veto_remaining - inp.v_ego * DT_MDL)

    # the driver on the accelerator: nothing is pressed against the pedal. The model's own slowdown (the one most
    # likely to be a phantom) stays dropped until its point has passed; bends and stops are looked at afresh as soon as
    # the pedal is let go, so a touch never switches the safety net off
    if inp.long_override:
      if self.model.active and self.model.candidate is not None:
        self.veto_remaining = max(self.veto_remaining, self.model.candidate.dist + VETO_MARGIN)
      self.reset()
      self._publish(inp, None, LongState.overriding, lane_change)
      return

    may_start = inp.v_ego >= MIN_V  # nothing new starts under the ACC's lowest set speed; what runs carries on
    trusted = self.trusted and bool(points)
    # a plan whose own first speed is far off the car's (the model wrong about how fast the car goes) never drives the
    # model's slowdown or a stop's lowering; bends (the safety net) and the stop chime still work
    try:
      plan_v0 = float(inp.v[0])
    except (IndexError, TypeError, ValueError):
      plan_v0 = math.nan
    consistent = math.isfinite(plan_v0) and abs(inp.v_ego - plan_v0) <= ANCHOR_MAX
    self.plan_consistent = consistent

    # curve: a bend's speed at the lateral limit, the safety net (trusted or not)
    curve_pts = []
    for dist, _, kappa, near, t, left, _ in points:
      if kappa <= 1e-4:
        continue
      vc = math.sqrt(a_lat_limit(inp.v_ego, prof) / kappa)
      curve_pts.append((dist, math.sqrt(a_lat_limit(vc, prof) / kappa), near, left, kappa, t))
    # aimed at: each point's speed reached the profile's entry_s before it, so the car slows before the bend, not in it
    entry_pts = [(max(d - target * prof.entry_s, 0.), target, near, left, kappa, t)
                 for d, target, near, left, kappa, t in curve_pts]
    # a start only on a point that really needs slowing for: a gentle bend being driven never hides a sharp one ahead
    curve_start = binding(entry_pts, inp, lag, min_drop=prof.min_drop_kph * KPH, project=True)
    curve_demand, curve_cand = envelope(entry_pts, inp, lag)
    # where the bend is on the road (its approach is checked), not where its speed is aimed at
    curve_onset = onset_distance([(pt[0], pt[1]) for pt in curve_pts], inp.v_ego - prof.min_drop_kph * KPH)
    v_curve = self.curve.update(curve_start, curve_onset, curve_demand, curve_cand, inp.v_ego, may_start, prof)
    # bend hold: not speeding up into or through a bend; the lower of the two is the curve's demand
    v_hold = self._bend_hold(curve_pts, inp, prof, lane_change)
    self.bend_hold = v_hold < v_curve
    v_curve = min(v_curve, v_hold)

    # stop: the model plans to stop with no car ahead
    # a stop on the plan's own speeds too: shifting the plan to the measured speed never turns a stop into a slowdown
    stop_pt = onset_distance([(p[0], min(p[1], p[6])) for p in points], STOP_PLAN_KPH * KPH)
    if stop_pt is None and inp.should_stop and points:
      stop_pt = points[0][0]
    lead_close = inp.lead and inp.lead_d < STOP_LEAD_DIST
    stop_seen = trusted and stop_pt is not None and not lead_close
    self.stop_frames = self.stop_frames + 1 if stop_seen else 0
    stop_cand, stop_demand = None, V_CRUISE_UNSET
    if stop_seen and consistent and inp.v_ego < STOP_LOWER_MAX_KPH * KPH:
      target = prof.stop_target_kph * KPH
      v_ref = max(inp.v_ego, projected(inp, stop_pt))
      stop_cand = Candidate(target, required_decel(v_ref, target, stop_pt, lag), stop_pt, True, v_ref - target)
      stop_demand = max(landing(inp.v_ego, target), inp.v_ego - acc_gap(stop_cand.a_req))
    if self.stop.active and not trusted:
      v_stop = self._hold_frozen(self.stop)  # a Jetlink swap or hand-back: the stop ahead is not forgotten
    else:
      v_stop = self.stop.update(stop_cand, stop_pt, stop_demand, stop_cand, inp.v_ego, may_start, prof)
    self.stop_ahead = self.stop_frames >= frames(STOP_PERSIST_S) or (self.stop.active and not trusted)

    # model: the plan's own speed; behind a lead never under the lead's speed + margin
    self.lead_floor = self._lead_floor(inp)
    floor = self.lead_floor
    # at speed a slowdown whose end is not in view yet may be a stop, which over STOP_LOWER_MAX_KPH only chimes
    open_ended = len(points) >= 2 and points[-1][1] < inp.v_ego - prof.min_drop_kph * KPH and \
      (points[-1][1] - points[-2][1]) / max(points[-1][4] - points[-2][4], 0.05) <= -OPEN_DECEL
    at_speed = inp.v_ego >= STOP_LOWER_MAX_KPH * KPH
    if stop_seen or (open_ended and at_speed):
      # a planned stop is the stop term's alone (owner choice): to the profile's stop target under STOP_LOWER_MAX_KPH,
      # a chime only above it, so the model term never takes the set speed lower for it, nor lowers at speed for it
      floor = max(floor, inp.v_ego if at_speed else prof.stop_target_kph * KPH)
    corroborated = self.curve.active or self.stop.active
    if not corroborated:
      # at most MODEL_DEPTH_KPH under the speed it started at, from its first frame
      floor = max(floor, (self.model.v_start if self.model.active else inp.v_ego) - MODEL_DEPTH_KPH * KPH)
    t_max = T_MAX_BIG if inp.big else T_MAX
    plan_decel = MODEL_CONTINUE_DECEL if self.model.active else MODEL_PLAN_DECEL
    model_all = [(p[0], max(p[1], floor), p[3], p[4]) for p in points if p[4] <= t_max]
    model_pts = [(d, v, near) for d, v, near, t in model_all if (inp.v_ego - v) / max(t, 0.5) >= plan_decel]
    self.suppressed = not (trusted and consistent) or lane_change or inp.v_ego > MODEL_MAX_KPH * KPH or \
      not may_start or self.veto_remaining > 0.
    if self.model.active and not trusted:
      v_model = self._hold_frozen(self.model)  # an untrusted model (a Jetlink swap or hand-back): no release, no lowering
    else:
      model_start = binding(model_pts, inp, lag, min_drop=prof.min_drop_kph * KPH) if (trusted and consistent) else None
      model_demand, model_cand = self._model_demand(model_pts, model_all, inp, lag)
      model_onset = onset_distance([(d, v) for d, v, _, _ in model_all], inp.v_ego - prof.min_drop_kph * KPH)
      v_model = self.model.update(model_start, model_onset, model_demand, model_cand, inp.v_ego, not self.suppressed, prof)
      if self.model.active and not corroborated:
        self.model.output = v_model = max(v_model, floor)  # landing never takes it under its cap
    self.v_model, self.v_curve = v_model, v_curve

    outputs = {LongReason.model: v_model, LongReason.curve: v_curve, LongReason.stop: v_stop}
    reason = min(outputs, key=lambda k: outputs[k])
    out = self._under_ceiling(outputs[reason], inp.ceiling, prof)  # ICBM takes the min with the ceiling
    binding_term = {LongReason.model: self.model, LongReason.curve: self.curve, LongReason.stop: self.stop}[reason]
    cand = binding_term.candidate if out < V_CRUISE_UNSET else None
    if reason == LongReason.curve and self.bend_hold:
      cand = None  # a hold has no point to brake for
    self.bend_hold = self.bend_hold and reason == LongReason.curve and out < V_CRUISE_UNSET
    self.reason = reason if out < V_CRUISE_UNSET else LongReason.none

    # alerts: the road needs more braking than the stock ACC gives, from this frame's points only
    # judged on where the bends really are: the entry margin is a comfort choice, not braking the ACC lacks
    curve_alert = binding(curve_pts, inp, lag, min_drop=prof.min_drop_kph * KPH, project=True)
    hard = [c for c in (curve_alert, self.stop.candidate if self.stop.active else None,
                        self.model.candidate if self.model.active else None) if c is not None]
    hardest = max(hard, key=lambda c: c.a_req, default=None)
    needs = hardest is not None and hardest.a_req > ACC_DECEL_CAP + SLOW_DOWN_MARGIN and \
            inp.v_ego - hardest.target >= SLOW_DOWN_DROP_KPH * KPH
    # a bend tighter than the ACC can slow for at all: even at its lowest speed (its 20 km/h floor plus the band it
    # only coasts in) the car would be over the profile's limit there
    v_floor = MIN_V + ACC_GAP_BASE_KPH * KPH
    tight = [pt for pt in curve_pts if inp.v_ego > pt[1] + 2. * KPH and
             v_floor ** 2 * pt[4] > a_lat_limit(v_floor, prof) + TOO_TIGHT_MARGIN]
    too_tight = bool(tight)
    # a turn the driver signals, under LANE_CHANGE_SPEED_KPH, on the blinker's side, is theirs to brake for
    def signalled(c_left: bool) -> bool:
      return inp.v_ego < LANE_CHANGE_SPEED_KPH * KPH and ((inp.left_blinker and c_left) or (inp.right_blinker and not c_left))
    if needs and hardest is not None and signalled(hardest.left):
      needs = False
    if too_tight and all(signalled(pt[3]) for pt in tight):
      too_tight = False
    self.slow_down_frames = self.slow_down_frames + 1 if (needs or too_tight) else 0
    self.slow_down = self.slow_down_frames >= frames(SLOW_DOWN_PERSIST_S)
    self.curve_ahead = (curve_start is not None and self.engaged_frames <= frames(CURVE_AHEAD_WINDOW_S) and
                        inp.cluster - curve_start.target >= CURVE_AHEAD_KPH * KPH)

    self._publish(inp, cand, LongState.lowering if out < V_CRUISE_UNSET else LongState.enabled, lane_change, out, reason)

  def _under_ceiling(self, best: float, ceiling: float, prof: Profile) -> float:
    """The output, only while under the driver's ceiling, with hysteresis. A term held right at the ceiling (a lead
    floor or a held speed equal to the set speed) would otherwise flip between a whole km/h under it and nothing
    every frame: 1 km/h presses back and forth, and a new event each time, which drops the driver's + veto. So an event
    starts only RELEASE_KPH under the ceiling, and ends at the ceiling only once it has stayed there for the profile's
    release time, holding its last output (still under the ceiling) meanwhile."""
    if best < V_CRUISE_UNSET and best <= ceiling - (0. if self.was_active else RELEASE_KPH * KPH):
      if best < ceiling:
        self.ceiling_frames = 0
        self.last_out = best
        return best
    if self.was_active and best < V_CRUISE_UNSET and self.last_out < ceiling and \
       self.ceiling_frames < frames(prof.release_s):
      self.ceiling_frames += 1
      return self.last_out
    self.ceiling_frames = 0
    self.last_out = V_CRUISE_UNSET
    return V_CRUISE_UNSET

  def _hold_frozen(self, term: Term) -> float:
    """A running slowdown on an untrusted model: held as it is, never longer than MODEL_HOLD_MAX_S."""
    term.active_frames += 1
    term.candidate = None
    if term.active_frames >= frames(MODEL_HOLD_MAX_S):
      term.reset()
      return V_CRUISE_UNSET
    return term.output

  def _model_demand(self, points, plan, inp: LongInputs, lag: float) -> tuple[float, Candidate | None]:
    """While a model slowdown runs: follow the plan down while it still drops; hold the speed the car has reached while
    the plan is flat (the model is content there); unset, which ends the event, once the plan speeds up again past the
    car's speed or the slowdown has held too long. points: those that still drop; plan: all, floored."""
    model = self.model
    if not model.active:
      return V_CRUISE_UNSET, None
    if model.active_frames >= frames(MODEL_HOLD_MAX_S) and not (self.curve.active or self.stop.active):
      return V_CRUISE_UNSET, None
    cand = binding(points, inp, lag, min_drop=MODEL_CONTINUE_DROP_KPH * KPH)
    if cand is not None:
      return max(landing(inp.v_ego, cand.target), inp.v_ego - acc_gap(cand.a_req)), cand
    rising = max((v for _, v, _, _ in plan), default=0.)
    if rising >= inp.v_ego + RELEASE_KPH * KPH:
      return V_CRUISE_UNSET, None
    return max(model.output, inp.v_ego), None  # holding: no point of this frame to alert or veto on

  def _publish(self, inp: LongInputs, cand: Candidate | None, state, lane_change: bool, out: float = V_CRUISE_UNSET,
               reason=LongReason.none) -> None:
    self.state = state
    self.active = out < V_CRUISE_UNSET
    # a new event: the slowdown starts, another term takes over as it starts, or the binding point jumps ahead (the
    # next bend). The driver's + / RES drops one event, so it must never cover the next bend
    new_event = self.active and not self.was_active
    if self.active and not new_event:
      started = {LongReason.model: self.model, LongReason.curve: self.curve, LongReason.stop: self.stop}[reason].active_frames == 0
      jumped = cand is not None and self.event_dist is not None and \
        cand.dist > self.event_dist - inp.v_ego * DT_MDL + EVENT_JUMP_M
      new_event = (reason != self.event_reason and started) or jumped
    if new_event:
      self.event_id = (self.event_id + 1) % (2 ** 32)
      self.event_frames = 0
      self.event_reason = reason
    elif self.active:
      self.event_frames += 1
    if cand is not None:
      self.event_dist = cand.dist
    elif not self.active:
      self.event_dist = None
    self.was_active = self.active
    if not self.active:
      self.reason = LongReason.none
      self.event_reason = LongReason.none
    if state in (LongState.disabled, LongState.overriding):
      self.v_model = self.v_curve = V_CRUISE_UNSET
      self.stop_ahead = self.slow_down = self.curve_ahead = False
      self.lead_floor = 0.
      self.suppressed = lane_change
    # 10 km/h steps only for a slowdown that has held and is still seen on this frame's plan (a short glitch, or a
    # slowdown being held after its point went, never gets one), and for raising back up
    self.coarse_steps = inp.coarse_steps and (not self.active or (self.event_frames >= frames(COARSE_MIN_EVENT_S) and
                                                                  cand is not None))
    # whole km/h, floored at the ACC's lowest set speed
    self.output_v_target = max(math.floor(out / KPH + 1e-6) * KPH, MIN_V) if self.active else V_CRUISE_UNSET
    self.required_decel = min(cand.a_req, REQUIRED_DECEL_MAX) if cand is not None else 0.
    self.target_distance = cand.dist if cand is not None else 0.
    self.output_a_target = max(-self.required_decel, A_TARGET_MIN) if self.active else inp.a_ego

  def add_events(self, events_sp) -> None:
    from openpilot.sunnypilot.selfdrive.selfdrived.events import EventNameSP  # avoid a cycle at import
    if self.slow_down:
      events_sp.add(EventNameSP.sccLongSlowDown)
    elif self.curve_ahead:
      events_sp.add(EventNameSP.sccLongCurveAhead)
    if self.stop_ahead:
      events_sp.add(EventNameSP.sccLongStopAhead)
    if self.active and self.reason == LongReason.curve:
      events_sp.add(EventNameSP.sccLongCurve)  # silent: what it is doing about the bend
