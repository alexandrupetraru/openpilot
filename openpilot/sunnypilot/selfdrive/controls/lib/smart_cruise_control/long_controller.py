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
  - stop: the model plans to stop with no car ahead. In town (the car's map: inside a built-up area) it lowers to
    STOP_TOWN_KPH at any speed; out of town only under STOP_LOWER_MAX_KPH, to the profile's target (the ACC cannot go
    below 20 km/h, the driver brakes); always a "Stop ahead" chime.
* When to act and what to command come from the stock ACC: it brakes by how far the set speed is under the car's
  speed (acc_gap). A term acts once the binding point needs A_START (a bend, the camera's or a map's: CURVE_A_START,
  reckoned from the car's speed now, so a bend far ahead at town speed starts nothing until the ACC needs to), and
  commands max(target, vEgo - gap(a_req)): the set speed follows the car down at the plan's timing rather than
  dropping at once, which the ACC would answer late and hard. The presses the cluster still needs before a lower set
  speed bites count as lag (L_eff).
* The maps' bends (map_bends.py, car_map_bends.py) only out of town: in town they are mostly junction corners the car
  drives straight through, and the camera sees a town bend in time (MAP_UNSURE_ON_KPH).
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
import dataclasses
from dataclasses import dataclass, field
import functools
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
V_KAPPA_MIN = 3.0  # m/s: curvature = yaw rate / plan speed, never divided by a plan that has nearly stopped. Not 5:
                   # a roundabout the model plans at 12 km/h read 2/3 of its curvature, and no "Slow Down" came
ANCHOR_MAX = 3.0   # m/s the plan is shifted at most to the measured speed: the model's speed bias is ~2 km/h; a plan
                   # far off the car's speed is not shifted into something else (a stop into a slowdown)

# --- model term --------------------------------------------------------------------------------------------------------
MIN_DROP_KPH = 4.5      # a planned drop smaller than this is the model's cruise drift, never acted on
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
LEAD_MARGIN_KPH = 5.
LANE_CHANGE_SPEED_KPH = 50.  # a blinker above this is a lane change / overtake; below it a turn, which may slow
LANE_CHANGE_HOLD_S = 8.      # no new model slowdown this long after one (oncoming traffic in an overtake)

# --- curve term --------------------------------------------------------------------------------------------------------
A_LAT_BP = [40. * KPH, 130. * KPH]
A_LAT_V = [2.2, 1.8]     # m/s^2; PROVISIONAL (the owner's braked curves). The safety net: on the owner's snowy night
                         # drive the model's own plan was under it in 96 % of bends and matched the driver's speed
                         # there (39 / 39 km/h median), so the model term, not this, follows the road's conditions
# How far the steering is known to follow. The Tiguan Mk3's rack followed openpilot to 2.47 m/s^2 on the owner's car and
# another Tiguan Mk3's latched a fault at 2.6; at 2.5 openpilot tells the driver to be ready (opendbc values.py
# RACK_TESTED_LATERAL_ACCEL, selfdrived's steer_limit_warning). So no profile plans a bend over A_LAT_PLAN_MAX: the
# margin is for a bend read a little gentle and for the steering's own error. A bend the car would reach over
# STEER_A_LAT even so (the ACC braking its hardest, or at its lowest set speed) is the driver's to brake for: "Slow Down"
A_LAT_PLAN_MAX = 2.2
STEER_A_LAT = 2.5
STEER_ALERT_T = 6.         # s of plan judged for it: the model reads a bend right to 3 s, within 16 % to 6 s (CURVE_GAIN)
# A bend the car would take over this is slowed for however small the drop (a profile's min_drop_kph lets small ones
# go: at 70 km/h a bend planned at A_LAT_PLAN_MAX but 5 km/h slower would be taken at 2.55 m/s^2, over STEER_A_LAT)
STEER_START_A_LAT = 2.4
# --- map bends (map_bends.py) ------------------------------------------------------------------------------------------
# The map's bends ahead (mapd's curvature per OSM node, placed from the car's own GPS fix) join the camera's as bend
# points past the camera's near field, timed exactly as the camera's. Until the camera confirms one (its plan shows a
# bend of at least MAP_CONFIRM_RATIO of the map's curvature there, within MAP_CONFIRM_T), the map only slows the car to
# the speed from which the ACC can still bring it to the bend's speed after the camera confirms it: the rest of the
# slowdown waits for the camera. A map bend the camera sees as straight within MAP_CONTRADICT_T, for MAP_CONTRADICT_S,
# is dropped for the rest of the drive (a wrong road match, a junction mapd read the other way: logged in Cluj, 6 of 11
# of the old SCC-Map's slowdowns were on roads driven straight). Only confirmed map bends can raise an alert.
MAP_CONFIRM_T = 8.         # s: the camera's plan reads a bend there (gentler, CURVE_GAIN), enough to confirm it
MAP_CONFIRM_RATIO = 0.4
MAP_CONFIRM_DECEL = 0.55   # m/s^2 the rest of an unconfirmed map bend's slowdown is planned at once the camera confirms it
                           # (the ACC's 0.8 cap left none for its eased braking near the set speed: "Slow Down" at
                           # 130 -> R250, 3.4-6 s before, in every profile), from Standard's entry margin or later
MAP_CONTRADICT_T = 8.      # s: a camera that sees no bend this close where the map has one is believed (it reads a real
                           # bend there at 70-90 % of its curvature, CURVE_GAIN; a phantom found sooner costs less)
MAP_CONTRADICT_RATIO = 0.15
# A bend both maps show (mapd's and the car's own, within MAP_BOTH_M) is not ruled out by the camera from afar: over a
# crest the camera sees a road ending and reads it straight, and at 8 s it called a real bend there a phantom (100 ->
# R 60 m over a crest: 2.7 m/s^2, "Slow Down" 4.9 s before). Inside its near field the maps' points are not used, the
# camera's own read decides. A bend only one map shows is judged at MAP_CONTRADICT_T as before. The owner's toggle
# (SccLongCrestBothMaps, LongInputs.crest_both, off by default; 2026-12-02, closed loop, Standard): over a crest a
# hairpin from 90 came in at 2.26 m/s^2 instead of 3.52, an R 40 m from 70 at 2.22 instead of 3.29; a bend both maps
# show that is not there cost 100 -> 45 km/h instead of 52
MAP_BOTH_M = 40.           # m between a mapd point and a car-map point that count as the same bend
MAP_CONTRADICT_LAT = 1.0   # m/s^2 at the car's speed: a map bend gentler than this is never called a phantom
MAP_CONTRADICT_S = 0.5
MAP_ZONE_M = 60.           # m around a confirmed or dropped node that counts as the same bend
MAP_MATCH_M = 25.          # m, or MAP_MATCH_FRAC of the distance, around a map bend where the camera's read is taken
MAP_MATCH_FRAC = 0.15
MAP_MEMORY_MAX = 4000      # nodes remembered as confirmed or dropped in a drive
# Not in town (2026-12-05, the owner: "a lot of phantom slowdowns (map)" on a city drive). In town the maps' sharp bends
# are mostly junction corners on the path they guessed (VW's most likely path, mapd's way), which the car drives straight
# through, and at town speeds the camera sees a bend in time for the ACC. So in town (the car's map, Town) the maps' bends
# are not used. With the town not known (the car's map has no position yet, no limit known) they are used only once the
# car has been over MAP_UNSURE_ON_KPH, and not again under MAP_UNSURE_OFF_KPH (a running bend slowdown carries on).
MAP_UNSURE_ON_KPH = 60.
MAP_UNSURE_OFF_KPH = 50.
# A map bend the camera rules out while the car is slowing for it is not sped back up for at once: the set speed is held
# where it is until the bend's place comes into the camera's near field (NEAR_T), then released. Over a crest the camera
# sees the road ending and reads straight; started just in time (CURVE_A_START) the car was still fast when it did, sped
# back up, and met a hairpin from 90 over a crest at 46 km/h (6.5 m/s^2, closed loop) instead of 34. A bend that is
# really not there costs a few seconds more at the speed already reached, never a lower one.

STEER_START_T = 4.         # s of plan a bend is slowed for on that alone: further out a curvature gain of up to x1.19
                           # (CURVE_GAIN) made bends read right look tighter, short phantom slowdowns on the replay
DECEL_SEEN_AFTER_S = 1.0   # s after the ACC's lag that a running slowdown's braking is what the ACC gives
HEADING_ACCEL = 0.2        # m/s^2: the car speeding up toward its set speed (not just running under it)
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
ENTRY_S = 1.5              # s: a bend's speed is reached this long before its point, so the car slows before the bend,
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
STOP_TARGET_KPH = 25.
STOP_PERSIST_S = 1.0
STOP_TOWN_KPH = 20.          # owner choice 2026-12-02: in town a stop lowers to this at any speed (a 70 km/h boulevard too)
STOP_FROM_KPH = 8.           # a stop is one the plan slows to from this far over STOP_PLAN_KPH: a car pulling away from a
                             # crawl (13 km/h, route 97) planned under 15 km/h from where it was and chimed "Stop ahead"
# --- town (the car's map) ----------------------------------------------------------------------------------------------
# In town is the car's map's own flag for the road (VW PSD: inside a built-up area, the legal town boundary): on the
# owner's drives (2.2 h moving) the car's limit was 50 km/h 90 % of the time on roads it called urban and 90 km/h 78 %
# of the time outside, and it changed 25 times without once flipping back within 15 s. Unknown (no unique position on
# the car's map, the first minutes of some drives): the last known for TOWN_MEMORY_M, else the car's limit
TOWN_HOLD_S = 3.             # a change is taken once it has held this long
TOWN_MEMORY_M = 2000.        # m the last known holds through an unknown stretch
TOWN_LIMIT_KPH = 50.         # with nothing known: a limit this low is a town's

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
ACC_ACCEL_MAX = 0.9        # m/s^2 the stock ACC speeds up at most (logged: +0.4 at 9 km/h under the set speed, +0.87 at 19)
PRESS_RATE_KPH = 5.        # km/h per s: one 1 km/h press per 0.2 s
PRESS_RATE_COARSE_KPH = 15.  # km/h per s with 10 km/h steps: taps confirmed one by one, the last 10 km/h by 1 km/h
A_START = 0.23             # m/s^2: a term acts once its point needs this (Standard)
# A bend's slowdown (the camera's or a map's) starts once reaching the bend's speed from the car's speed now needs this
# much braking, and the ACC is asked for about that from then on (Standard; each profile has its own curve_a_start).
# 2026-12-05, the owner on Relaxed: "for actual curves I get slow downs way too early, it should take into consideration
# the current speed". A bend had started at the profile's a_start (Relaxed 0.12 m/s^2, Standard 0.23), as soon as it
# came into view, and a map bend at a_start + 0.3: in closed loop the set speed came down 1.4-2.1 x the distance the ACC
# needs (at its 0.8 cap) and the car then crawled at the bend's speed for 4.5-7 s before it. Started here, from the speed
# the car will have there (still speeding up toward its set speed, projected()), it starts where the ACC needs to, with
# the rest of its 0.8 m/s^2 as margin for a bend that reads sharper as it comes closer (closed loop, Standard: 1.3-1.4 x,
# 3.5-5.8 s; 0.6 let a car-map bend read 40 % gentle at 130 km/h sound "Slow Down", 0.68 on Aggressive town bends seen
# by the camera alone). The model's and stops' terms keep a_start: the model times its own slowdowns.
CURVE_A_START = 0.55

# --- output ------------------------------------------------------------------------------------------------------------
CONFIRM_S = 0.2            # a lower demand must hold this long before the output follows it (one frame never counts)
APPROACH_TOL_M = 2.        # a slowdown ahead may sit this much, plus this fraction of its first distance, further than
APPROACH_TOL_FRAC = 0.05   # where the car's driving should have brought it
APPROACH_MIN_FRAC = 0.7    # it must come at least this much closer than the car has driven
NOW_T = 1.0                # s: a slowdown beginning this close is happening now; no approach to see, it persists longer
MODEL_PERSIST_NOW_S = 1.0
RELEASE_KPH = 2.
RELEASE_S = 0.9
SLOW_DOWN_MARGIN = 0.3     # m/s^2 over ACC_DECEL_CAP
SLOW_DOWN_DROP_KPH = 10.
SLOW_DOWN_PERSIST_S = 0.3
SLOW_DOWN_HOLD_S = 2.0     # once raised, "Slow Down" stays this long after it clears: one alert (one chime) a bend, not a
                           # chime each time its bend flickers out of the plan for a frame or two (replay: 5 such repeats)
CURVE_AHEAD_KPH = 20.      # after engaging: set speed this far over a bend's target
CURVE_AHEAD_WINDOW_S = 3.
VETO_MARGIN = 10.          # m past the vetoed point before the driver's veto lifts
EVENT_JUMP_M = 30.         # the binding point jumping this far ahead of where it was is the next bend: a new event
COARSE_MIN_EVENT_S = 1.0   # 10 km/h steps only once a slowdown has held this long (a short glitch never gets one)
# ...except for a late bend (2026-12-06, the owner: "late bends in SCC-L"): one of the camera's, or a map bend it has
# confirmed, that already needs the ACC's hardest braking (this, m/s^2, from the car's speed now), and whose event
# started on a bend seen ahead and approached. Its set speed is asked for far under the car's (acc_gap), and 1 km/h
# presses for that first second open the gap 1-2 s later than a 10 km/h step does: in closed loop (camera alone, the
# fitted ACC) bends first seen too late entered 2-3.6 km/h slower on every profile, 0.1-0.5 m/s^2 less in the bend,
# for 0.2-1.3 s more; bends seen in time were untouched. The gain is the event's first press being a step: any wait
# (0.3 s) loses it. Only a bend seen ahead: a camera glitch close by starts as a slowdown beginning now, and with
# steps at once a 0.5-1.5 s one at 130 km/h took the set speed to 66-106 (test_scc_long_review_regressions), now as
# before. The price: a misread that stays on one spot far ahead for 0.5-1.5 s at 130 km/h costs 4-6 km/h more
# (lowest speed 120-122 instead of 124-127, set speed 94-116 instead of 121-125, back up after it)
LATE_A = ACC_DECEL_CAP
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
  curve_a_start: float = CURVE_A_START  # m/s^2 a bend's slowdown starts at (and is braked at): later than a_start


# Standard is SCC-L with no profile chosen and is never tuned. 2026-12-02 (the owner: "the values of relaxed should be for
# standard"): Standard took the old Relaxed's values (2.2 -> 1.8 m/s^2, start at 0.23, 4.5 km/h, 5 km/h over a car
# ahead, stops to 25, release 0.9 s, 1.5 s before bends) and its calm target, and Relaxed and Aggressive were searched
# again around it in closed loop (tools/scc_long/tune_profiles.py, 401 candidates each, SCC-L + ICBM + the fitted ACC):
# scored on reaching the profile's target lateral acceleration in bends (calm 1.7 -> 1.2 m/s^2 from 40 to 130 km/h,
# brisk 2.3 -> 1.7, under the steering's tested 2.5), with hard rules (no press on noisy or phantom-laden roads, the set
# speed never over the driver's or under 20, no bend over target + 0.8 or over the steering's 2.5 without a "Slow Down"
# first, a stop line under 40), checked on held-out roads, the review's bend suites and the owner's drives. With every
# plan held to A_LAT_PLAN_MAX the profiles differ less in how hard they corner than in when they act: Relaxed starts
# earlier, reaches a bend's speed 2 s before it, takes fast bends gentler and waits longer to pick up (pace on held-out
# roads 0.876 min/km, 7.4 s back to the set speed after a bend); Aggressive starts later, reaches it 0.75 s before and
# picks up at once (0.837, 5.7 s; Standard 0.86, 6.8 s). Every profile keeps up behind a car alike (the radar follows).
# The stop target, the margin over a car ahead and entry_s are preferences, not searched.
STANDARD_RESTORE_DELAY_S = 1.5  # ICBM's wait before raising the set speed back after an SCC-L slowdown (Standard): its
                                # own wait without SCC-L (the old Relaxed's 1.6 s, the one value not carried over)
PROFILES = {
  Personality.relaxed: Profile("relaxed", (2.1, 1.65), 0.12, 4.2, 3., 20., 1.0, 2.4, 2.0, curve_a_start=0.5),
  Personality.standard: Profile("standard", (A_LAT_V[0], A_LAT_V[1]), A_START, MIN_DROP_KPH, LEAD_MARGIN_KPH,
                                STOP_TARGET_KPH, RELEASE_S, STANDARD_RESTORE_DELAY_S, ENTRY_S),
  Personality.aggressive: Profile("aggressive", (2.9, 2.1), 0.3, 5., 7., 30., 0.2, 0.8, 0.75, curve_a_start=0.62),
}
STANDARD = PROFILES[Personality.standard]


@functools.lru_cache(maxsize=32)
def curve_profile(p: Profile) -> Profile:
  """A profile as its bends' term sees it: a slowdown started at its curve_a_start."""
  return dataclasses.replace(p, a_start=p.curve_a_start)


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
  return min(float(np.interp(v, A_LAT_BP, profile.a_lat_v)), A_LAT_PLAN_MAX)


def arrival_speed(inp: 'LongInputs', dist: float, lag: float, decel_seen: float | None = None,
                  heading: float | None = None) -> float:
  """The lowest speed the car can have at a point dist ahead with the stock ACC doing all the braking: its hardest
  (ACC_DECEL_CAP), once a lowered set speed bites after lag. decel_seen, what the ACC has been seen giving while a
  slowdown runs, can only lower that (an ACC braking weaker than fitted, another drive mode say, is caught by what it
  does); it never shortens the lag. Never under where the ACC heads when nothing holds it back: its lowest set speed
  (MIN_V, plus the band it only coasts in), or, with no car close ahead, heading (where it is speeding up to, worked out
  by the caller), as fast as it speeds up (ACC_ACCEL_MAX). A slow car ahead is not counted on to hold the car down for
  long: it may leave the roundabout or turn off first, and the ACC then speeds up toward its set speed in the bend."""
  decel = ACC_DECEL_CAP
  if decel_seen is not None and math.isfinite(decel_seen):
    decel = min(ACC_DECEL_CAP, max(decel_seen, 0.))
  braked = math.sqrt(max(inp.v_ego ** 2 - 2. * decel * max(dist - inp.v_ego * lag, 0.), 0.))
  floor = MIN_V + ACC_GAP_BASE_KPH * KPH
  lead_close = inp.lead and inp.lead_d <= max(LEAD_TIME_GAP * inp.v_ego, LEAD_MIN_DIST)
  if not lead_close and heading is not None and 0. < heading < V_CRUISE_UNSET:
    floor = max(floor, heading)
  reach = math.sqrt(inp.v_ego ** 2 + 2. * ACC_ACCEL_MAX * max(dist, 0.))
  return max(braked, min(floor, reach))


def arrival_after_peak(inp: 'LongInputs', dist: float, peak: float, decel_seen: float | None = None) -> float:
  """arrival_speed while SCC-L is bringing a set speed the car is still speeding up toward down: the car speeds up
  (ACC_ACCEL_MAX) to peak, where the presses have brought the set speed under it, then the ACC brakes from there after
  its own lag. The peak is not a floor for the whole road ahead: past it the braking counts."""
  d_peak = max(peak ** 2 - inp.v_ego ** 2, 0.) / (2. * ACC_ACCEL_MAX)
  if dist <= d_peak:
    return min(math.sqrt(inp.v_ego ** 2 + 2. * ACC_ACCEL_MAX * max(dist, 0.)), peak)
  return arrival_speed(dataclasses.replace(inp, v_ego=peak), dist - d_peak, ACC_LAG, decel_seen, None)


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
  model_swaps: int = 0       # modeld's count of driving-model changes (modelDataV2SP.modelSwaps)
  street_type: int = 0       # the car's map, the current road: 0 unknown, 1 inside a built-up area, 2 outside, 3 motorway
  speed_limit: float = 0.    # m/s, the car's current speed limit (0: none)
  crest_both: bool = False   # the owner's toggle: a bend both maps show is not ruled out by a far camera (MAP_BOTH_M)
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
  map_pts: list = field(default_factory=list)  # map_bends.MapBends.ahead(): (distance, curvature, node, margin)


def car_map(sm) -> tuple[int, float]:
  """The car's map (carStateSP): the current road's street type and the car's speed limit; (0, 0.) where it is not
  subscribed."""
  try:
    car = sm['carStateSP']
    return int(car.streetType), float(car.speedLimit)
  except (KeyError, AttributeError):
    return 0, 0.


def model_swaps(sm) -> int:
  """modeld's count of driving-model changes; 0 where it is not subscribed (a test's or a tool's SubMaster)."""
  try:
    return int(sm['modelDataV2SP'].modelSwaps)
  except (KeyError, AttributeError):
    return 0


def inputs_from_sm(sm, long_enabled: bool, long_override: bool, coarse_steps: bool = False, map_pts=None,
                   crest_both: bool = False) -> LongInputs:
  CS = sm['carState']
  model = sm['modelV2']
  lead = sm['radarState'].leadOne
  ceiling = CS.vCruise * KPH if 0 < CS.vCruise < V_CRUISE_UNSET else V_CRUISE_UNSET
  street_type, speed_limit = car_map(sm)
  return LongInputs(
    long_enabled=long_enabled, long_override=long_override, v_ego=CS.vEgo, a_ego=CS.aEgo,
    cluster=CS.cruiseState.speedCluster, ceiling=ceiling, left_blinker=CS.leftBlinker, right_blinker=CS.rightBlinker,
    model_ok=bool(sm.alive['modelV2'] and sm.valid['modelV2']), big=bool(model.big), model_swaps=model_swaps(sm),
    t=list(model.position.t), x=list(model.position.x), v=list(model.velocity.x), rate_z=list(model.orientationRate.z),
    lane_change_state=model.meta.laneChangeState.raw, should_stop=bool(model.action.shouldStop),
    lead=bool(lead.present), lead_d=float(lead.dRel), lead_v=float(lead.vLead), coarse_steps=coarse_steps,
    personality=sm['selfdriveState'].personality.raw, map_pts=list(map_pts or []), street_type=street_type,
    speed_limit=speed_limit, crest_both=crest_both)


@dataclass
class Candidate:
  target: float      # m/s at the point
  a_req: float       # m/s^2 the point needs from the car
  dist: float        # m to the point
  near: bool = True  # inside the camera's near field
  drop: float = 0.   # m/s the car would be over the target there
  left: bool = False  # a bend to the left (for the blinker)
  steer: bool = False  # the car would take this bend over STEER_START_A_LAT: slowed for however small the drop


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


def projected(inp: LongInputs, dist: float, follow_lead: bool = False) -> float:
  """The car's speed when it reaches a point dist ahead: still accelerating toward the ACC's set speed. Leaving a slow
  section with the set speed back up, the car can reach a bend faster than it is now (logged in the profile search:
  an R 183 m bend entered at 77-85 km/h from 71 and accelerating, with no slowdown, because nothing was over the
  bend's speed yet). follow_lead (when a slowdown starts, never for alerts): a car close ahead holds the car to its own
  speed. Projected to the set speed behind one at 45 km/h, a turn 400 m ahead started a slowdown from 50 that had the
  car at 29 km/h 250 m before the turn (2026-12-06, until the driver pressed the accelerator); without the car ahead the
  projection is as before, so one that turns off is caught as soon as it is gone."""
  # toward the higher of the car's set speed and the driver's: ICBM may still be raising the one toward the other
  heading = max(inp.cluster, inp.ceiling if inp.ceiling < V_CRUISE_UNSET else 0.)
  if follow_lead and inp.lead and inp.lead_d <= max(LEAD_TIME_GAP * inp.v_ego, LEAD_MIN_DIST):
    heading = min(heading, max(inp.lead_v, inp.v_ego))
  # what the car is doing, not what the ACC could: counting the ACC's acceleration for any set speed over the car's
  # (reviewed 2026-12-02) capped the set speed ahead of gentle bends all the time on the owner's drives, +16 events and
  # +126 set speed changes in 1.55 h, for a pull-away alert it would have spared once in the closed loop
  if inp.a_ego <= 0. or heading <= inp.v_ego:
    return inp.v_ego
  # over distance, not time at today's speed: from a crawl that time is long and the speed came out far too high
  return min(heading, math.sqrt(inp.v_ego ** 2 + 2. * min(inp.a_ego, ACCEL_PROJECT_MAX) * max(dist, 0.)))


def binding(points, inp: LongInputs, lag: float, min_drop: float = 0., project: bool = False,
            steer: bool = False, follow_lead: bool = False) -> Candidate | None:
  """The point that needs the hardest braking among (dist, target, near) points the car would be at least min_drop
  over: at its speed now, or (project) at the speed it will have reached there (follow_lead: see projected). steer: a
  bend point (its curvature fifth) the car would take over STEER_START_A_LAT counts whatever its drop."""
  best = None
  for pt in points:
    dist, target, near = pt[:3]
    v_ref = max(inp.v_ego, projected(inp, dist, follow_lead)) if project else inp.v_ego
    over_steer = steer and len(pt) > 5 and pt[5] <= STEER_START_T and v_ref ** 2 * pt[4] > STEER_START_A_LAT
    if v_ref - target < 1e-3 or (v_ref - target < min_drop and not over_steer):
      continue
    a = required_decel(v_ref, target, dist, lag)
    if best is None or a > best.a_req:
      best = Candidate(target, a, dist, near, v_ref - target, pt[3] if len(pt) > 3 else False, over_steer)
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
    self.started_ahead = False  # the event started on a slowdown seen ahead and approached, not one beginning now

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
      startable = start is not None and may_start and (start.drop >= profile.min_drop_kph * KPH or start.steer) and \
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
      self.started_ahead = not now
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


class Town:
  """In town or not, from the car's map (see TOWN_HOLD_S). sure: told by the car's map (now or within TOWN_MEMORY_M) or
  by a speed limit, not only carried over from before."""
  def __init__(self):
    self.in_town: bool | None = None
    self.known: bool | None = None
    self.since_known = 0.   # m driven since the car's map last knew
    self.pending = 0
    self.sure = False

  def update(self, street_type: int, speed_limit: float, v_ego: float) -> bool:
    self.since_known += max(v_ego, 0.) * DT_MDL
    self.sure = True
    if street_type in (1, 2, 3):
      self.known, self.since_known = street_type == 1, 0.
      now = self.known
    elif self.known is not None and self.since_known <= TOWN_MEMORY_M:
      now = self.known
    elif speed_limit > 0.:
      now = speed_limit <= (TOWN_LIMIT_KPH + 1.) * KPH
    else:
      self.sure = False
      if self.in_town is None:  # nothing known yet: out of town for now, taken at once when the car's map first tells
        return False
      now = self.in_town
    if self.in_town is None:
      self.in_town = now
    elif now != self.in_town:
      self.pending += 1
      if self.pending >= frames(TOWN_HOLD_S):
        self.in_town, self.pending = now, 0
    else:
      self.pending = 0
    return self.in_town


class SmartCruiseControlLong:
  def __init__(self):
    self.model = Term(MODEL_PERSIST_S, persist_now_s=MODEL_PERSIST_NOW_S)
    self.curve = Term(CURVE_PERSIST_FAR_S, CURVE_PERSIST_NEAR_S)
    self.town = Town()
    self.in_town = False
    self.stop = Term(STOP_PERSIST_S, persist_now_s=STOP_PERSIST_S)
    self.terms = (self.model, self.curve, self.stop)

    self.trusted_frames = 0
    self.big = None
    self.model_swaps = 0
    self.lane_change_frames = 0
    self.slow_down_frames = 0
    self.slow_down_hold = 0
    self.ask_frames = 0       # frames the ACC has been asked to brake (its set speed far enough under the car's)
    self.map_confirmed: set = set()  # map nodes the camera confirmed this drive
    self.map_phantoms: set = set()   # map nodes the camera saw as straight this drive: not used again
    self.map_contra_frames = 0
    self.map_used = 0         # map bends in use this frame
    self.map_off = False      # the maps' bends are not used now: in town (MAP_UNSURE_ON_KPH)
    self.odo = 0.             # m driven
    self.drop_hold_v = V_CRUISE_UNSET  # held after the camera ruled out a map bend being slowed for (see the
                                       # note after MAP_UNSURE_OFF_KPH)
    self.drop_hold_until = 0.  # odo where that bend comes into the camera's near field
    self.drop_hold = False    # published: that hold is what SCC-L asks for now
    self.map_fast = False     # with the town unknown: the car has been over MAP_UNSURE_ON_KPH
    self.map_bend = False     # the curve term is slowing for a map bend the camera has not yet taken over
    self.curve_late = False   # the curve term is slowing for a late bend (LATE_A)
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
    self.slow_down_hold = 0
    self.ask_frames = 0
    self.stop_frames = 0
    self.hold_v = V_CRUISE_UNSET
    self.hold_entry = None
    self.hold_release_frames = 0
    self.bend_hold = False
    self.drop_hold_v = V_CRUISE_UNSET
    self.drop_hold = False
    self.curve_late = False

  def _map_allowed(self, inp: LongInputs) -> bool:
    """The maps' bends are used out of town only (MAP_UNSURE_ON_KPH); with the town unknown, once the car is fast."""
    if inp.v_ego >= MAP_UNSURE_ON_KPH * KPH:
      self.map_fast = True
    elif inp.v_ego < MAP_UNSURE_OFF_KPH * KPH and not self.curve.active:
      self.map_fast = False
    return not self.in_town if self.town.sure else self.map_fast

  def _map_points(self, inp: LongInputs, points, prof: Profile) -> tuple[list, list, list, list]:
    """The map's bends (inp.map_pts) as curve points past the camera's near field, (dist, target, near, left, curvature,
    t): what the set speed follows, the same with each bend's own speed (what decides when a slowdown starts; then those
    that may start whatever a car ahead holds the car to, for the warnings), and those the camera has confirmed (alerts
    use only these). An unconfirmed one's target is held at the speed the ACC can still
    finish from once the camera confirms it (which bounds what a bend that is not there costs), and starts a slowdown
    only if that is a real drop; one the camera sees as straight is dropped for the drive. Out of town only
    (_map_allowed)."""
    self.map_used = 0
    self.map_off = not self._map_allowed(inp)
    if not inp.map_pts or self.map_off:
      self.map_contra_frames = 0
      return [], [], [], []
    near_t = NEAR_T_BIG if inp.big else NEAR_T
    v = max(inp.v_ego, 1.)
    reach = points[-1][0] if points else 0.
    # from this speed the ACC brings the car to a bend's speed in the time the camera leaves it after confirming
    a_t = MAP_CONFIRM_DECEL * max(MAP_CONFIRM_T - ACC_LAG - max(prof.entry_s, ENTRY_S), 1.)
    seen = []  # (best distance, curvature, node, the camera's curvature there or None, its side, margin)
    unsure_kappa = {}
    for mp in inp.map_pts:
      d_safe, kappa, node = mp[0], mp[1], mp[2]
      margin = mp[3] if len(mp) > 3 else 0.
      unsure_kappa[node] = mp[4] if len(mp) > 4 else kappa  # how sharp it may be until the camera confirms it
      d = d_safe + margin  # the best estimate: matched against the camera, and used for alerts
      if node in self.map_phantoms or d / v <= near_t:
        continue  # dropped, or the camera's own near field
      cam_k, cam_left = None, False
      if d <= reach:
        win = max(MAP_MATCH_M, MAP_MATCH_FRAC * d)
        near_cam = [(p[2], p[5]) for p in points if abs(p[0] - d) <= win]
        if near_cam:
          cam_k, cam_left = max(near_cam)
      seen.append((d, kappa, node, cam_k, cam_left, margin))
    # confirmed: the camera's plan shows a comparable bend there; the whole bend (its nodes around) with it
    for d, kappa, _node, cam_k, _, _ in seen:
      if cam_k is not None and d / v <= MAP_CONFIRM_T and cam_k >= MAP_CONFIRM_RATIO * kappa:
        self.map_confirmed.update(n for dd, _, n, _, _, _ in seen if abs(dd - d) <= MAP_ZONE_M)
    # a bend both maps show: mapd's nodes are (lat, lon), the car map's ('car', segment, point)
    both = set()
    if inp.crest_both:
      car = [d for d, _, node, _, _, _ in seen if node[0] == 'car']
      osm = [d for d, _, node, _, _, _ in seen if node[0] != 'car']
      both = {node for d, _, node, _, _, _ in seen
              if any(abs(d - o) <= MAP_BOTH_M for o in (osm if node[0] == 'car' else car))}
    # contradicted: the camera close enough to be believed sees no bend where the map has one that matters
    contra = [d for d, kappa, node, cam_k, _, _ in seen if cam_k is not None and node not in self.map_confirmed and
              node not in both and d / v <= MAP_CONTRADICT_T and cam_k < MAP_CONTRADICT_RATIO * kappa and
              kappa * inp.v_ego ** 2 >= MAP_CONTRADICT_LAT]
    self.map_contra_frames = self.map_contra_frames + 1 if contra else 0
    if self.map_contra_frames >= frames(MAP_CONTRADICT_S):
      d0 = min(contra)
      self.map_phantoms.update(n for dd, _, n, _, _, _ in seen if abs(dd - d0) <= MAP_ZONE_M)
      self.map_contra_frames = 0
      if self.curve.active and self.map_bend:  # slowing for it: held, not sped back up, until the camera sees it close
        self.drop_hold_v = min(self.drop_hold_v, self.curve.output)
        self.drop_hold_until = self.odo + max(d0 - v * near_t, 0.)
    if len(self.map_confirmed) > MAP_MEMORY_MAX or len(self.map_phantoms) > MAP_MEMORY_MAX:
      self.map_confirmed.clear()
      self.map_phantoms.clear()
    out, starts, starts_alert, confirmed = [], [], [], []
    for d, kappa, node, cam_k, cam_left, margin in seen:
      if node in self.map_phantoms:
        continue
      sure = node in self.map_confirmed
      coarse = unsure_kappa.get(node, kappa) != kappa  # the car's own map: where a bend is, not how sharp
      if not sure:
        k_use = max(kappa, unsure_kappa.get(node, kappa))
      elif coarse and cam_k is not None:
        # confirmed: the camera's read sets how sharp (its own points too, if sharper), never under what confirmed it
        k_use = min(kappa, max(cam_k, MAP_CONFIRM_RATIO * kappa))
      else:
        k_use = kappa
      vc = math.sqrt(a_lat_limit(inp.v_ego, prof) / k_use)
      bend_v = math.sqrt(a_lat_limit(vc, prof) / k_use)
      target = bend_v if sure else max(bend_v, a_t + math.sqrt(a_t ** 2 + bend_v ** 2))
      # slowing aims at the near end of where the fix puts the bend; alerts at where it most likely is
      out.append((d - margin, target, False, cam_left if sure else False, kappa, d / v))
      start = (d - margin, bend_v, False, cam_left if sure else False, kappa, d / v)
      if sure or target < max(inp.v_ego, projected(inp, d - margin, follow_lead=True)) - prof.min_drop_kph * KPH:
        starts.append(start)
      if sure or target < max(inp.v_ego, projected(inp, d - margin)) - prof.min_drop_kph * KPH:
        starts_alert.append(start)
      if sure:
        confirmed.append((d, target, False, cam_left, kappa, d / v))
    self.map_used = len(out)
    return out, starts, starts_alert, confirmed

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
    # a new model starts from a reset history: a change of model (big or small) or any swap modeld counted, also one
    # that fell back within a frame and left `big` as it was
    if not inp.model_ok or inp.big != self.big or inp.model_swaps != self.model_swaps:
      self.trusted_frames = 0
    else:
      self.trusted_frames += 1
    self.big = inp.big if inp.model_ok else None
    self.model_swaps = inp.model_swaps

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
    self.odo += max(inp.v_ego, 0.) * DT_MDL
    self._update_trust(inp)
    self.in_town = self.town.update(inp.street_type, inp.speed_limit, inp.v_ego)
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
    # ...except a bend the car is speeding up into with nothing close ahead: pulling away from a give-way line into a
    # roundabout, or a slow car ahead turning off before a turn, the ACC heading for a set speed well over the bend's.
    # Lowered then, the ACC only goes up to the bend's speed (20 km/h at least) instead of toward the set speed
    lead_near = inp.lead and inp.lead_d <= max(LEAD_TIME_GAP * inp.v_ego, LEAD_MIN_DIST)
    may_start_curve = may_start or (inp.a_ego > 0. and not lead_near)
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
    # the map's bends past the camera's near field, and those of them the camera has confirmed (alerts use only these)
    map_pts, map_starts, map_starts_alert, map_confirmed = self._map_points(inp, points, prof)

    def entry(pts):  # aimed at: each point's speed reached the profile's entry_s before it, slowing before the bend
      return [(max(d - target * prof.entry_s, 0.), target, near, left, kappa, t) for d, target, near, left, kappa, t in pts]
    entry_pts = entry(curve_pts + map_pts)
    map_entry = {round(d, 2) for d, *_ in entry(map_pts)}
    # a start only on a point that really needs slowing for, from the speed the car will have there: a gentle bend being
    # driven never hides a sharp one ahead. Every bend, the camera's or a map's, starts once reaching its own speed needs
    # the profile's curve_a_start (CURVE_A_START)
    cprof = curve_profile(prof)
    start_pts = entry(curve_pts + map_starts)
    curve_start = binding(start_pts, inp, lag, min_drop=prof.min_drop_kph * KPH, project=True, steer=True, follow_lead=True)
    # the warnings below judge a bend as one that may start on the speed the car heads for, a car close ahead or not (it
    # may turn off): the start projected past it, exactly as before follow_lead
    alert_start = binding(entry(curve_pts + map_starts_alert), inp, lag, min_drop=prof.min_drop_kph * KPH, project=True,
                          steer=True)
    curve_demand, curve_cand = envelope(entry_pts, inp, lag)
    # where the bend is on the road (its approach is checked), not where its speed is aimed at
    # (a bend slowed for only for the steering, by less than the profile's smallest drop, is watched from where its speed
    # first falls under the car's, so it too has to approach before it starts)
    onset_drop = 1. * KPH if (curve_start is not None and curve_start.steer and curve_start.drop < prof.min_drop_kph * KPH) \
      else prof.min_drop_kph * KPH
    curve_onset = onset_distance([(pt[0], pt[1]) for pt in curve_pts + map_pts], inp.v_ego - onset_drop)
    v_curve = self.curve.update(curve_start, curve_onset, curve_demand, curve_cand, inp.v_ego, may_start_curve, cprof)
    late_keys = {round(d, 2) for d, *_ in entry(curve_pts + map_confirmed)}
    self.curve_late = bool(self.curve.active and curve_cand is not None and curve_cand.a_req >= LATE_A and
                           round(curve_cand.dist, 2) in late_keys)
    binding_now = self.curve.candidate if self.curve.active else None
    self.map_bend = binding_now is not None and round(binding_now.dist, 2) in map_entry
    # bend hold: not speeding up into or through a bend; the lower of the two is the curve's demand
    v_hold = self._bend_hold(curve_pts + map_confirmed, inp, prof, lane_change)
    self.bend_hold = v_hold < v_curve
    v_curve = min(v_curve, v_hold)
    # a map bend the camera has just ruled out: held where it was until its place is in the camera's near field
    if self.drop_hold_v < V_CRUISE_UNSET and self.odo >= self.drop_hold_until:
      self.drop_hold_v = V_CRUISE_UNSET
    self.drop_hold = self.drop_hold_v < v_curve
    v_curve = min(v_curve, self.drop_hold_v)

    # stop: the model plans to stop with no car ahead
    # a stop on the plan's own speeds too: shifting the plan to the measured speed never turns a stop into a slowdown
    stop_pt = onset_distance([(p[0], min(p[1], p[6])) for p in points], STOP_PLAN_KPH * KPH)
    if stop_pt is None and inp.should_stop and points:
      stop_pt = points[0][0]
    # one the plan slows to, not where the car is crawling now (pulling away); once seen, held whatever the speed
    slows_to_it = stop_pt is not None and (self.stop.active or self.stop_frames > 0 or max(
      [inp.v_ego] + [p[1] for p in points if p[0] < stop_pt]) >= (STOP_PLAN_KPH + STOP_FROM_KPH) * KPH)
    lead_close = inp.lead and inp.lead_d < STOP_LEAD_DIST
    stop_seen = trusted and stop_pt is not None and slows_to_it and not lead_close
    self.stop_frames = self.stop_frames + 1 if stop_seen else 0
    stop_cand, stop_demand = None, V_CRUISE_UNSET
    # in town to STOP_TOWN_KPH at any speed; out of town to the profile's target, only under STOP_LOWER_MAX_KPH
    stop_target = STOP_TOWN_KPH * KPH if self.in_town else prof.stop_target_kph * KPH
    if stop_seen and consistent and (self.in_town or inp.v_ego < STOP_LOWER_MAX_KPH * KPH):
      target = stop_target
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
    at_speed = not self.in_town and inp.v_ego >= STOP_LOWER_MAX_KPH * KPH
    if stop_seen or (open_ended and at_speed):
      # a planned stop is the stop term's alone (owner choice): to its target in town or out of town under
      # STOP_LOWER_MAX_KPH, a chime only above that out of town, so the model term never takes the set speed lower for
      # it, nor lowers at speed for it
      floor = max(floor, inp.v_ego if at_speed else stop_target)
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
    if reason == LongReason.curve and (self.bend_hold or self.drop_hold):
      cand = None  # a hold has no point to brake for
    self.bend_hold = self.bend_hold and reason == LongReason.curve and out < V_CRUISE_UNSET
    self.drop_hold = self.drop_hold and reason == LongReason.curve and out < V_CRUISE_UNSET
    self.reason = reason if out < V_CRUISE_UNSET else LongReason.none

    # alerts: the road needs more braking than the stock ACC gives, from this frame's points only
    # judged on where the bends really are: the entry margin is a comfort choice, not braking the ACC lacks
    alert_pts = curve_pts + map_confirmed
    curve_alert = binding(alert_pts, inp, lag, min_drop=prof.min_drop_kph * KPH, project=True)
    hard = [c for c in (curve_alert, self.stop.candidate if self.stop.active else None,
                        self.model.candidate if self.model.active else None) if c is not None]
    hardest = max(hard, key=lambda c: c.a_req, default=None)
    needs = hardest is not None and hardest.a_req > ACC_DECEL_CAP + SLOW_DOWN_MARGIN and \
            inp.v_ego - hardest.target >= SLOW_DOWN_DROP_KPH * KPH
    # a bend tighter than the ACC can slow for at all: even at its lowest speed (its 20 km/h floor plus the band it
    # only coasts in) the car would be over the profile's limit there
    v_floor = MIN_V + ACC_GAP_BASE_KPH * KPH
    tight = [pt for pt in alert_pts if inp.v_ego > pt[1] + 2. * KPH and
             v_floor ** 2 * pt[4] > a_lat_limit(v_floor, prof) + TOO_TIGHT_MARGIN]
    # ...and a bend the car would reach faster than the steering is known to follow (STEER_A_LAT), the ACC braking its
    # hardest from now or at its lowest set speed: a roundabout or a turn too tight for that even at 20 km/h, or a bend
    # the ACC cannot slow for in time. On the near plan only, where the model reads bends right
    # Once SCC-L's set speed has asked the ACC to brake long enough for it to answer, a weaker braking than fitted counts:
    # what it gives for what it is asked (its set speed's gap under the car's speed), scaled to its full braking. Not
    # merely the car's acceleration while the presses still bring a high set speed down, or after a raise: that is no
    # braking asked for yet, and it alerted for bends then taken at 2.15 m/s^2. Never a car ahead's braking, nor a bend
    # hold's, which does not brake
    lead_close = inp.lead and inp.lead_d <= max(LEAD_TIME_GAP * inp.v_ego, LEAD_MIN_DIST)
    a_asked = min(ACC_DECEL_CAP, max(inp.v_ego - inp.cluster - ACC_GAP_BASE_KPH * KPH, 0.) / (ACC_GAP_KPH_PER_MS2 * KPH))
    self.ask_frames = self.ask_frames + 1 if (self.active and not self.bend_hold and a_asked >= 0.2) else 0
    braking_event = self.ask_frames >= frames(ACC_LAG + DECEL_SEEN_AFTER_S)
    decel_seen = ACC_DECEL_CAP * min(1., max(-inp.a_ego, 0.) / a_asked) if braking_event and not lead_close else None
    # where the ACC goes if nothing holds it back, while the car is speeding up toward its set speed (a car ahead gone,
    # pulling away): that set speed, or, while SCC-L lowers it (or is about to, for a bend), only as far as the car speeds
    # up until the presses have brought it down. Not while it only runs under its set speed without speeding up (the
    # car's own predictive ACC holding it down for a bend, a car further ahead): replayed on the owner's drives that
    # doubled "Slow Down" for nothing. Over its set speed the ACC is slowing: the braking above is what counts
    speeding_up = inp.a_ego > HEADING_ACCEL
    heading = inp.cluster if speeding_up and 0. < inp.cluster < V_CRUISE_UNSET and inp.cluster > inp.v_ego else None
    lowering_to = out if out < V_CRUISE_UNSET else (
      curve_demand if may_start_curve and alert_start is not None and curve_demand < V_CRUISE_UNSET else None)
    if heading is not None and lowering_to is not None:
      # the presses bring the set speed down while the car still speeds up: it peaks, then the ACC brakes from there.
      # 10 km/h steps only once a slowdown has held COARSE_MIN_EVENT_S (1 km/h ones until then)
      drop = max(heading - max(lowering_to, inp.v_ego), 0.)
      fine_s = max(COARSE_MIN_EVENT_S - (self.event_frames * DT_MDL if self.active else 0.), 0.) if inp.coarse_steps else math.inf
      fine = min(drop, PRESS_RATE_KPH * KPH * fine_s)
      t_press = fine / (PRESS_RATE_KPH * KPH) + (drop - fine) / (PRESS_RATE_COARSE_KPH * KPH)
      peak = min(heading, inp.v_ego + ACC_ACCEL_MAX * t_press)

      def arrive(dist: float) -> float:
        return arrival_after_peak(inp, dist, peak, decel_seen)
    else:
      def arrive(dist: float) -> float:
        return arrival_speed(inp, dist, lag, decel_seen, heading)
    tight += [pt for pt in alert_pts if pt[5] <= STEER_ALERT_T and arrive(pt[0]) ** 2 * pt[4] > STEER_A_LAT]
    too_tight = bool(tight)
    # a turn the driver signals, under LANE_CHANGE_SPEED_KPH, on the blinker's side, is theirs to brake for
    def signalled(c_left: bool) -> bool:
      return inp.v_ego < LANE_CHANGE_SPEED_KPH * KPH and ((inp.left_blinker and c_left) or (inp.right_blinker and not c_left))
    if needs and hardest is not None and signalled(hardest.left):
      needs = False
    if too_tight and all(signalled(pt[3]) for pt in tight):
      too_tight = False
    self.slow_down_frames = self.slow_down_frames + 1 if (needs or too_tight) else 0
    if self.slow_down_frames >= frames(SLOW_DOWN_PERSIST_S):
      self.slow_down_hold = frames(SLOW_DOWN_HOLD_S)
    else:
      self.slow_down_hold = max(0, self.slow_down_hold - 1)
    self.slow_down = self.slow_down_hold > 0
    self.curve_ahead = (alert_start is not None and self.engaged_frames <= frames(CURVE_AHEAD_WINDOW_S) and
                        inp.cluster - alert_start.target >= CURVE_AHEAD_KPH * KPH)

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
    out = float(out)  # plain: a numpy value here made every flag below numpy, which capnp refuses
    self.active = bool(out < V_CRUISE_UNSET)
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
    if not self.active:
      self.map_bend = False
    if state in (LongState.disabled, LongState.overriding):
      self.v_model = self.v_curve = V_CRUISE_UNSET
      self.stop_ahead = self.slow_down = self.curve_ahead = False
      self.lead_floor = 0.
      self.suppressed = lane_change
    # 10 km/h steps only for a slowdown that has held, or a late bend (LATE_A), and is still seen on this frame's plan (a
    # short glitch, or a slowdown being held after its point went, never gets one), and for raising back up
    held = self.event_frames >= frames(COARSE_MIN_EVENT_S) or \
      (self.curve_late and self.curve.started_ahead and reason == LongReason.curve)
    self.coarse_steps = inp.coarse_steps and (not self.active or (held and cand is not None))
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
