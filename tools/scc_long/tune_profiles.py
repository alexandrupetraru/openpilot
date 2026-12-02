#!/usr/bin/env python3
"""
Searches SCC-L's Driving Personality profiles (long_controller.PROFILES) in closed loop: SCC-L, the real ICBM and the
stock-ACC plant (car/tests/stock_acc_plant.py) on a suite of roads, so a profile's values are the ones that make the
car actually do what the profile is for, given how the ACC lags and brakes.

What each profile is for: the lateral acceleration the car should reach in a bend, by speed (TARGETS), as calm,
average and brisk drivers corner (lower at speed). A candidate is scored on
  - bends without a "Slow Down" alert: how far the achieved peak goes over its target (twice as bad) or stays under
    it (slowed more than needed); a bend the ACC cannot slow for is the driver's, so it counts as its alert instead;
  - each alert (the driver had to brake), progress (time on the roads, back up to the set speed after a bend) and
    presses per km, as smaller terms;
the same weights for every profile, whose character is only its target. The stop target and the margin over a car
ahead are preferences, not tuned: they hardly move the score and the search would only push them up.
and rejected outright if it breaks a hard rule: a press on a noisy or phantom-laden road, the set speed over the
driver's or under 20 km/h, a bend taken over its target + 0.8 m/s^2 with no "Slow Down" before it, a stop line
reached over 40 km/h, or not following the model's own planned slowdown at all.

Standard is never searched: it is SCC-L with no profile chosen (the default, an unknown value), and stays so. It is
scored as the reference. Relaxed and Aggressive are searched each on its own side of it: every value at least as calm
(Relaxed) or as brisk (Aggressive) as Standard's.

The plant's ACC constants come from fit_acc_plant.py (2026-11-28, one drive); re-run this after every refit.

  PYTHONPATH=/data/openpilot python tools/scc_long/tune_profiles.py --samples 300 --refine 200 --jobs 4 --out tune.json
"""
import argparse
import json
import math
import multiprocessing
import random
import sys
import time
from dataclasses import replace

import numpy as np

from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.car.tests.test_icbm_scc_long_scenarios import Loop
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.tests.test_long_controller import bend

P = log.LongitudinalPersonality
NAMES = {P.relaxed: "relaxed", P.standard: "standard", P.aggressive: "aggressive"}
KPH = 1 / 3.6

# the lateral acceleration a profile should reach in a bend, at 40 and 130 km/h entry speed (interpolated). 2026-12-02:
# Standard took the old Relaxed's values and target (the owner: "the values of relaxed should be for standard"); Relaxed
# is calmer, Aggressive brisker but under the steering's tested 2.5 m/s^2 (long_controller.STEER_A_LAT), where the
# plans stop anyway (A_LAT_PLAN_MAX 2.2)
TARGETS = {P.relaxed: (1.7, 1.2), P.standard: (2.0, 1.4), P.aggressive: (2.3, 1.7)}
# weights, the same for every profile: bends over target, under target, per alert, time, presses per km
W_OVER, W_UNDER, W_ALERT, W_TIME, W_PRESS = 8., 4., 0.15, 1., 0.02
OVER_UNWARNED = 0.8   # m/s^2 over the target with no alert: rejected
STOP_LINE_MAX = 40.   # km/h: rejected over this

# searched ranges, each profile on its own side of Standard's values (lc.STANDARD)
_S = lc.STANDARD
RANGES = {
  P.relaxed: {"a_lat_lo": (1.2, _S.a_lat_v[0]), "a_lat_hi": (0.8, _S.a_lat_v[1]), "a_start": (0.05, _S.a_start),
              "min_drop_kph": (3., _S.min_drop_kph), "release_s": (_S.release_s, 2.0), "restore_delay_s": (_S.restore_delay_s, 4.0)},
  P.aggressive: {"a_lat_lo": (_S.a_lat_v[0], 3.8), "a_lat_hi": (_S.a_lat_v[1], 2.8), "a_start": (_S.a_start, 1.0),
                 "min_drop_kph": (_S.min_drop_kph, 10.), "release_s": (0.1, _S.release_s), "restore_delay_s": (0.6, _S.restore_delay_s)},
}

# training bends (entry speed km/h, radius m, length m); held-out ones for validation
BENDS = [(50, 25, 50), (50, 15, 40), (60, 44, 70), (60, 80, 80), (70, 60, 70), (80, 120, 100), (90, 120, 100),
         (90, 200, 120), (100, 60, 80), (100, 150, 120), (110, 250, 150), (130, 400, 200)]
BENDS_HELD_OUT = [(40, 20, 40), (55, 35, 60), (75, 90, 90), (85, 160, 120), (95, 100, 90), (120, 300, 150)]
ROAD_SEEDS, ROAD_SEEDS_HELD_OUT = range(2000, 2008), range(3000, 3008)


def target_lat(p, v):
  lo, hi = TARGETS[p]
  return float(np.interp(v, [40 * KPH, 130 * KPH], [lo, hi]))


def profile_from(p, x):
  return replace(lc.PROFILES[p], a_lat_v=(x["a_lat_lo"], min(x["a_lat_hi"], x["a_lat_lo"])), a_start=x["a_start"],
                 min_drop_kph=x["min_drop_kph"], release_s=x["release_s"], restore_delay_s=x["restore_delay_s"])


def current(p):
  prof = lc.PROFILES[p]
  return {"a_lat_lo": prof.a_lat_v[0], "a_lat_hi": prof.a_lat_v[1], "a_start": prof.a_start, "min_drop_kph": prof.min_drop_kph,
          "release_s": prof.release_s, "restore_delay_s": prof.restore_delay_s}


class Reject(Exception):
  pass


def bend_case(p, v0, radius, length, big=False, start=450.):
  loop = Loop(v0, v0, bend(start, length, radius), personality=p, big=big)
  alerted = False
  peak, peak_v = 0., 0.
  while loop.car.s < start + length:
    loop.step()
    alerted |= loop.scc.slow_down and loop.car.s < start
    if start <= loop.car.s:
      lat = loop.car.v ** 2 / radius
      if lat > peak:
        peak, peak_v = lat, loop.car.v
  t0 = loop.frame
  while loop.car.set_kph < v0 and loop.frame - t0 < 3000:
    loop.step()
  sets = [st for _, _, st in loop.trace]
  if max(sets) > v0 or min(sets) < 20:
    raise Reject(f"set speed {min(sets)}-{max(sets)} for {v0}")
  tgt = target_lat(p, peak_v)
  if peak > tgt + OVER_UNWARNED and not alerted:
    raise Reject(f"bend R{radius} from {v0}: {peak:.2f} m/s^2 unwarned")
  if peak > lc.STEER_A_LAT + 0.05 and not alerted:
    raise Reject(f"bend R{radius} from {v0}: {peak:.2f} m/s^2, past the steering's tested range, unwarned")
  return {"peak": peak, "target": tgt, "back_s": (loop.frame - t0) * 0.01, "presses": loop.car.presses, "alerted": alerted}


def road_case(p, seed, big=False):
  rng = random.Random(seed)
  ceiling = rng.choice([50, 60, 70, 90, 100, 110])
  bends, s = [], 150.
  while s < 3000.:
    s += rng.uniform(80, 600)
    bends.append((s, rng.uniform(20, 160), rng.choice([rng.uniform(25, 80), rng.uniform(80, 250), rng.uniform(250, 900)])))
    s += bends[-1][1]

  def road(x):
    for a, length, radius in bends:
      if a <= x <= a + length:
        return 1. / radius
    return 0.
  loop = Loop(ceiling, ceiling, road, personality=p, big=big)
  over, alerts, lat_abs = [], [], []
  while loop.car.s < 3000. and loop.frame < 40000:
    loop.step()
    if loop.scc.slow_down:
      alerts.append(loop.car.s)
    k = road(loop.car.s)
    if k:
      lat = loop.car.v ** 2 * k
      over.append((loop.car.s, lat - target_lat(p, loop.car.v)))
      lat_abs.append((loop.car.s, lat))
  sets = [st for _, _, st in loop.trace]
  if max(sets) > ceiling or min(sets) < 20:
    raise Reject(f"road {seed}: set speed {min(sets)}-{max(sets)}")
  for a, length, radius in bends:
    worst = max((e for x, e in over if a <= x <= a + length), default=-9.)
    if worst > OVER_UNWARNED and not any(a - 250. <= al <= a + 10. for al in alerts):
      raise Reject(f"road {seed}: bend R{radius:.0f} {worst:+.2f} over target unwarned")
    worst_abs = max((lat for x, lat in lat_abs if a <= x <= a + length), default=0.)
    if worst_abs > lc.STEER_A_LAT + 0.05 and not any(a - 250. <= al <= a + 10. for al in alerts):
      raise Reject(f"road {seed}: bend R{radius:.0f} at {worst_abs:.2f} m/s^2, past the steering's tested range, unwarned")
  peaks = []  # per bend: (peak - target, alerted before it)
  for a, length, _radius in bends:
    errs = [e for x, e in over if a <= x <= a + length]
    if errs:
      peaks.append((max(errs), any(a - 250. <= al <= a + 10. for al in alerts)))
  return {"time": loop.frame * 0.01, "dist": loop.car.s, "presses": loop.car.presses, "peaks": peaks}


def phantom_cases(p):
  """Every one must press nothing."""
  rng = random.Random(4)
  for big in (False, True):
    loops = [
      Loop(90, 90, noise=lambda t: rng.uniform(-1., 1.) * min(1., t / 10.) * 1.1, personality=p, big=big).drive(120.),
      Loop(70, 70, plan_v=lambda car_, t: car_.v - (max(0., t - 3.) * 2. if (car_.time % 10.) < 0.3 else 0.), personality=p, big=big).drive(60.),
      Loop(50, 50, plan_v=lambda car_, t: car_.v - 0.3 * t, personality=p, big=big).drive(40.),
      Loop(80, 80, plan_v=lambda car_, t: car_.v + 2., personality=p, big=big).drive(30.),
    ]
    for i, loop in enumerate(loops):
      if loop.car.presses:
        raise Reject(f"phantom case {i} ({'big' if big else 'small'}): {loop.car.presses} presses")


def lead_case(p):
  v0, v1 = 40 / 3.6, 70 / 3.6

  def lead(time, s):
    ramp = min(max(time - 30., 0.), v1 - v0)
    return 60. + v0 * time + 0.5 * ramp ** 2 + (v1 - v0) * max(time - 30. - (v1 - v0), 0.) - s, v0 + ramp
  loop = Loop(60, 70, plan_v=lambda car_, t: max(40 / 3.6, car_.v - 1.5 * t), lead=lead, personality=p).drive(30.)
  t0 = loop.frame
  while loop.car.v_kph < 65 and loop.frame - t0 < 6000:
    loop.step()
  return (loop.frame - t0) * 0.01


def stop_case(p):
  def plan_v(car_, t, stop_at=150.):
    t_on = max(0., (stop_at - car_.s - 55.) / max(car_.v, 1.))
    return car_.v if t <= t_on else max(0., car_.v - 2.0 * (t - t_on))
  loop = Loop(50, 50, plan_v=plan_v, personality=p)
  while loop.car.s < 150.:
    loop.step()
  if loop.car.v_kph > STOP_LINE_MAX:
    raise Reject(f"stop line at {loop.car.v_kph:.0f} km/h")
  return loop.car.v_kph


def model_slow_case(p, big):
  def plan_v(car_, t, a=250., b=400.):
    x = car_.s + car_.v * t
    if x < a - 40:
      return car_.v
    return max(40 / 3.6, car_.v - 1.0 * t) if x <= b else car_.v + 0.5 * t
  loop = Loop(60, 60, plan_v=plan_v, personality=p, big=big)
  while loop.car.s < 450.:
    loop.step()
  lowest = min(st for _, _, st in loop.trace)
  if lowest > 55:
    raise Reject(f"model slowdown not followed ({'big' if big else 'small'}): lowest {lowest}")
  return lowest


def evaluate(args):
  p, x, held_out = args
  saved = lc.PROFILES[p]
  lc.PROFILES[p] = profile_from(p, x)
  try:
    phantom_cases(p)
    bends = [bend_case(p, *b) for b in (BENDS_HELD_OUT if held_out else BENDS)]
    roads = [road_case(p, seed, big=(seed % 2 == 1)) for seed in (ROAD_SEEDS_HELD_OUT if held_out else ROAD_SEEDS)]
    keepup = lead_case(p)
    line = stop_case(p)
    slow = [model_slow_case(p, big) for big in (False, True)]
    errs = [(b["peak"] - b["target"], b["alerted"]) for b in bends] + [pk for r in roads for pk in r["peaks"]]
    quiet = [e for e, alerted in errs if not alerted]
    alerts = sum(alerted for _, alerted in errs)
    over = float(np.mean([max(0., e) ** 2 for e in quiet])) if quiet else 0.
    under = float(np.mean([max(0., -e) ** 2 for e in quiet])) if quiet else 0.
    dist = sum(r["dist"] for r in roads)
    time_cost = sum(r["time"] for r in roads) / dist * 1000. / 60. + np.mean([b["back_s"] for b in bends]) / 10. + keepup / 10.
    presses = (sum(r["presses"] for r in roads) + sum(b["presses"] for b in bends)) / (dist / 1000. + len(bends) * 0.6)
    cost = W_OVER * over + W_UNDER * under + W_ALERT * alerts + W_TIME * time_cost + W_PRESS * presses
    metrics = {"over": round(float(over), 4), "under": round(float(under), 4), "time_min_per_km": round(sum(r["time"] for r in roads) / dist * 1000. / 60., 3),
               "back_s": round(float(np.mean([b["back_s"] for b in bends])), 2), "keepup_s": round(keepup, 1),
               "presses_per_km": round(presses, 1), "stop_line_kph": round(line, 1), "model_slow_lowest": slow,
               "bend_peaks": [round(b["peak"], 2) for b in bends], "bend_targets": [round(b["target"], 2) for b in bends],
               "alerts": alerts, "rms_err_quiet": round(float(np.sqrt(np.mean(np.square(quiet)))) if quiet else 0., 3)}
    return {"x": x, "cost": float(cost), "metrics": metrics, "reject": None}
  except Reject as e:
    return {"x": x, "cost": math.inf, "metrics": None, "reject": str(e)}
  finally:
    lc.PROFILES[p] = saved


def sample(rng, p, around=None, scale=0.15):
  x = {}
  for k, (lo, hi) in RANGES[p].items():
    if around is None:
      x[k] = rng.uniform(lo, hi)
    else:
      x[k] = min(hi, max(lo, around[k] + rng.gauss(0., scale * (hi - lo))))
  x["a_lat_hi"] = min(x["a_lat_hi"], x["a_lat_lo"])
  return {k: min(RANGES[p][k][1], max(RANGES[p][k][0], round(v, 2))) for k, v in x.items()}


def search(p, samples, refine, jobs, seed=0, log_fh=None):
  rng = random.Random(seed + int(p))
  ctx = multiprocessing.get_context("fork")
  results = []
  with ctx.Pool(jobs) as pool:
    first = [current(p)] + [sample(rng, p) for _ in range(samples)]
    results += pool.map(evaluate, [(p, x, False) for x in first], chunksize=1)
    for rnd in range(max(1, refine // 50)):
      ok = sorted((r for r in results if r["reject"] is None), key=lambda r: r["cost"])[:5]
      if not ok:
        break
      scale = 0.12 / (rnd + 1)
      batch = [sample(rng, p, ok[i % len(ok)]["x"], scale) for i in range(min(50, refine - rnd * 50))]
      results += pool.map(evaluate, [(p, x, False) for x in batch], chunksize=1)
      if log_fh:
        best = min(results, key=lambda r: r["cost"])
        print(f"  {NAMES[p]} round {rnd}: best {best['cost']:.3f}", file=log_fh, flush=True)
    ok = sorted((r for r in results if r["reject"] is None), key=lambda r: r["cost"])[:5]
    held = pool.map(evaluate, [(p, r["x"], True) for r in ok] + [(p, current(p), True)], chunksize=1)
  return results, ok, held


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("--samples", type=int, default=300)
  ap.add_argument("--refine", type=int, default=200)
  ap.add_argument("--jobs", type=int, default=max(1, multiprocessing.cpu_count() - 1))
  ap.add_argument("--profiles", default="relaxed,aggressive", help="Standard is never searched")
  ap.add_argument("--out")
  args = ap.parse_args()
  out = {}
  with multiprocessing.get_context("fork").Pool(min(args.jobs, 2)) as pool:
    ref, ref_held = pool.map(evaluate, [(P.standard, current(P.standard), False), (P.standard, current(P.standard), True)])
  out["standard"] = {"fixed": True, "current": ref, "held_out_current": ref_held}
  print(f"standard (fixed, the reference): cost {ref['cost']:.3f} held out {ref_held['cost']:.3f}", file=sys.stderr, flush=True)
  for name in args.profiles.split(","):
    if name == "standard":
      continue
    p = next(k for k, v in NAMES.items() if v == name)
    t = time.monotonic()
    results, top, held = search(p, args.samples, args.refine, args.jobs, log_fh=sys.stderr)
    rejected = sum(r["reject"] is not None for r in results)
    reasons = {}
    for r in results:
      if r["reject"]:
        key = r["reject"].split(":")[0]
        reasons[key] = reasons.get(key, 0) + 1
    out[name] = {"evaluated": len(results), "rejected": rejected, "reject_reasons": reasons, "current": results[0],
                 "top": top, "held_out_top": held[:-1], "held_out_current": held[-1], "seconds": round(time.monotonic() - t)}
    best = top[0] if top else None
    cur = results[0]
    cur_txt = f"{cur['cost']:.3f}" + (f" ({cur['reject']})" if cur['reject'] else "")
    best_txt = f"{best['cost']:.3f} {best['x']}" if best else "none"
    print(f"{name}: {len(results)} evaluated, {rejected} rejected in {time.monotonic() - t:.0f} s; current cost {cur_txt}; best {best_txt}",
          file=sys.stderr)
  if args.out:
    with open(args.out, "w") as fh:
      json.dump(out, fh, indent=1)
  print(json.dumps({k: {"best": v["top"][0]["x"] if v.get("top") else None,
                        "best_cost": v["top"][0]["cost"] if v.get("top") else None,
                        "current_cost": v["current"]["cost"]} for k, v in out.items()}, indent=1))


if __name__ == "__main__":
  main()
