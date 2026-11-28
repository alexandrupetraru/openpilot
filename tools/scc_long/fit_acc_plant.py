#!/usr/bin/env python3
"""
Fits the stock ACC's answer to its set speed from logged drives, for long_controller's ACC constants and the
closed-loop plant (car/tests/stock_acc_plant.py).

System identification, not binned medians: on every engaged stretch with no pedal, no car within 80 m and the car
over 15 km/h (>= 8 s), the plant's model is simulated on the logged set speeds and compared with the logged
acceleration. Braking (set speed >= 2 km/h under the car's speed) is fitted first, over a grid of
  lag (s) + tau (s, the drivetrain): what long_controller calls ACC_LAG is their sum;
  base (km/h under the car's speed the ACC only coasts in) -> ACC_GAP_BASE_KPH;
  slope (km/h of further gap per m/s^2 of braking)        -> ACC_GAP_KPH_PER_MS2;
  cap (m/s^2, the most it brakes for a lowered set speed)  -> ACC_DECEL_CAP;
then acceleration (k_acc m/s^2 per km/h, a_acc_max) with those fixed. The stretches are bootstrapped to show how
firm each value is. Binned medians of acceleration against the gap (the earlier method) mix the ACC's lag and ramp
into the answer and gave a negative coast band and a 0.05 s lag on the owner's first drive.

  PYTHONPATH=/data/openpilot python tools/scc_long/fit_acc_plant.py /data/media/0/realdata/<route>--* [--boot 12]
"""
import argparse
import itertools
import json
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from logs import load, rlogs

KPH = 1 / 3.6
DT = 0.05
MIN_STRETCH_S = 8.
GRID = {
  'lag': (0.2, 0.3, 0.4, 0.5, 0.6, 0.8, 1.0),
  'tau': (0.3, 0.45, 0.6, 0.8, 1.0),
  'base': (0., 0.5, 1., 2., 4.),
  'slope': (6., 8., 10., 12., 15., 20.),
  'cap': (0.5, 0.7, 0.9, 1.2, 1.5, 2.0),
}
ACCEL_GRID = {'k_acc': (0.03, 0.05, 0.07, 0.1, 0.15), 'a_acc_max': (0.5, 0.7, 0.9, 1.2)}


def stretches(recs):
  """(v, a, set speed) arrays of the clean engaged stretches, in m/s and m/s^2."""
  out = []
  for rec in recs:
    v, a, cl, t = rec['v_ego'], rec['a_ego'], rec['cluster'], rec['t']
    ok = (rec['enabled'] > 0.5) & (rec['gas'] < 0.5) & (rec['brake'] < 0.5) & \
         ~((rec['lead'] > 0.5) & (rec['lead_d'] < 80.)) & (v > 15 * KPH) & (cl > 1.)
    edges = np.flatnonzero(np.diff(np.r_[0, ok.astype(int), 0]))
    for s, e in zip(edges[::2], edges[1::2], strict=True):
      if t[e - 1] - t[s] >= MIN_STRETCH_S:
        out.append((v[s:e], a[s:e], cl[s:e]))
  return out


def errors(p, wins):
  """rms (all frames, braking frames) of the simulated acceleration against the logged one, and the braking count."""
  lag, tau, base, slope, cap, k_acc, a_max = p
  n_lag = int(round(lag / DT))
  k = min(1., DT / tau)
  err, dec = [], []
  for v, a, cl in wins:
    gap = (v - cl) / KPH
    cmd = np.where(gap <= 0, np.minimum(k_acc * -gap, a_max),
                   np.where(gap <= base, -0.05, -np.minimum((gap - base) / slope, cap)))
    cmd = np.r_[np.full(n_lag, cmd[0]), cmd[:len(cmd) - n_lag]]
    am = np.empty_like(cmd)
    am[0] = a[0]
    for i in range(1, len(cmd)):
      am[i] = am[i - 1] + (cmd[i] - am[i - 1]) * k
    skip = n_lag + 5
    e = am[skip:] - a[skip:]
    err.append(e)
    dec.append(e[gap[skip:] > 2.])
  e, d = np.concatenate(err), np.concatenate(dec)
  return float(np.sqrt(np.mean(e ** 2))), (float(np.sqrt(np.mean(d ** 2))) if len(d) else np.nan), int(len(d))


def fit_on(wins):
  braking = min((errors(p + (0.05, 0.9), wins)[1], p) for p in itertools.product(*GRID.values()))[1]
  accel = min((errors(braking + q, wins)[0], q) for q in itertools.product(*ACCEL_GRID.values()))[1]
  return braking + accel


def fit(recs, boot=12, seed=0):
  wins = stretches(recs)
  res = {'stretches': len(wins), 'minutes': round(sum(len(w[0]) for w in wins) * DT / 60., 1)}
  if not wins:
    return res
  p = fit_on(wins)
  rms_all, rms_dec, n_dec = errors(p, wins)
  res.update({'braking_seconds': round(n_dec * DT, 1), 'rms_accel': round(rms_all, 3), 'rms_braking': round(rms_dec, 3),
              'plant': dict(zip(list(GRID) + list(ACCEL_GRID), p, strict=True))})
  res['long_controller'] = {'ACC_LAG': round(p[0] + p[1], 2), 'ACC_GAP_BASE_KPH': p[2], 'ACC_GAP_KPH_PER_MS2': p[3],
                            'ACC_DECEL_CAP': p[4]}
  if boot:
    rng = np.random.default_rng(seed)
    samples = np.array([fit_on([wins[i] for i in rng.integers(0, len(wins), len(wins))])[:5] for _ in range(boot)])
    res['bootstrap'] = {name: sorted(samples[:, i].tolist()) for i, name in enumerate(GRID)}
  return res


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+')
  ap.add_argument('--boot', type=int, default=12, help='bootstrap resamples of the stretches (0: none)')
  args = ap.parse_args()
  print(json.dumps(fit([load(f) for f in rlogs(args.paths)], args.boot), indent=1))


if __name__ == '__main__':
  main()
