#!/usr/bin/env python3
"""
Fits the stock ACC's answer to its set speed from logged drives, for long_controller's ACC constants and the
closed-loop plant (car/tests/stock_acc_plant.py):
  - lag: from a set speed dropped under the car's speed to the car braking (a_ego < -0.2 m/s^2);
  - braking against the gap: a_ego(t + lag) binned by (vEgo - set speed) -> ACC_GAP_BASE_KPH, ACC_GAP_KPH_PER_MS2,
    ACC_DECEL_CAP (95th percentile of braking);
  - acceleration against a set speed over the car's speed -> k_acc, a_acc_max.
Only engaged frames with no pedal, no lead within 80 m and the car above 20 km/h.

  PYTHONPATH=/data/openpilot python tools/scc_long/fit_acc_plant.py /data/media/0/realdata/<route>--*
"""
import argparse
import json
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from logs import load, rlogs

KPH = 1 / 3.6


def fit(recs):
  lags, gaps, accs = [], [], []
  for rec in recs:
    t, v, a, cl = rec['t'], rec['v_ego'], rec['a_ego'], rec['cluster']
    ok = (rec['enabled'] > 0) & (rec['gas'] == 0) & (rec['brake'] == 0) & ~((rec['lead'] > 0) & (rec['lead_d'] < 80.)) & (v > 20 * KPH)
    # lag: the first frame the set speed sits >= 5 km/h under the car's speed after being at or over it
    under = (v - cl) / KPH >= 5.
    for i in np.where(under[1:] & ~under[:-1] & ok[1:])[0] + 1:
      later = np.where((t > t[i]) & (t < t[i] + 5.) & (a < -0.2))[0]
      if len(later):
        lags.append(t[later[0]] - t[i])
    gaps.append(((v - cl) / KPH)[ok])
    accs.append(a[ok])
  lag = float(np.median(lags)) if lags else None
  gap = np.concatenate(gaps) if gaps else np.array([])
  acc = np.concatenate(accs) if accs else np.array([])
  res = {'samples': int(len(gap)), 'lag_s': lag, 'lag_samples': len(lags)}
  if len(gap) > 100:
    bins = np.arange(-20, 41, 2)
    med = []
    for lo, hi in zip(bins[:-1], bins[1:], strict=True):
      m = (gap >= lo) & (gap < hi)
      if m.sum() >= 20:
        med.append(((lo + hi) / 2, float(np.median(acc[m])), int(m.sum())))
    res['binned_gap_kph_vs_accel'] = med
    dec = [(g, -a) for g, a, _ in med if g > 0 and a < -0.05]
    if len(dec) >= 3:
      g, d = np.array(dec).T
      slope, base = np.polyfit(d, g, 1)  # gap = base + slope * decel
      res['ACC_GAP_BASE_KPH'] = round(float(base), 1)
      res['ACC_GAP_KPH_PER_MS2'] = round(float(slope), 1)
    braking = -acc[gap > 3.]
    if len(braking) > 50:
      res['ACC_DECEL_CAP'] = round(float(np.percentile(braking, 95)), 2)
    up = [(-g, a) for g, a, _ in med if g < 0 and a > 0]
    if len(up) >= 3:
      g, a = np.array(up).T
      res['k_acc'] = round(float(np.polyfit(g, a, 1)[0]), 3)
      res['a_acc_max'] = round(float(np.percentile(acc[gap < -3.], 95)), 2)
  return res


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+')
  args = ap.parse_args()
  print(json.dumps(fit([load(f) for f in rlogs(args.paths)]), indent=1))


if __name__ == '__main__':
  main()
