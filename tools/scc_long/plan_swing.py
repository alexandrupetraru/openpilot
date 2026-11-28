#!/usr/bin/env python3
"""
How much the model's planned speed for the same moment moves from one frame to the next, per horizon and per model
(zoompilot's method), on straight, steady stretches with no lead: where it swings, a planned slowdown is noise. Sets
long_controller's T_MAX / T_MAX_BIG (the horizon the model term reads) and MODEL_PLAN_DECEL.

  PYTHONPATH=/data/openpilot python tools/scc_long/plan_swing.py /data/media/0/realdata/<route>--*
"""
import argparse
import json
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from logs import load, rlogs

HORIZONS = (1., 2., 3., 4., 5., 6., 8., 10.)


def swings(recs):
  out = {}
  for rec in recs:
    lat = np.abs(rec['yaw_rate'] * rec['v_ego'])
    steady = (np.abs(rec['a_ego']) < 0.3) & (lat < 0.3) & ~((rec['lead'] > 0) & (rec['lead_d'] < 80.)) & (rec['v_ego'] > 5.)
    for i in range(1, len(rec['t'])):
      if not (steady[i] and steady[i - 1]):
        continue
      dt = rec['t'][i] - rec['t'][i - 1]
      if not 0.03 < dt < 0.08:
        continue
      key = 'big' if rec['big'][i] else 'small'
      t_prev, v_prev = rec['plan_t'][i - 1], rec['plan_v'][i - 1] - rec['plan_v'][i - 1][0]
      t_now, v_now = rec['plan_t'][i], rec['plan_v'][i] - rec['plan_v'][i][0] + (rec['v_ego'][i] - rec['v_ego'][i - 1])
      for h in HORIZONS:
        prev_at = np.interp(h + dt, t_prev, v_prev)  # the same moment, one frame earlier
        out.setdefault(key, {}).setdefault(h, []).append(abs(float(np.interp(h, t_now, v_now) - prev_at)) * 3.6)
  return {m: {f'{h:g}s': {'p50_kph': round(float(np.percentile(v, 50)), 2), 'p90_kph': round(float(np.percentile(v, 90)), 2),
                         'n': len(v)} for h, v in hs.items()} for m, hs in out.items()}


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+')
  args = ap.parse_args()
  print(json.dumps(swings([load(f) for f in rlogs(args.paths)]), indent=1))


if __name__ == '__main__':
  main()
