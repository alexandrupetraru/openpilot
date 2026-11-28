#!/usr/bin/env python3
"""
SCC-L replayed open loop on logged drives, against what the car and the driver did and against the logged SCC-Vision
/ SCC-Map targets.

  PYTHONPATH=/data/openpilot python tools/scc_long/replay.py /data/media/0/realdata/<route>--* [--json out.json]

Per drive and in total: SCC-L slowdown events per hour by reason, and how many look like
  - phantoms: it lowered >= MIN_DROP under the car's speed, yet the car then drove the next stretch straight (measured
    lateral acceleration under PHANTOM_LAT) and the driver neither braked nor slowed, or the driver pressed the
    accelerator during it;
  - missed: the car took a bend over MISS_LAT measured lateral acceleration (or the driver braked into one) with no SCC-L
    slowdown in the MISS_LOOKBACK seconds before.
Open loop: the logged plans were made at the logged speeds, which SCC-L would have changed; its first seconds of each
event are what this measures well. The closed-loop tests use the fitted plant for the rest.
"""
import argparse
import json
import os
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from logs import inputs, load, rlogs
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import (
  KPH, MIN_DROP_KPH, SmartCruiseControlLong, LongReason)

PHANTOM_LAT = 1.0   # m/s^2
PHANTOM_AHEAD_S = 8.
MISS_LAT = 2.3      # m/s^2
MISS_LOOKBACK_S = 6.
REASONS = {LongReason.model: 'model', LongReason.curve: 'curve', LongReason.stop: 'stop'}


def replay(rec, coarse=False):
  c = SmartCruiseControlLong()
  n = len(rec['t'])
  out = np.full(n, np.nan)
  reason = np.zeros(n, dtype=int)
  for i in range(n):
    c.update(inputs(rec, i, coarse))
    if c.active:
      out[i] = c.output_v_target
      reason[i] = int(c.reason)
  return out, reason


def events(rec, out, reason):
  lat = np.abs(rec['yaw_rate'] * rec['v_ego'])
  t = rec['t']
  active = ~np.isnan(out)
  evs = []
  i = 0
  while i < len(t):
    if not active[i]:
      i += 1
      continue
    j = i
    while j + 1 < len(t) and active[j + 1]:
      j += 1
    ahead = (t >= t[i]) & (t <= t[j] + PHANTOM_AHEAD_S)
    drop = (rec['v_ego'][i] - np.nanmin(out[i:j + 1])) / KPH
    straight = np.nanmax(lat[ahead]) < PHANTOM_LAT if ahead.any() else False
    gas = bool(rec['gas'][i:j + 1].any())
    braked = bool(rec['brake'][ahead].any())
    slowed = (rec['v_ego'][i] - np.min(rec['v_ego'][ahead])) / KPH >= MIN_DROP_KPH
    logged = np.minimum(rec['scc_v'][i:j + 1], rec['scc_m'][i:j + 1])
    evs.append({
      't': round(float(t[i]), 1), 'duration': round(float(t[j] - t[i]), 1),
      'reason': REASONS.get(int(np.bincount(reason[i:j + 1]).argmax()), 'none'),
      'v_kph': round(float(rec['v_ego'][i] / KPH), 1), 'target_kph': round(float(np.nanmin(out[i:j + 1]) / KPH), 1),
      'drop_kph': round(float(drop), 1), 'logged_scc_kph': round(float(np.min(logged) / KPH), 1) if np.min(logged) < 200 else None,
      'phantom': bool((straight and not braked and not slowed) or gas), 'gas': gas,
      'max_lat_ahead': round(float(np.nanmax(lat[ahead])), 2) if ahead.any() else None,
    })
    i = j + 1
  misses = []
  for k in np.where(lat > MISS_LAT)[0]:
    if rec['enabled'][k] and not active[(t >= t[k] - MISS_LOOKBACK_S) & (t <= t[k])].any():
      if not misses or t[k] - misses[-1]['t'] > 10.:
        misses.append({'t': round(float(t[k]), 1), 'lat': round(float(lat[k]), 2), 'v_kph': round(float(rec['v_ego'][k] / KPH), 1)})
  return evs, misses


GAP_S = 30.  # a missing segment counts as this much time (SCC-L's state carries over it like a short stop)


def drives_of(files):
  """Each route's segments joined into one record, in order, with a continuous time: replaying segment by segment
  would restart SCC-L every minute (no trust for its first frames, events cut at the boundary)."""
  routes = {}
  for f in files:
    seg = os.path.basename(os.path.dirname(f))
    route, _, n = seg.rpartition('--')
    routes.setdefault(route or seg, []).append((int(n) if n.isdigit() else 0, f))
  for route, segs in routes.items():
    parts, off, prev = [], 0., None
    for n, f in sorted(segs):
      rec = load(f)
      if len(rec['t']) < 2:
        continue
      if prev is not None and n != prev + 1:
        off += GAP_S
      rec = dict(rec)
      rec['t'] = rec['t'] - rec['t'][0] + off
      off = rec['t'][-1] + 0.05
      parts.append(rec)
      prev = n
    if parts:
      yield route, {k: np.concatenate([p[k] for p in parts]) for k in parts[0]}


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+')
  ap.add_argument('--coarse', action='store_true', help='as with Fast Steps on')
  ap.add_argument('--json')
  args = ap.parse_args()
  total = {'hours': 0., 'events': 0, 'phantoms': 0, 'misses': 0, 'by_reason': {}}
  drives = []
  for f, rec in drives_of(rlogs(args.paths)):
    out, reason = replay(rec, args.coarse)
    evs, misses = events(rec, out, reason)
    hours = float(np.sum(rec['enabled']) * 0.05 / 3600.)
    drives.append({'route': f, 'engaged_h': round(hours, 3), 'events': evs, 'misses': misses})
    total['hours'] += hours
    total['events'] += len(evs)
    total['phantoms'] += sum(e['phantom'] for e in evs)
    total['misses'] += len(misses)
    for e in evs:
      total['by_reason'][e['reason']] = total['by_reason'].get(e['reason'], 0) + 1
    print(f"{f}: {len(evs)} events ({sum(e['phantom'] for e in evs)} phantom), {len(misses)} missed", file=sys.stderr)
  h = max(total['hours'], 1e-6)
  total['per_hour'] = {'events': round(total['events'] / h, 1), 'phantoms': round(total['phantoms'] / h, 2),
                       'misses': round(total['misses'] / h, 2)}
  print(json.dumps(total, indent=1))
  if args.json:
    with open(args.json, 'w') as fh:
      json.dump({'total': total, 'drives': drives}, fh, indent=1)


if __name__ == '__main__':
  main()
