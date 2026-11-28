#!/usr/bin/env python3
"""
SCC-L log extraction: rlogs -> one record per model frame with everything SCC-L reads (LongInputs) and what the car and
driver then did (labels), cached as .npz next to the rlog. Shared by the other tools in this directory.

  PYTHONPATH=/data/openpilot python tools/scc_long/logs.py /data/media/0/realdata/<route>--<seg>/rlog.zst ...

Reads raw rlog files (zstd or plain) directly, so it runs on the comma without route resolution.
"""
import argparse
import os
import sys

import numpy as np

from openpilot.cereal import log as capnp_log

N_PLAN = 33
SERVICES = ('carState', 'carControl', 'radarState', 'longitudinalPlanSP', 'selfdriveStateSP', 'deviceMotion', 'modelV2')
SCALARS = ('t', 'v_ego', 'a_ego', 'cluster', 'ceiling', 'left_blinker', 'right_blinker', 'gas', 'brake', 'enabled',
           'override', 'yaw_rate', 'model_ok', 'big', 'lane_change_state', 'should_stop', 'lead', 'lead_d', 'lead_v',
           'scc_v', 'scc_m', 'sla', 'scc_l', 'scc_l_active', 'button')
PLANS = ('plan_t', 'plan_x', 'plan_v', 'plan_rate')


def read_events(path: str):
  with open(path, 'rb') as f:
    dat = f.read()
  if dat.startswith(b'\x28\xB5\x2F\xFD'):
    import zstandard
    dat = zstandard.ZstdDecompressor().stream_reader(dat).read()
  elif dat.startswith(b'BZh9'):
    import bz2
    dat = bz2.decompress(dat)
  return capnp_log.Event.read_multiple_bytes(dat)


def _plan(xyzt, attr):
  vals = list(getattr(xyzt, attr))
  return (vals + [np.nan] * N_PLAN)[:N_PLAN]


def extract(path: str) -> dict[str, np.ndarray]:
  latest = {}
  rows = {k: [] for k in SCALARS + PLANS}
  t0 = None
  for evt in read_events(path):
    which = evt.which()
    if which not in SERVICES:
      continue
    if which != 'modelV2':
      latest[which] = getattr(evt, which)
      continue
    if 'carState' not in latest:
      continue
    t0 = evt.logMonoTime if t0 is None else t0
    model, CS = evt.modelV2, latest['carState']
    CC = latest.get('carControl')
    lead = latest['radarState'].leadOne if 'radarState' in latest else None
    lp = latest.get('longitudinalPlanSP')
    ss = latest.get('selfdriveStateSP')
    pose = latest.get('deviceMotion')
    scc = lp.smartCruiseControl if lp is not None else None
    long = scc.longControl if scc is not None and hasattr(scc, 'longControl') else None
    row = {
      't': (evt.logMonoTime - t0) * 1e-9, 'v_ego': CS.vEgo, 'a_ego': CS.aEgo, 'cluster': CS.cruiseState.speedCluster,
      'ceiling': CS.vCruise / 3.6 if 0 < CS.vCruise < 255 else 255., 'left_blinker': CS.leftBlinker,
      'right_blinker': CS.rightBlinker, 'gas': CS.gasPressed, 'brake': CS.brakePressed,
      'enabled': CC.enabled if CC is not None else False,
      'override': CC.cruiseControl.override if CC is not None else False,
      'yaw_rate': pose.angularVelocityDevice.z if pose is not None else np.nan,
      'model_ok': evt.valid, 'big': model.big, 'lane_change_state': model.meta.laneChangeState.raw,
      'should_stop': model.action.shouldStop,
      'lead': lead.present if lead is not None else False, 'lead_d': lead.dRel if lead is not None else 0.,
      'lead_v': lead.vLead if lead is not None else 0.,
      'scc_v': scc.vision.vTarget if scc is not None else 255., 'scc_m': scc.map.vTarget if scc is not None else 255.,
      'sla': lp.speedLimit.assist.vTarget if lp is not None else 255.,
      'scc_l': long.vTarget if long is not None and long.available else 255.,
      'scc_l_active': bool(long.active) if long is not None else False,
      'button': ss.intelligentCruiseButtonManagement.sendButton.raw if ss is not None else 0,
      'plan_t': _plan(model.position, 't'), 'plan_x': _plan(model.position, 'x'),
      'plan_v': _plan(model.velocity, 'x'), 'plan_rate': _plan(model.orientationRate, 'z'),
    }
    for k, v in row.items():
      rows[k].append(v)
  return {k: np.asarray(v, dtype=float) for k, v in rows.items()}


def load(path: str, refresh: bool = False) -> dict[str, np.ndarray]:
  """The records for one rlog, from its .npz cache when present."""
  cache = path + '.scc_long.npz'
  if not refresh and os.path.exists(cache) and os.path.getmtime(cache) >= os.path.getmtime(path):
    with np.load(cache) as z:
      return {k: z[k] for k in z.files}
  rec = extract(path)
  try:
    np.savez_compressed(cache, **rec)
  except OSError:
    pass
  return rec


def inputs(rec: dict[str, np.ndarray], i: int, coarse: bool = False):
  """LongInputs for record i (what SCC-L would have read on that frame)."""
  from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.long_controller import LongInputs
  return LongInputs(
    long_enabled=bool(rec['enabled'][i]), long_override=bool(rec['override'][i]), v_ego=float(rec['v_ego'][i]),
    a_ego=float(rec['a_ego'][i]), cluster=float(rec['cluster'][i]), ceiling=float(rec['ceiling'][i]),
    left_blinker=bool(rec['left_blinker'][i]), right_blinker=bool(rec['right_blinker'][i]),
    model_ok=bool(rec['model_ok'][i]), big=bool(rec['big'][i]), t=list(rec['plan_t'][i]), x=list(rec['plan_x'][i]),
    v=list(rec['plan_v'][i]), rate_z=list(rec['plan_rate'][i]), lane_change_state=int(rec['lane_change_state'][i]),
    should_stop=bool(rec['should_stop'][i]), lead=bool(rec['lead'][i]), lead_d=float(rec['lead_d'][i]),
    lead_v=float(rec['lead_v'][i]), coarse_steps=coarse)


def rlogs(paths: list[str]) -> list[str]:
  """rlog files from files or route-segment directories, in segment order."""
  out = []
  for p in paths:
    if os.path.isdir(p):
      for name in ('rlog.zst', 'rlog', 'rlog.bz2'):
        if os.path.exists(os.path.join(p, name)):
          out.append(os.path.join(p, name))
          break
    elif os.path.exists(p):
      out.append(p)
  def key(f):
    seg = os.path.basename(os.path.dirname(f))
    route, _, n = seg.rpartition('--')
    return (route, int(n) if n.isdigit() else 0)
  return sorted(out, key=key)


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+', help='rlog files or segment directories')
  ap.add_argument('--refresh', action='store_true')
  args = ap.parse_args()
  for f in rlogs(args.paths):
    rec = load(f, args.refresh)
    n = len(rec['t'])
    print(f"{f}: {n} model frames, {rec['t'][-1] if n else 0:.0f} s, engaged {np.mean(rec['enabled']) * 100 if n else 0:.0f} %",
          file=sys.stderr)


if __name__ == '__main__':
  main()
