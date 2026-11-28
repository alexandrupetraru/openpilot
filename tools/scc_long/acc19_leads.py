#!/usr/bin/env python3
"""
Does ACC_19 (already received on bus 0 for the set speed) say when the stock ACC follows a car, and how far? Compares
ACC_Relevantes_Objekt_02 / Lead_Type_Detected / Lead_Distance with openpilot's vision lead (radarState.leadOne). SCC-L
may use them as a cross-check on the lead floor only if they agree here.

  PYTHONPATH=/data/openpilot python tools/scc_long/acc19_leads.py /data/media/0/realdata/<route>--*
"""
import argparse
import json
import sys

import numpy as np

sys.path.insert(0, __file__.rsplit('/', 1)[0])
from logs import read_events, rlogs

SIGNALS = ('ACC_Relevantes_Objekt_02', 'Lead_Type_Detected', 'Lead_Distance', 'ACC_Abstandsindex_02', 'ACC_Status_ACC')


def decoder(dbc_name='vw_mqbevo_2024_generated'):
  from opendbc.can.dbc import DBC
  msg = DBC(dbc_name).name_to_msg['ACC_19']

  def decode(dat: bytes):
    raw = int.from_bytes(dat, 'little')
    out = {}
    for name in SIGNALS:
      sig = msg.sigs.get(name)
      if sig is None:
        continue
      val = (raw >> sig.start_bit) & ((1 << sig.size) - 1)
      if sig.is_signed and val >> (sig.size - 1):
        val -= 1 << sig.size
      out[name] = val * sig.factor + sig.offset
    return out
  return msg.address, decode


def compare(paths):
  address, decode = decoder()
  pairs = []
  for f in paths:
    acc19, lead = None, None
    for evt in read_events(f):
      w = evt.which()
      if w == 'can':
        for c in evt.can:
          if c.address == address and c.src == 0:
            acc19 = decode(bytes(c.dat))
      elif w == 'radarState':
        lead = evt.radarState.leadOne
      elif w == 'modelV2' and acc19 is not None and lead is not None:
        pairs.append((acc19.get('ACC_Relevantes_Objekt_02', np.nan), acc19.get('Lead_Distance', np.nan),
                      float(lead.present), float(lead.dRel)))
  if not pairs:
    return {'frames': 0}
  a = np.array(pairs)
  obj, dist, present, d_vision = a.T
  both = (obj > 0) & (present > 0)
  return {
    'frames': len(a),
    'acc19_object_rate': round(float(np.mean(obj > 0)), 3), 'vision_lead_rate': round(float(np.mean(present > 0)), 3),
    'agree_rate': round(float(np.mean((obj > 0) == (present > 0))), 3),
    'distance_median_abs_diff_m': round(float(np.median(np.abs(dist[both] - d_vision[both]))), 1) if both.any() else None,
  }


def main():
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument('paths', nargs='+')
  args = ap.parse_args()
  print(json.dumps(compare(rlogs(args.paths)), indent=1))


if __name__ == '__main__':
  main()
