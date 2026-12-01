"""
A red alert leaves a record. The drive's segment (and, by the deleter's rule, the two before it) is kept from the
deleter, and the text log gets what openpilot, the panda and the car reported at that moment.

Why: the comma deletes old drives when storage runs low. The 2026-11-30 night's "LKAS Fault" and "Controls Mismatch"
were already deleted the next morning, and the text log said nothing about them.
"""
import os
import time

from openpilot.common.swaglog import cloudlog
from openpilot.selfdrive.selfdrived.events import ET

# the take-over alerts: reported when they happen while engaged
RED_TYPES = (ET.IMMEDIATE_DISABLE, ET.SOFT_DISABLE)
# system faults that block engaging: reported whenever they appear (the driver is told to restart, or cannot engage)
SYSTEM_FAULTS = ('controlsMismatch', 'controlsMismatchLateral', 'steerUnavailable', 'relayMalfunction', 'canError',
                 'usbError', 'radarFault')
REPORT_EVERY_S = 60.  # the same fault is reported (and its segment kept) at most this often
PRESERVE_ATTR_NAME = 'user.preserve'  # the deleter keeps the newest few preserved segments and the two before each
PRESERVE_ATTR_VALUE = b'1'


def _names(events, engaged: bool) -> list[str]:
  mapping = events.get_events_mapping()
  out = []
  for e in events.names:
    name = events.get_event_name(e)
    alerts = mapping.get(e, {})
    if name in SYSTEM_FAULTS or (engaged and any(t in alerts for t in RED_TYPES)):
      out.append(name)
  return out


def current_segment(log_root: str) -> str | None:
  """The segment loggerd is writing: the most recently modified route-segment directory."""
  newest, newest_mtime = None, -1.
  try:
    with os.scandir(log_root) as it:
      for d in it:
        if not d.is_dir() or '--' not in d.name or not d.name.rsplit('--', 1)[-1].isdigit():
          continue
        mtime = d.stat().st_mtime
        if mtime > newest_mtime:
          newest, newest_mtime = d.path, mtime
  except OSError:
    return None
  return newest


def _preserve(path: str) -> bool:
  from openpilot.system.loggerd.xattr_cache import setxattr
  try:
    setxattr(path, PRESERVE_ATTR_NAME, PRESERVE_ATTR_VALUE)
    return True
  except OSError:
    return False


class FaultReport:
  def __init__(self, log_root: str | None = None, clock=time.monotonic):
    if log_root is None:
      from openpilot.system.hardware.hw import Paths
      log_root = Paths.log_root()
    self.log_root = log_root
    self.clock = clock
    self.last: dict[str, float] = {}

  def update(self, events, events_sp, sm, CS, engaged: bool, mismatch_counter: int = 0,
             lateral_mismatch_counter: int = 0) -> list[str]:
    """Reports the faults present now that were not reported in the last REPORT_EVERY_S; returns them."""
    names = _names(events, engaged) + _names(events_sp, engaged)
    if not names:
      return []
    now = self.clock()
    new = [n for n in names if now - self.last.get(n, -1e12) >= REPORT_EVERY_S]
    if not new:
      return []
    for n in new:
      self.last[n] = now

    segment = current_segment(self.log_root)
    preserved = segment is not None and _preserve(segment)

    pandas = []
    try:
      for ps in sm['pandaStates']:
        pandas.append({
          'safetyModel': str(ps.safetyModel), 'safetyParam': int(ps.safetyParam),
          'alternativeExperience': int(ps.alternativeExperience),
          'controlsAllowed': bool(ps.controlsAllowed), 'controlsAllowedLateral': bool(ps.controlsAllowedLateral),
          'safetyRxChecksInvalid': bool(ps.safetyRxChecksInvalid), 'safetyRxInvalid': int(ps.safetyRxInvalid),
          'safetyTxBlocked': int(ps.safetyTxBlocked), 'faults': [str(f) for f in ps.faults],
          'uptime': int(ps.uptime), 'ignitionCan': bool(ps.ignitionCan), 'heartbeatLost': bool(ps.heartbeatLost),
        })
    except Exception:  # a report never breaks selfdrived
      pass
    car = {}
    try:
      car = {
        'vEgo': float(CS.vEgo), 'standstill': bool(CS.standstill), 'cruiseEnabled': bool(CS.cruiseState.enabled),
        'cruiseAvailable': bool(CS.cruiseState.available), 'steerFaultTemporary': bool(CS.steerFaultTemporary),
        'steerFaultPermanent': bool(CS.steerFaultPermanent), 'steeringPressed': bool(CS.steeringPressed),
        'steeringTorque': float(CS.steeringTorque), 'steeringAngleDeg': float(CS.steeringAngleDeg),
        'canValid': bool(CS.canValid), 'gas': bool(CS.gasPressed), 'brake': bool(CS.brakePressed),
      }
    except Exception:
      pass
    cloudlog.event("selfdrived.fault_report", error=True, new=new, events=names, engaged=engaged,
                   mismatch_counter=int(mismatch_counter), lateral_mismatch_counter=int(lateral_mismatch_counter),
                   segment=segment or "", preserved=preserved, pandas=pandas, car=car)
    return new
