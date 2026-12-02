"""
A red alert, or the steering rack refusing openpilot, leaves a record. The drive's segment (and, by the deleter's rule,
the two before it) is kept from the deleter, and the text log gets what openpilot, the panda and the car reported at
that moment.

Why: the comma deletes old drives when storage runs low. The 2026-11-30 night's "LKAS Fault" and "Controls Mismatch"
were already deleted the next morning, and the text log said nothing about them.

The rack is judged on what the car reports (carState steerFaultTemporary / steerFaultPermanent), not on the alert: on
the MQB Evo Gen 2 a rack fault is a temporary one (opendbc carstate), and with the driver's hands on the wheel the
alert for it is a quiet one or none at all (car_events), which no red-alert rule would catch. Engaged now or within
RACK_ENGAGED_S, so a fault that ends the engagement still counts and the rack's start-up states never do.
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
# segments kept per boot: the deleter protects only its 5 newest kept segments (bookmarks too), so a fault that keeps
# coming back must not push out the first ones. Every report is still logged
MAX_PRESERVED = 3
RACK_FAULT = 'steerFault'  # the name a rack fault is reported under when no steering alert names it
RACK_ENGAGED_S = 5.  # s after openpilot stopped steering that a rack fault is still openpilot's
STEER_EVENTS = ('steerUnavailable', 'steerTempUnavailable')  # the steering alerts that are reported by name
# A steering fault (these alerts, or RACK_FAULT) is reported when it starts, not again while it lasts: a rack that stays
# faulted for minutes would keep a segment a minute and, past the deleter's PRESERVE_COUNT (5), push the one where it
# started out of the kept ones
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
  """The segment loggerd is writing: the newest route's highest segment. Not the newest directory by time: at every
  rotation loggerd unlinks the old segment's lock files after creating the new one's, so for nearly the whole of segment
  N the most recently modified directory is N-1."""
  newest, newest_key = None, None
  try:
    with os.scandir(log_root) as it:
      for d in it:
        if not d.is_dir() or '--' not in d.name:
          continue
        route, _, seg = d.name.rpartition('--')
        if not seg.isdigit() or '--' not in route:
          continue
        key = (route.split('--', 1)[0].rjust(10, '0'), int(seg))  # the route counter (hex), then the segment
        if newest_key is None or key > newest_key:
          newest, newest_key = d.path, key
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
    self.engaged_at = -1e12
    self.preserved_count = 0
    self.rack_fault_prev = False
    self.steer_prev: set[str] = set()

  def update(self, events, events_sp, sm, CS, engaged: bool, mismatch_counter: int = 0,
             lateral_mismatch_counter: int = 0) -> list[str]:
    """Reports the faults present now that were not reported in the last REPORT_EVERY_S; returns them."""
    names = _names(events, engaged) + _names(events_sp, engaged)
    now = self.clock()
    if engaged:
      self.engaged_at = now
    try:
      rack_fault = bool(CS.steerFaultTemporary or CS.steerFaultPermanent)
    except AttributeError:
      rack_fault = False
    rack_onset = rack_fault and not self.rack_fault_prev
    self.rack_fault_prev = rack_fault
    if rack_onset and now - self.engaged_at <= RACK_ENGAGED_S and not any(n in STEER_EVENTS for n in names):
      names.append(RACK_FAULT)
    steer_now = {n for n in names if n in STEER_EVENTS}
    names = [n for n in names if n not in self.steer_prev]
    self.steer_prev = steer_now
    if not names:
      return []
    new = [n for n in names if now - self.last.get(n, -1e12) >= REPORT_EVERY_S]
    if not new:
      return []
    for n in new:
      self.last[n] = now

    segment = current_segment(self.log_root)
    preserved = False
    if segment is not None and self.preserved_count < MAX_PRESERVED:
      preserved = _preserve(segment)
      self.preserved_count += int(preserved)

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
