"""A red alert, or the steering rack refusing openpilot, keeps its drive from the deleter and leaves a report in the text
log (fault_report.py)."""
import os
import tempfile
import unittest
from types import SimpleNamespace
from unittest import mock

from openpilot.cereal import custom
from openpilot.selfdrive.selfdrived.events import Events, EventName
from openpilot.sunnypilot.selfdrive.selfdrived import fault_report
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.fault_report import FaultReport, current_segment

EventNameSP = custom.OnroadEventSP.EventName


def _cs(temporary=False, permanent=False, pressed=False):
  return SimpleNamespace(vEgo=20., standstill=False, cruiseState=SimpleNamespace(enabled=True, available=True),
                         steerFaultTemporary=temporary, steerFaultPermanent=permanent, steeringPressed=pressed,
                         steeringTorque=120. if pressed else 0., steeringAngleDeg=3., canValid=True, gasPressed=False,
                         brakePressed=False)


def _sm():
  ps = SimpleNamespace(safetyModel='volkswagenMqbEvo', safetyParam=10, alternativeExperience=3072, controlsAllowed=False,
                       controlsAllowedLateral=True, safetyRxChecksInvalid=False, safetyRxInvalid=0, safetyTxBlocked=3,
                       faults=['interruptRateCan2'], uptime=600, ignitionCan=True, heartbeatLost=False)
  return {'pandaStates': [ps]}


class TestFaultReport(unittest.TestCase):
  def setUp(self):
    self.tmp = tempfile.TemporaryDirectory()
    self.root = self.tmp.name
    for seg in ('000000a1--abc--3', '000000a2--def--0', '000000a2--def--1', 'boot'):
      os.mkdir(os.path.join(self.root, seg))
    os.utime(os.path.join(self.root, '000000a2--def--1'), (2e9, 2e9))  # the newest: loggerd writes here
    self.now = [1000.]
    self.preserved = []
    self.logged = []
    self.patches = [
      mock.patch.object(fault_report, '_preserve', side_effect=lambda p: self.preserved.append(p) or True),
      mock.patch.object(fault_report.cloudlog, 'event', side_effect=lambda *a, **k: self.logged.append((a, k))),
    ]
    for p in self.patches:
      p.start()
    self.fr = FaultReport(self.root, clock=lambda: self.now[0])

  def tearDown(self):
    for p in self.patches:
      p.stop()
    self.tmp.cleanup()

  def _events(self, *names):
    ev = Events()
    for n in names:
      ev.add(n)
    return ev

  def test_current_segment_is_the_newest_route_segment(self):
    assert current_segment(self.root) == os.path.join(self.root, '000000a2--def--1')
    assert current_segment(os.path.join(self.root, 'missing')) is None

  def test_current_segment_is_not_the_last_touched_one(self):
    # loggerd rotating 1 -> 2: it creates segment 2, then unlinks segment 1's lock files, touching 1 last
    os.mkdir(os.path.join(self.root, '000000a2--def--2'))
    os.utime(os.path.join(self.root, '000000a2--def--2'), (2e9, 2e9))
    os.utime(os.path.join(self.root, '000000a2--def--1'), (2e9 + 5, 2e9 + 5))
    os.mkdir(os.path.join(self.root, '000000a2--def--10'))  # and segment 10 sorts after 2, not before
    assert current_segment(self.root) == os.path.join(self.root, '000000a2--def--10')

  def test_lkas_fault_is_reported_and_kept_even_when_not_engaged(self):
    new = self.fr.update(self._events(EventName.steerUnavailable), EventsSP(), _sm(), _cs(permanent=True), engaged=False)
    assert new == ['steerUnavailable']
    assert self.preserved == [os.path.join(self.root, '000000a2--def--1')]
    (args, kw), = self.logged
    assert args[0] == "selfdrived.fault_report"
    assert kw['car']['steerFaultPermanent'] is True
    assert kw['pandas'][0]['controlsAllowed'] is False and kw['pandas'][0]['uptime'] == 600

  def test_lateral_mismatch_is_reported(self):
    sp = EventsSP()
    sp.add(EventNameSP.controlsMismatchLateral)
    assert self.fr.update(Events(), sp, _sm(), _cs(), engaged=True, lateral_mismatch_counter=200) == ['controlsMismatchLateral']

  def test_take_over_alerts_only_while_engaged(self):
    # a soft disable (seatbelt, gear) while parked and disengaged is not a fault worth keeping a drive for
    assert self.fr.update(self._events(EventName.seatbeltNotLatched), EventsSP(), _sm(), _cs(), engaged=False) == []
    assert self.preserved == []
    assert self.fr.update(self._events(EventName.steerTempUnavailable), EventsSP(), _sm(), _cs(), engaged=True) == \
      ['steerTempUnavailable']

  def test_same_fault_reported_once_a_minute(self):
    ev = self._events(EventName.controlsMismatch)
    assert self.fr.update(ev, EventsSP(), _sm(), _cs(), engaged=True) == ['controlsMismatch']
    for _ in range(100):
      self.now[0] += 0.01
      assert self.fr.update(ev, EventsSP(), _sm(), _cs(), engaged=True) == []
    self.now[0] += 60.
    assert self.fr.update(ev, EventsSP(), _sm(), _cs(), engaged=True) == ['controlsMismatch']
    assert len(self.preserved) == 2

  def test_rack_fault_with_hands_on_the_wheel_is_kept(self):
    # MQB Evo Gen 2 in a roundabout: the rack faults while the driver steers along, so car_events raises no alert at all
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True, pressed=True), engaged=True) == ['steerFault']
    assert self.preserved == [os.path.join(self.root, '000000a2--def--1')]
    (_, kw), = self.logged
    assert kw['car']['steerFaultTemporary'] is True and kw['car']['steeringPressed'] is True

  def test_rack_fault_under_a_quiet_alert_is_kept(self):
    # hands just off the wheel: only the quiet orange alert, which is no take-over alert. Kept as a rack fault; the
    # take-over alert that may follow is reported under its own name
    new = self.fr.update(self._events(EventName.steerTempUnavailableSilent), EventsSP(), _sm(), _cs(temporary=True),
                         engaged=True)
    assert new == ['steerFault']
    self.now[0] += 1.
    sp_alert = self.fr.update(self._events(EventName.steerTempUnavailable), EventsSP(), _sm(), _cs(temporary=True),
                              engaged=True)
    assert sp_alert == ['steerTempUnavailable'] and len(self.preserved) == 2

  def test_rack_fault_that_ends_the_engagement_still_counts(self):
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(), engaged=True) == []
    self.now[0] += 2.  # the fault disengaged openpilot (or paused MADS) a moment ago
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=False) == ['steerFault']

  def test_rack_states_without_openpilot_steering_are_not_faults(self):
    # the rack starting up (temporary until it reports), or long after openpilot last steered
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=False) == []
    self.fr.update(Events(), EventsSP(), _sm(), _cs(), engaged=True)
    self.now[0] += 30.
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=False) == []
    assert self.preserved == []

  def test_a_lasting_rack_fault_is_kept_once_where_it_started(self):
    # a rack latched for 10 min with openpilot (MADS) still counting as engaged: one kept segment, the first, so the
    # deleter's 5 newest kept never push it out
    for _ in range(60000):
      self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=True)
      self.now[0] += 0.01
    assert len(self.preserved) == 1
    # the same with its take-over alert standing the whole time
    self.fr.update(Events(), EventsSP(), _sm(), _cs(), engaged=True)
    for _ in range(60000):
      self.fr.update(self._events(EventName.steerTempUnavailable), EventsSP(), _sm(), _cs(temporary=True), engaged=True)
      self.now[0] += 0.01
    assert len(self.preserved) == 2

  def test_a_new_rack_fault_is_kept_again(self):
    self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=True)
    self.now[0] += 1.
    self.fr.update(Events(), EventsSP(), _sm(), _cs(), engaged=True)  # the rack came back
    self.now[0] += 120.
    assert self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=True) == ['steerFault']
    assert len(self.preserved) == 2

  def test_at_most_a_few_segments_kept_per_boot(self):
    # the deleter protects only its 5 newest kept segments: a fault coming back every minute keeps the first 3, and every
    # report is still logged
    for _ in range(8):
      self.fr.update(Events(), EventsSP(), _sm(), _cs(), engaged=True)
      self.fr.update(Events(), EventsSP(), _sm(), _cs(temporary=True), engaged=True)
      self.now[0] += 61.
    assert len(self.preserved) == fault_report.MAX_PRESERVED == 3
    assert len(self.logged) == 8 and [kw['preserved'] for _, kw in self.logged] == [True] * 3 + [False] * 5

  def test_a_broken_sm_still_reports(self):
    assert self.fr.update(self._events(EventName.steerUnavailable), EventsSP(), {}, None, engaged=False) == ['steerUnavailable']
    (_, kw), = self.logged
    assert kw['pandas'] == [] and kw['car'] == {}


if __name__ == "__main__":
  unittest.main()
