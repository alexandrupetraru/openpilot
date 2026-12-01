"""A red alert keeps its drive from the deleter and leaves a report in the text log (fault_report.py)."""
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


def _cs():
  return SimpleNamespace(vEgo=20., standstill=False, cruiseState=SimpleNamespace(enabled=True, available=True),
                         steerFaultTemporary=False, steerFaultPermanent=True, steeringPressed=False, steeringTorque=0.,
                         steeringAngleDeg=3., canValid=True, gasPressed=False, brakePressed=False)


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

  def test_lkas_fault_is_reported_and_kept_even_when_not_engaged(self):
    new = self.fr.update(self._events(EventName.steerUnavailable), EventsSP(), _sm(), _cs(), engaged=False)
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

  def test_a_broken_sm_still_reports(self):
    assert self.fr.update(self._events(EventName.steerUnavailable), EventsSP(), {}, None, engaged=False) == ['steerUnavailable']
    (_, kw), = self.logged
    assert kw['pandas'] == [] and kw['car'] == {}


if __name__ == "__main__":
  unittest.main()
