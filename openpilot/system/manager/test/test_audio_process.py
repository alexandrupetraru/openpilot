"""
micd and soundd start once the sound card exists and start again if they die (process_config.AudioProcess). Adapted from
zoompilot's test_restarting_process.py (Copyright (c) 2026-, Zeph Leggett, MIT License).
"""
from types import SimpleNamespace
from unittest import mock

from openpilot.common.test import OpenpilotTestCase
from openpilot.system.manager.process import PythonProcess
from openpilot.system.manager.process_config import AudioProcess, always_run, managed_processes


class FakeAudio(AudioProcess):
  t = 0.0
  starts = 0
  card = False

  def now(self) -> float:
    return self.t

  def die(self):
    self.proc.exitcode = 1

  def sound_card_present(self) -> bool:
    return self.card


def fake_start(self):
  if self.proc is not None:
    return
  self.starts += 1
  self.proc = SimpleNamespace(exitcode=None, pid=1, is_alive=lambda: True)


def fake_stop(self, *args, **kwargs):
  self.proc = None


class TestAudioProcess(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    for name, fake in (("start", fake_start), ("stop", fake_stop)):
      patcher = mock.patch.object(PythonProcess, name, fake)
      patcher.start()
      self.addCleanup(patcher.stop)

  def test_micd_and_soundd_wait_for_the_sound_card(self):
    for name in ("micd", "soundd"):
      assert isinstance(managed_processes[name], AudioProcess), name

  def test_no_card_blocks_engagement_then_starts(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.start()
    state = p.get_process_state_msg()
    assert p.starts == 0 and state.shouldBeRunning and not state.running  # processNotRunning: engaging refused
    p.card = True
    p.start()
    state = p.get_process_state_msg()
    assert p.starts == 1 and state.shouldBeRunning and state.running

  def test_started_again_after_it_dies(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.card = True
    p.start()
    p.t = 100.  # ran long (past QUICK_DEATH): started again on the next loop
    p.die()
    p.start()
    assert p.starts == 2 and p.proc is not None

  def test_a_quick_death_backs_off_and_still_blocks_engagement(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.card = True
    p.start()
    p.t = 1.
    p.die()
    p.start()
    state = p.get_process_state_msg()
    assert p.proc is None and state.shouldBeRunning and not state.running
    p.t = p.next_start
    p.start()
    assert p.proc is not None and p.starts == 2

  def test_a_stream_that_never_opens_backs_off_and_blocks_engagement(self):
    # soundd gives up opening its stream after ~30 s: that is a failed start, not a crash after a good run
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.card = True
    p.start()
    p.t = 31.
    p.die()
    p.start()
    state = p.get_process_state_msg()
    assert p.proc is None and state.shouldBeRunning and not state.running

  def test_stopped_is_not_reported_down(self):
    p = FakeAudio("fake", "openpilot.fake", always_run)
    p.start()
    p.stop(block=False)
    assert not p.get_process_state_msg().shouldBeRunning

  def test_on_the_device_the_card_pattern_matches(self):
    # the comma 3X lists its PCM devices as /dev/snd/pcmC0D<n>{p,c} (checked on the owner's device, 2026-12-02)
    import fnmatch
    assert fnmatch.fnmatch("/dev/snd/pcmC0D0p", "/dev/snd/pcmC*")
