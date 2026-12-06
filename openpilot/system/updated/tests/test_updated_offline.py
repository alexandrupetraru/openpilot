"""
The updater without a connection (2026-12-06): every 5 min retry failed on `git ls-remote`, which dropped the staging
overlay, so the next loop deleted and rebuilt the 7 GB staging area while the car sat parked; once, 1 s into a 6 s
ignition-off, and the deletion ran on into the drive's start (the panda's car safety came 16 s late). An unreachable
update server now keeps the overlay, and the updater only starts once the car has been off for UPDATED_OFFROAD_S.
"""
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from openpilot.system.updated import updated


class StopLoop(Exception):
  pass


def offline(cmd, cwd=None):
  out = "fatal: unable to access 'https://github.com/x/openpilot.git/': Could not resolve host: github.com\n"
  raise subprocess.CalledProcessError(128, cmd, output=out)


class TestCheckOffline(unittest.TestCase):
  def test_an_unreachable_server_is_reported_before_anything_else_runs(self):
    calls = []

    def run(cmd, cwd=None):
      calls.append(cmd)
      return offline(cmd, cwd)
    with mock.patch.object(updated, "run", run), mock.patch.object(updated, "setup_git_options") as git_opts:
      u = updated.Updater()
      with self.assertRaises(updated.UpdateServerUnreachable) as ctx:
        u.check_for_update()
    assert calls == [["git", "ls-remote", "origin", "HEAD"]]
    git_opts.assert_not_called()
    assert not u.has_internet
    assert "Could not resolve host" in str(ctx.exception)


class TestMainLoop(unittest.TestCase):
  """One check of updated.main(): whether the overlay is kept for the next loop."""

  def run_one_check(self, check_error) -> bool:
    with tempfile.TemporaryDirectory() as d:
      init = Path(d) / ".overlay_init"
      init.touch()
      sleeps = []

      def sleep(self_, t):
        sleeps.append(t)
        if len(sleeps) >= 2:  # the first run's wait, then the one after the check
          raise StopLoop

      with mock.patch.object(updated, "OVERLAY_INIT", init), \
           mock.patch.object(updated, "LOCK_FILE", os.path.join(d, "lock")), \
           mock.patch.object(updated, "STAGING_ROOT", d), \
           mock.patch.object(updated, "init_overlay"), \
           mock.patch.object(updated, "set_consistent_flag"), \
           mock.patch.object(updated, "system_time_valid", return_value=True), \
           mock.patch.object(updated.WaitTimeHelper, "sleep", sleep), \
           mock.patch.object(updated.Updater, "set_params"), \
           mock.patch.object(updated.Updater, "check_for_update", side_effect=check_error), \
           mock.patch.object(updated.Updater, "fetch_update") as fetch:
        with self.assertRaises(StopLoop):
          updated.main()
        fetch.assert_not_called()
        assert sleeps[-1] == 5 * 60  # a failed check is retried in 5 min either way
        return init.exists()

  def test_an_unreachable_server_keeps_the_overlay(self):
    assert self.run_one_check(updated.UpdateServerUnreachable("update server unreachable: no route"))

  def test_a_failed_git_command_still_rebuilds_it(self):
    assert not self.run_one_check(subprocess.CalledProcessError(1, ["git", "ls-remote", "--heads"], output="bad"))


class TestStartsAfterAMinuteOff(unittest.TestCase):
  def make(self):
    import importlib.util
    try:
      from openpilot.system.manager.process_config import OffroadFor, UPDATED_OFFROAD_S
    except ImportError:  # a harness without the full params library: run the class from its source
      src = open(importlib.util.find_spec("openpilot.system.manager.process_config").origin).read()
      cls = src[src.index("class OffroadFor:"):src.index("UPDATED_OFFROAD_S =")]
      ns = {"time": __import__("time"), "Params": object, "car": mock.MagicMock()}
      exec(cls, ns)
      OffroadFor = ns["OffroadFor"]
      UPDATED_OFFROAD_S = float(src.split("UPDATED_OFFROAD_S =")[1].split("#")[0])
    clock = mock.MagicMock(return_value=0.)
    return OffroadFor(UPDATED_OFFROAD_S, clock=clock), clock, UPDATED_OFFROAD_S

  def test_a_quick_ignition_cycle_never_starts_it(self):
    pred, clock, wait = self.make()
    assert not pred(True, None, None)
    for t in (0., 1., 6.):  # off for 6 s, as on 2026-12-06
      clock.return_value = t
      assert not pred(False, None, None)
    clock.return_value = 6.5
    assert not pred(True, None, None)
    clock.return_value = 6.5 + wait - 1.
    assert not pred(False, None, None)  # the wait counts from this stop, not the last one

  def test_it_starts_after_the_wait_and_stops_when_driving(self):
    pred, clock, wait = self.make()
    assert 30. <= wait <= 120.
    assert not pred(False, None, None)
    clock.return_value = wait
    assert pred(False, None, None)
    assert not pred(True, None, None)

  def test_the_updater_uses_it(self):
    import importlib.util
    src = open(importlib.util.find_spec("openpilot.system.manager.process_config").origin).read()
    line = next(ln for ln in src.splitlines() if '"openpilot.system.updated.updated"' in ln)
    assert "OffroadFor(UPDATED_OFFROAD_S)" in line, line


if __name__ == "__main__":
  unittest.main()
