"""
The updater without a connection (2026-12-06): every 5 min retry failed on `git ls-remote`, which dropped the staging
overlay, so the next loop deleted and rebuilt the 7 GB staging area while the car sat parked; once, 1 s into a 6 s
ignition-off, and the deletion ran on into the drive's start (the panda's car safety came 16 s late). An update server
git cannot reach now keeps the overlay (any other failure still rebuilds it), and the updater does nothing for
OFFROAD_SETTLE_S after it starts unless the UI asks for a check or a download.
"""
import os
import subprocess
import tempfile
import threading
import time
import unittest
from pathlib import Path
from unittest import mock

from openpilot.system.updated import updated


class StopLoop(Exception):
  pass


OFFLINE = "fatal: unable to access 'https://github.com/x/openpilot.git/': Could not resolve host: github.com\n"
BROKEN = "fatal: 'origin' does not appear to be a git repository\nfatal: Could not read from remote repository.\n"


def failing(output):
  calls = []

  def run(cmd, cwd=None):
    calls.append(cmd)
    raise subprocess.CalledProcessError(128, cmd, output=output)
  return run, calls


class TestCheckOffline(unittest.TestCase):
  def test_an_unreachable_server_is_reported_before_anything_else_runs(self):
    run, calls = failing(OFFLINE)
    with mock.patch.object(updated, "run", run), mock.patch.object(updated, "setup_git_options") as git_opts:
      u = updated.Updater()
      with self.assertRaises(updated.UpdateServerUnreachable) as ctx:
        u.check_for_update()
    assert calls == [["git", "ls-remote", "origin", "HEAD"]]
    git_opts.assert_not_called()
    assert not u.has_internet
    assert "Could not resolve host" in str(ctx.exception)

  def test_any_other_failure_is_left_to_the_rebuild_as_before(self):
    # review finding: a broken overlay git must still fail as a command, which drops the overlay for a rebuild
    run, calls = failing(BROKEN)
    with mock.patch.object(updated, "run", run), mock.patch.object(updated, "setup_git_options"):
      with self.assertRaises(subprocess.CalledProcessError) as ctx:
        updated.Updater().check_for_update()
    assert not isinstance(ctx.exception, updated.UpdateServerUnreachable)
    assert calls == [["git", "ls-remote", "origin", "HEAD"], ["git", "ls-remote", "--heads"]]


class TestMainLoop(unittest.TestCase):
  """updated.main() up to one check: what runs before the first wait, and whether the overlay is kept."""

  def run_main(self, check_error=None, stop_after_sleeps=3):
    with tempfile.TemporaryDirectory() as d:
      init = Path(d) / ".overlay_init"
      init.touch()
      order = []

      def sleep(self_, t):
        order.append(('sleep', t))
        if sum(1 for o in order if o[0] == 'sleep') >= stop_after_sleeps:
          raise StopLoop

      with mock.patch.object(updated, "OVERLAY_INIT", init), \
           mock.patch.object(updated, "LOCK_FILE", os.path.join(d, "lock")), \
           mock.patch.object(updated, "STAGING_ROOT", d), \
           mock.patch.object(updated, "init_overlay", side_effect=lambda: order.append(('init_overlay',))), \
           mock.patch.object(updated, "set_consistent_flag"), \
           mock.patch.object(updated, "system_time_valid", return_value=True), \
           mock.patch.object(updated.WaitTimeHelper, "sleep", sleep), \
           mock.patch.object(updated.Updater, "set_params"), \
           mock.patch.object(updated.Updater, "check_for_update", side_effect=check_error), \
           mock.patch.object(updated.Updater, "fetch_update") as fetch:
        with self.assertRaises(StopLoop):
          updated.main()
        return order, init.exists(), fetch

  def test_an_unreachable_server_keeps_the_overlay(self):
    order, kept, fetch = self.run_main(updated.UpdateServerUnreachable("update server unreachable: no route"))
    assert kept and order[-1] == ('sleep', 5 * 60)  # a failed check is retried in 5 min
    fetch.assert_not_called()

  def test_a_failed_git_command_still_rebuilds_it(self):
    order, kept, _ = self.run_main(subprocess.CalledProcessError(1, ["git", "ls-remote", "--heads"], output="bad"))
    assert not kept and order[-1] == ('sleep', 5 * 60)

  def test_a_quick_ignition_cycle_never_reaches_the_overlay(self):
    # the process is stopped (onroad again) during its first wait: nothing heavy has run
    order, kept, _ = self.run_main(stop_after_sleeps=1)
    assert order == [('sleep', updated.OFFROAD_SETTLE_S)] and kept
    assert 30. <= updated.OFFROAD_SETTLE_S <= 120.

  def test_a_request_from_the_ui_ends_the_wait_at_once(self):
    # review finding: a check or download asked for in the first minute offroad must not be lost
    w = updated.WaitTimeHelper()
    threading.Timer(0.2, w.check_now, args=(None, None)).start()
    t0 = time.monotonic()
    w.sleep(updated.OFFROAD_SETTLE_S)
    assert time.monotonic() - t0 < 5. and w.user_request == updated.UserRequest.CHECK

  def test_manager_starts_it_as_soon_as_the_car_is_off(self):
    import importlib.util
    src = open(importlib.util.find_spec("openpilot.system.manager.process_config").origin).read()
    line = next(ln for ln in src.splitlines() if '"openpilot.system.updated.updated"' in ln)
    assert "only_offroad" in line, line


if __name__ == "__main__":
  unittest.main()
