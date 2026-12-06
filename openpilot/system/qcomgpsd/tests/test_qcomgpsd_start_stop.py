"""
qcomgpsd around a quick off-on (2026-12-06): a stop whose GPS switch-off hung held manager's other starts back for its
5 s kill wait, and the start right after found the modem's diag port gone, crashed, and stayed down for the drive
("Process Not Running", engaging refused until a reboot). The port is now waited for, a stop is bounded, manager starts
the process again if it dies, and selfdrived does not refuse engaging for the GPS.
"""
import signal
import unittest
from unittest import mock

from openpilot.common.serial import SerialException
from openpilot.system.qcomgpsd import qcomgpsd


class Clock:
  def __init__(self):
    self.t = 0.

  def monotonic(self) -> float:
    return self.t

  def sleep(self, s: float) -> None:
    self.t += s


class TestOpenDiag(unittest.TestCase):
  def setUp(self):
    self.clock = Clock()
    for name in ("monotonic", "sleep"):
      p = mock.patch.object(qcomgpsd.time, name, getattr(self.clock, name))
      p.start()
      self.addCleanup(p.stop)

  def test_a_port_that_comes_back_is_waited_for(self):
    diag = object()
    missing = SerialException(2, "could not open port /dev/ttyUSB0: [Errno 2] No such file or directory")
    with mock.patch.object(qcomgpsd, "ModemDiag", side_effect=[missing, missing, missing, diag]) as m:
      assert qcomgpsd.open_diag() is diag
    assert m.call_count == 4
    assert self.clock.t < 5.

  def test_a_port_that_never_comes_gives_up_after_the_wait(self):
    missing = SerialException(2, "could not open port /dev/ttyUSB0")
    with mock.patch.object(qcomgpsd, "ModemDiag", side_effect=missing), self.assertRaises(SerialException):
      qcomgpsd.open_diag()
    assert qcomgpsd.DIAG_PORT_WAIT_S <= self.clock.t < qcomgpsd.DIAG_PORT_WAIT_S + 1.

  def test_other_errors_are_not_retried(self):
    with mock.patch.object(qcomgpsd, "ModemDiag", side_effect=ValueError("bad")) as m, self.assertRaises(ValueError):
      qcomgpsd.open_diag()
    assert m.call_count == 1


class TestTeardownDeadline(unittest.TestCase):
  def test_a_stop_is_bounded_and_not_interrupted_again(self):
    handlers = {}
    with mock.patch.object(qcomgpsd.signal, "signal", side_effect=lambda s, h: handlers.__setitem__(s, h)), \
         mock.patch.object(qcomgpsd.signal, "setitimer") as timer:
      qcomgpsd.arm_teardown_deadline()
    timer.assert_called_once_with(signal.ITIMER_REAL, qcomgpsd.TEARDOWN_MAX_S)
    assert qcomgpsd.TEARDOWN_MAX_S < 5.  # manager's wait before SIGKILL, during which it starts nothing else
    assert handlers[signal.SIGINT] is signal.SIG_IGN and handlers[signal.SIGTERM] is signal.SIG_IGN
    with mock.patch.object(qcomgpsd.os, "_exit") as exit_:
      handlers[signal.SIGALRM](signal.SIGALRM, None)
    exit_.assert_called_once_with(0)

  def test_the_stop_handler_arms_it_first(self):
    src = open(qcomgpsd.__file__).read()
    handler = src[src.index("def cleanup(sig, frame):"):src.index("signal.signal(signal.SIGINT, cleanup)")]
    assert handler.index("arm_teardown_deadline()") < handler.index("teardown_quectel(diag)")
    assert "diag = open_diag()" in src


class TestRestartedAndNotBlocking(unittest.TestCase):
  def test_manager_starts_it_again(self):
    from openpilot.system.manager.process import RestartingPythonProcess
    try:
      from openpilot.system.manager.process_config import managed_processes
    except ImportError:  # a harness without the full params library: the declaration itself
      import importlib.util
      src = open(importlib.util.find_spec("openpilot.system.manager.process_config").origin).read()
      line = next(ln for ln in src.splitlines() if '"openpilot.system.qcomgpsd.qcomgpsd"' in ln)
      assert line.strip().startswith("RestartingPythonProcess(\"qcomgpsd\""), line
      return
    assert isinstance(managed_processes["qcomgpsd"], RestartingPythonProcess)

  def test_selfdrived_does_not_refuse_engaging_for_it(self):
    import importlib.util
    src = open(importlib.util.find_spec("openpilot.selfdrive.selfdrived.selfdrived").origin).read()
    line = next(ln for ln in src.splitlines() if "self.ignored_processes =" in ln)
    assert "'qcomgpsd'" in line


if __name__ == "__main__":
  unittest.main()
