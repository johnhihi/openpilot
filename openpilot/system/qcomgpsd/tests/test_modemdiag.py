import errno
import os
import tempfile

import pytest

from openpilot.common.serial import Serial, SerialException
from openpilot.system.qcomgpsd import modemdiag
from openpilot.system.qcomgpsd.modemdiag import ModemDiag


def real_open_error(mode):
  """The exception openpilot.common.serial itself raises when os.open() on the port fails."""
  with tempfile.TemporaryDirectory() as d:
    path = os.path.join(d, "ttyUSB0")
    if mode is not None:
      open(path, "w").close()
      os.chmod(path, mode)
    try:
      Serial(path, baudrate=115200, rtscts=True, dsrdtr=True, timeout=0, exclusive=True)
    except SerialException as e:
      return e
  raise AssertionError("expected SerialException")


class FakeSerial:
  def __init__(self, *args, **kwargs):
    self.args, self.kwargs = args, kwargs
    self.flushed = self.in_reset = self.out_reset = False

  def flush(self):
    self.flushed = True

  def reset_input_buffer(self):
    self.in_reset = True

  def reset_output_buffer(self):
    self.out_reset = True


@pytest.fixture
def fake_serial(monkeypatch):
  state = {"errors": [], "calls": 0, "sleeps": 0}
  now = [0.0]

  def serial_factory(*args, **kwargs):
    state["calls"] += 1
    if state["errors"]:
      raise state["errors"].pop(0)
    return FakeSerial(*args, **kwargs)

  def sleep(dt):
    state["sleeps"] += 1
    now[0] += dt

  monkeypatch.setattr(modemdiag, "Serial", serial_factory)
  monkeypatch.setattr("time.sleep", sleep)
  monkeypatch.setattr("time.monotonic", lambda: now[0])
  return state


@pytest.mark.skipif(os.geteuid() == 0, reason="root ignores file permissions")
def test_serial_reports_errno():
  assert real_open_error(0).errno == errno.EACCES
  assert real_open_error(None).errno == errno.ENOENT


@pytest.mark.skipif(os.geteuid() == 0, reason="root ignores file permissions")
def test_retries_through_udev_permission_window(fake_serial):
  # the race seen on the C3X: node exists, udev hasn't applied root:dialout 0660 yet
  fake_serial["errors"] = [real_open_error(0)] * 3
  diag = ModemDiag()
  assert fake_serial["calls"] == 4
  assert fake_serial["sleeps"] == 3
  s = diag.serial
  assert s.args == ("/dev/ttyUSB0",)
  assert s.kwargs == {"baudrate": 115200, "rtscts": True, "dsrdtr": True, "timeout": 0, "exclusive": True}
  assert s.flushed and s.in_reset and s.out_reset


def test_retries_missing_node(fake_serial):
  fake_serial["errors"] = [SerialException(errno.ENOENT, "missing")] * 2
  ModemDiag()
  assert fake_serial["calls"] == 3


def test_no_retry_on_first_success(fake_serial):
  ModemDiag()
  assert (fake_serial["calls"], fake_serial["sleeps"]) == (1, 0)


@pytest.mark.parametrize("err", [errno.EBUSY, errno.EAGAIN, errno.EIO, None])
def test_other_errors_raise_immediately(fake_serial, err):
  # e.g. the exclusive lock held by another process: not the race, don't mask it
  fake_serial["errors"] = [SerialException(err, "other")]
  with pytest.raises(SerialException):
    ModemDiag()
  assert (fake_serial["calls"], fake_serial["sleeps"]) == (1, 0)


def test_gives_up_after_timeout(fake_serial):
  fake_serial["errors"] = [SerialException(errno.EACCES, "denied")] * 10000
  with pytest.raises(SerialException) as ei:
    ModemDiag()
  assert ei.value.errno == errno.EACCES
  expected = int(ModemDiag.OPEN_RETRY_TIMEOUT / ModemDiag.OPEN_RETRY_DELAY)
  assert expected <= fake_serial["calls"] <= expected + 2
