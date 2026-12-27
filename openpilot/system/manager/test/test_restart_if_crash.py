import ast
import os
import tempfile
import time

import pytest

from openpilot.system.manager.process import PythonProcess, ensure_running

PROCESS_CONFIG = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "process_config.py")


def test_qcomgpsd_restarts_if_crash():
  # a qcomgpsd crash must not leave it dead for the rest of the drive (processNotRunning blocks engagement)
  tree = ast.parse(open(PROCESS_CONFIG).read())
  for node in ast.walk(tree):
    if isinstance(node, ast.Call) and node.args and isinstance(node.args[0], ast.Constant) and node.args[0].value == "qcomgpsd":
      kw = {k.arg: k.value for k in node.keywords}
      assert isinstance(kw.get("restart_if_crash"), ast.Constant) and kw["restart_if_crash"].value is True
      return
  raise AssertionError("qcomgpsd not found in process_config.py")


@pytest.fixture
def crashing_module(monkeypatch):
  d = tempfile.mkdtemp()
  counter = os.path.join(d, "starts")
  with open(os.path.join(d, "crashy_daemon.py"), "w") as f:
    f.write(f"""
def main():
  with open({counter!r}, "a") as f:
    f.write("x")
  raise RuntimeError("simulated crash")
""")
  monkeypatch.syspath_prepend(d)
  monkeypatch.setenv("PYTHONPATH", d + os.pathsep + os.environ.get("PYTHONPATH", ""))
  return counter


def _starts(counter):
  return len(open(counter).read()) if os.path.exists(counter) else 0


def _wait_dead(p, timeout=10.0):
  t = time.monotonic()
  while p.proc.is_alive() and time.monotonic() - t < timeout:
    time.sleep(0.05)
  assert not p.proc.is_alive()


@pytest.mark.parametrize("restart", [True, False])
def test_crashed_process_is_restarted_before_state_is_published(crashing_module, restart):
  p = PythonProcess("crashy", "crashy_daemon", lambda started, params, CP: started, restart_if_crash=restart)
  try:
    ensure_running([p], True, None, None)
    _wait_dead(p)
    assert _starts(crashing_module) == 1

    # one manager loop: ensure_running() then managerState is built from get_process_state_msg()
    ensure_running([p], True, None, None)
    state = p.get_process_state_msg()
    assert state.shouldBeRunning
    assert state.running == restart, "selfdrived would see processNotRunning" if restart else "unexpected restart"

    _wait_dead(p)
    assert _starts(crashing_module) == (2 if restart else 1)
  finally:
    p.stop(block=True)

