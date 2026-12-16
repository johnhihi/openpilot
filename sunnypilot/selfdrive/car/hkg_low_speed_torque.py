"""
Opt-in switch for the HKG CAN-FD low-speed steering torque profile.

This prebuilt release branch cannot register a new Params key (the key table is
compiled into params_pyx.so), so the setting is kept in a small flag file next
to the params store instead. Missing file means disabled (stock 270 / 2-3 limits).
The value is read once at car initialization (card.py -> initialize_params), so a
change applies on the next drive.
"""
import os

from openpilot.system.hardware import PC
from openpilot.system.hardware.hw import Paths

PARAM_NAME = "HkgLowSpeedTorque"


def flag_path() -> str:
  base = Paths.comma_home() if PC else "/data"
  return os.path.join(base, "sp_hkg_low_speed_torque")


def is_enabled() -> bool:
  try:
    with open(flag_path()) as f:
      return f.read().strip() == "1"
  except OSError:
    return False


def set_enabled(enabled: bool) -> None:
  path = flag_path()
  if not enabled:
    try:
      os.remove(path)
    except FileNotFoundError:
      pass
    return
  os.makedirs(os.path.dirname(path), exist_ok=True)
  tmp = path + ".tmp"
  with open(tmp, "w") as f:
    f.write("1")
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)
