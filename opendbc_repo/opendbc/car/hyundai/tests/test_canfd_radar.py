from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import CANFD_RADAR_MSG_COUNT, CANFD_RADAR_START_ADDR, RadarInterface
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP

RADAR_CAR = CAR.KIA_SORENTO_4TH_GEN
CANFD_RADAR_ADDRS = range(CANFD_RADAR_START_ADDR, CANFD_RADAR_START_ADDR + CANFD_RADAR_MSG_COUNT)


def _get_params(fingerprint, candidate=RADAR_CAR):
  CP = CarInterface.get_params(candidate, fingerprint, [], False, False, False)
  CP_SP = CarInterface.get_params_sp(CP, candidate, fingerprint, [], False, False, False)
  return CP, CP_SP


def _fingerprint(bus=1, length=32, lka_steering=False):
  fingerprint = gen_empty_fingerprint()
  if bus is not None:
    for addr in CANFD_RADAR_ADDRS:
      fingerprint[bus][addr] = length
  if lka_steering:
    fingerprint[2][0x50] = 16
  return fingerprint


class TestFlagBits:
  # IntFlag silently turns a duplicate value into an alias of the first name, so a fork
  # flag colliding with a newly added upstream flag would quietly enable both features
  def test_flags_unique(self):
    for flags in (HyundaiFlags, HyundaiSafetyFlags, HyundaiFlagsSP, HyundaiSafetyFlagsSP):
      members = {name: int(value) for name, value in vars(flags).items()
                 if not name.startswith('_') and isinstance(value, int)}
      if hasattr(flags, '__members__'):
        members.update({name: int(m.value) for name, m in flags.__members__.items()})
      seen: dict[int, str] = {}
      for name, value in members.items():
        assert value not in seen or seen[value] == name, f"{flags.__name__}.{name} reuses the bit of {seen[value]}"
        seen[value] = name


class TestCanFdRadarDetection:
  def test_detected_on_acan(self):
    CP, _ = _get_params(_fingerprint())
    assert CP.flags & HyundaiFlags.CANFD_RADAR
    assert not CP.radarUnavailable

  def test_short_0x180_not_detected(self):
    # an unrelated 8-byte 0x180 exists on E-CAN and CAM on the Sorento; it is not the radar
    CP, _ = _get_params(_fingerprint(length=8))
    assert not CP.flags & HyundaiFlags.CANFD_RADAR

  def test_other_bus_not_detected(self):
    for bus in (0, 2):
      CP, _ = _get_params(_fingerprint(bus=bus))
      assert not CP.flags & HyundaiFlags.CANFD_RADAR, bus

  def test_parser_follows_acan(self):
    # LKA steering cars swap A-CAN and E-CAN: A-CAN is bus 0
    for lka_steering, acan in ((False, 1), (True, 0)):
      CP, CP_SP = _get_params(_fingerprint(bus=acan, lka_steering=lka_steering))
      assert CP.flags & HyundaiFlags.CANFD_RADAR, lka_steering
      assert RadarInterface(CP, CP_SP).rcp.bus == acan


class TestCanFdRadarInterface:
  def setup_method(self):
    self.CP, self.CP_SP = _get_params(_fingerprint())
    self.RI = RadarInterface(self.CP, self.CP_SP)
    self.packer = CANPacker(DBC[self.CP.carFingerprint][Bus.pt])
    self.counter = 0

  def _frames(self, addrs, track_id):
    frames = []
    for addr in addrs:
      values = {"COUNTER": self.counter, "TRACK_ID1": track_id + addr - CANFD_RADAR_START_ADDR,
                "TRACK_HEARTBEAT1": 1, "LONG_DIST1": 30.0, "LAT_DIST1": -1.5, "REL_SPEED1": -2.0}
      frames.append(self.packer.make_can_msg(f"RADAR_TRACK_{addr:x}", 1, values))
    return frames

  def test_trigger_on_last_message(self):
    nanos = 0
    for _ in range(3):
      nanos += 30_000_000
      assert self.RI.update([(nanos, self._frames(CANFD_RADAR_ADDRS[:-1], 10))]) is None
      ret = self.RI.update([(nanos + 1_000_000, self._frames(CANFD_RADAR_ADDRS[-1:], 10))])
      assert ret is not None
      self.counter = (self.counter + 1) % 256

    assert sorted(p.trackId for p in ret.points) == list(range(10, 10 + CANFD_RADAR_MSG_COUNT))
    pt = ret.points[0]
    assert abs(pt.dRel - 30.0) < 0.05 and abs(pt.yRel + 1.5) < 0.05 and abs(pt.vRel + 2.0) < 0.05
