import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# CAN-FD radar tracks: 0x180 - 0x184 on A-CAN, two tracks per message, sent in that order
# every ~30 ms (measured 32-33 Hz on a Kia Sorento 4th gen)
CANFD_RADAR_START_ADDR = 0x180
CANFD_RADAR_MSG_COUNT = 5
CANFD_RADAR_FREQ = 33

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if CP.flags & HyundaiFlags.CANFD_RADAR:
    messages = [(f"RADAR_TRACK_{addr:x}", CANFD_RADAR_FREQ)
                for addr in range(CANFD_RADAR_START_ADDR, CANFD_RADAR_START_ADDR + CANFD_RADAR_MSG_COUNT)]
    return CANParser(DBC[CP.carFingerprint][Bus.pt], messages, CanBus(CP).ACAN)
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    if CP.flags & HyundaiFlags.CANFD_RADAR:
      # last message of the cycle, so all five are from the same radar cycle
      self.trigger_msg = CANFD_RADAR_START_ADDR + CANFD_RADAR_MSG_COUNT - 1
    else:
      self.trigger_msg = RADAR_START_ADDR + RADAR_MSG_COUNT - 1

    if self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  def _update(self, rcp, updated_messages):
    if self.CP.flags & HyundaiFlags.CANFD_RADAR:
      return self._update_canfd(rcp)

    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.use_radar_interface_ext:
      return self.update_ext(rcp, ret)

    for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if addr not in self.pts:
        self.pts[addr] = structs.RadarData.RadarPoint()
        self.pts[addr].trackId = self.track_id
        self.track_id += 1

      valid = msg['STATE'] in (3, 4)
      if valid:
        azimuth = math.radians(msg['AZIMUTH'])
        self.pts[addr].dRel = math.cos(azimuth) * msg['LONG_DIST']
        self.pts[addr].yRel = 0.5 * -math.sin(azimuth) * msg['LONG_DIST']
        self.pts[addr].vRel = msg['REL_SPEED']

      else:
        del self.pts[addr]

    ret.points = list(self.pts.values())
    return ret

  def _update_canfd(self, rcp):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    # pts keeps latest radar status
    self.pts.clear()

    for addr in range(CANFD_RADAR_START_ADDR, CANFD_RADAR_START_ADDR + CANFD_RADAR_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]
      for i in (1, 2):
        track_id = int(msg[f'TRACK_ID{i}'])
        if track_id == 0 or int(msg[f'TRACK_HEARTBEAT{i}']) == 0:
          continue

        pt = structs.RadarData.RadarPoint()
        pt.trackId = track_id
        pt.dRel = float(msg[f'LONG_DIST{i}'])
        pt.yRel = float(msg[f'LAT_DIST{i}'])
        pt.vRel = float(msg[f'REL_SPEED{i}'])
        self.pts[track_id] = pt

    ret.points = list(self.pts.values())
    return ret
