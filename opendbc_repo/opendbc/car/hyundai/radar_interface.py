import math

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.interfaces import RadarInterfaceBase
from opendbc.car.hyundai.values import DBC, HyundaiFlags

from opendbc.sunnypilot.car.hyundai.radar_interface_ext import RadarInterfaceExt

RADAR_START_ADDR = 0x500
RADAR_MSG_COUNT = 32

# MRR35 radar on CAN FD: 32 tracks in 0x3A5-0x3C4 on ACAN (bus 1), ~20 Hz
MRR35_START_ADDR = 0x3A5
MRR35_MSG_COUNT = 32
MRR35_VALID_STATES = (3, 4)  # measured, coasted

# POC for parsing corner radars: https://github.com/commaai/openpilot/pull/24221/


def get_radar_can_parser(CP):
  if Bus.radar not in DBC[CP.carFingerprint]:
    return None

  if CP.flags & HyundaiFlags.CANFD_MRR35_RADAR:
    messages = [(f"RADAR_TRACK_{addr:x}", 20) for addr in range(MRR35_START_ADDR, MRR35_START_ADDR + MRR35_MSG_COUNT)]
  else:
    messages = [(f"RADAR_TRACK_{addr:x}", 50) for addr in range(RADAR_START_ADDR, RADAR_START_ADDR + RADAR_MSG_COUNT)]
  return CANParser(DBC[CP.carFingerprint][Bus.radar], messages, 1)


class RadarInterface(RadarInterfaceBase, RadarInterfaceExt):
  def __init__(self, CP, CP_SP):
    RadarInterfaceBase.__init__(self, CP, CP_SP)
    RadarInterfaceExt.__init__(self, CP, CP_SP)
    self.mrr35 = bool(CP.flags & HyundaiFlags.CANFD_MRR35_RADAR) and not CP.radarUnavailable
    self.rcp = None if CP.radarUnavailable else get_radar_can_parser(CP)
    self.trigger_msg = MRR35_START_ADDR + MRR35_MSG_COUNT - 1 if self.mrr35 else RADAR_START_ADDR + RADAR_MSG_COUNT - 1

    if self.rcp is None:
      self.initialize_radar_ext(self.trigger_msg)

  def _update(self, rcp, updated_messages):
    ret = structs.RadarData()
    if not rcp.can_valid:
      ret.errors.canError = True

    if self.mrr35:
      return self._update_mrr35(rcp, ret)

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

  def _update_mrr35(self, rcp, ret):
    for addr in range(MRR35_START_ADDR, MRR35_START_ADDR + MRR35_MSG_COUNT):
      msg = rcp.vl[f"RADAR_TRACK_{addr:x}"]

      if msg['STATE'] in MRR35_VALID_STATES:
        if addr not in self.pts:
          self.pts[addr] = structs.RadarData.RadarPoint()
          self.pts[addr].trackId = self.track_id
          self.track_id += 1

        self.pts[addr].dRel = msg['LONG_DIST']
        self.pts[addr].yRel = msg['LAT_DIST']  # left positive, like yRel: 90 % sign agreement with the model lead on recorded drives
        self.pts[addr].vRel = msg['REL_SPEED']
      else:
        self.pts.pop(addr, None)

    ret.points = list(self.pts.values())
    return ret
