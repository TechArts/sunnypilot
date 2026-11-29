import math
import unittest
from types import SimpleNamespace

from opendbc.can import CANParser
from opendbc.car.hyundai.tests.gv70 import DBC_NAME
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.carstate_ext import CAMERA_STALE_FRAMES, CarStateExt
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

# EMS_01_10ms (0xB5) frames from route 000000ab--71233b2c2c, a long MAIN at 75.506 s (seconds since the first carState): limiter off,
# requested (ENG_SldSwSta 2, 30 ms in), requested, on (ENG_SldFuncSta 1, ENG_SldSwSta 1, 50 ms in); consecutive counters 0x3E-0x41
OFF = "d58e3e27007a41002700270000fa62004b0000401404cc120000009f45020000"
REQUEST = "cd343f27007a41002700270000fa62004b0000401404cc120051009f45120000"
REQUEST_2 = "51d94027007a41002700270000fa62004b0000401404cc120000009f45120000"
ON = "43a74127007a41002700270000fa62004b0001401404c4120051009f450a8015"


def make():
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  CP_SP = SimpleNamespace(flags=HyundaiFlagsSP.CCNC)
  return CarStateExt(CP, CP_SP), CANParser(DBC_NAME, [("EMS_01_10ms", math.nan)], 0)


class TestSpeedLimiter(unittest.TestCase):
  def test_long_main_on_route_ab(self):
    ext, cp = make()
    seen = []
    for i, frame in enumerate((OFF, REQUEST, REQUEST_2, ON)):
      cp.update([(10_000_000 * (i + 1), [(0xB5, bytes.fromhex(frame), 0)])])
      seen.append(ext.update_speed_limiter(cp))
    self.assertEqual(seen, [(False, False), (True, False), (True, False), (True, True)])

  def test_never_received(self):
    ext, cp = make()
    self.assertEqual(ext.update_speed_limiter(cp), (False, False))

  def test_stale_reads_off(self):
    """A limiter state that stopped arriving must not hold a long MAIN back."""
    ext, cp = make()
    cp.update([(10_000_000, [(0xB5, bytes.fromhex(ON), 0)])])
    for _ in range(CAMERA_STALE_FRAMES + 1):
      self.assertEqual(ext.update_speed_limiter(cp), (True, True))
    self.assertEqual(ext.update_speed_limiter(cp), (False, False))


if __name__ == "__main__":
  unittest.main()
