import unittest
from types import SimpleNamespace

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.sunnypilot.car.hyundai.carstate_ext import CarStateExt, CAMERA_STALE_FRAMES, ISLA_SIGN_CURVES, ISLA_SIGN_SCHOOL_CROSSING
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from opendbc.sunnypilot.car.hyundai.tests.fake_parser import FakeParser


def make(flags_sp=HyundaiFlagsSP.CCNC | HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE):
  CP = SimpleNamespace(flags=HyundaiFlags.CANFD)
  return CarStateExt(CP, SimpleNamespace(flags=flags_sp)), FakeParser("FR_CMR_02_100ms", 100_000_000, ISLA_AddtnlSign=0)


class TestAddtnlSign(unittest.TestCase):
  """The camera's additional sign (ISLA_AddtnlSign): carStateSP.speedLimitSchoolSign ("School Crossing") and speedLimitCurveSign (a curve
  warning), inputs of the speed-limit vote."""

  def test_signs(self):
    ext, cam = make()
    for sign in (ISLA_SIGN_SCHOOL_CROSSING, *ISLA_SIGN_CURVES, 0):
      cam.send(sign)
      self.assertEqual(ext.update_addtnl_sign(None, cam), sign)

  def test_stale_sign_reads_none(self):
    ext, cam = make()
    cam.send(ISLA_SIGN_CURVES[1])
    for _ in range(CAMERA_STALE_FRAMES + 1):
      self.assertEqual(ext.update_addtnl_sign(None, cam), ISLA_SIGN_CURVES[1])
    self.assertEqual(ext.update_addtnl_sign(None, cam), 0)

  def test_only_ccnc_with_speed_limits(self):
    for flags in (HyundaiFlagsSP.CCNC, HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE):
      ext, cam = make(flags)
      cam.send(ISLA_SIGN_SCHOOL_CROSSING)
      self.assertEqual(ext.update_addtnl_sign(None, cam), 0)


if __name__ == "__main__":
  unittest.main()
