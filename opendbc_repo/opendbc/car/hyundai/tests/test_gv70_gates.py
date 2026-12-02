import unittest

from opendbc.car.hyundai.carcontroller import GAIN_RISE, GAIN_RISE_HANDS_OFF
from opendbc.car.hyundai.tests.gv70 import gv70_controller
from opendbc.car.hyundai.values import CAR
from opendbc.sunnypilot.car.hyundai.lfa_alt import gv70_lfa_alt
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP


def _driver_settings(cp_sp):
  cp_sp.flags |= HyundaiFlagsSP.STEER_FEEL_STOCK | HyundaiFlagsSP.STEER_FEEL_ALL_SPEEDS
  cp_sp.hyundaiTakeoverTorque = 150


class TestGv70Gates(unittest.TestCase):
  """Every GV70-only feature is on for the GV70 on LFA_ALT and off on another CAN FD LFA_ALT angle car, which keeps upstream behaviour."""

  def _gates(self, candidate):
    cp, cp_sp, cc, _ = gv70_controller(tweak_sp=_driver_settings, candidate=candidate)
    self.assertTrue(cp_sp.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER)
    self.assertTrue(cp.openpilotLongitudinalControl)
    return {
      "predicate": gv70_lfa_alt(cp, cp_sp),
      "soft_stop": bool(cp_sp.flags & HyundaiFlagsSP.SOFT_STOP),
      "main_button_engage": bool(cp_sp.safetyParam & HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE),
      "camera_handback": bool(cp_sp.safetyParam & HyundaiSafetyFlagsSP.CAMERA_HANDBACK),
      "takeover": cc.takeover.enabled,
      "steer_feel": cc.steer_feel_blend > 0.0,
      "fast_hands_off_rise": cc.gain_hands_off_rise == GAIN_RISE_HANDS_OFF,
    }

  def test_gv70_lfa_alt_has_all(self):
    gates = self._gates(CAR.GENESIS_GV70_2ND_GEN)
    self.assertEqual(gates, dict.fromkeys(gates, True))

  def test_other_lfa_alt_angle_car_has_none(self):
    gates = self._gates(CAR.KIA_SPORTAGE_HEV_2026)
    self.assertEqual(gates, dict.fromkeys(gates, False))
    self.assertEqual(gv70_controller(candidate=CAR.KIA_SPORTAGE_HEV_2026)[2].gain_hands_off_rise, GAIN_RISE)


if __name__ == "__main__":
  unittest.main()
