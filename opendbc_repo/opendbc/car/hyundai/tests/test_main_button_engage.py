import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.hyundai.carstate import CarState, MAIN_PRESS_FRAMES
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP

ButtonType = structs.CarState.ButtonEvent.Type
FLAG = HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE


def _cp(candidate, alpha_long, lfa_alt=True, ccnc=True):
  fingerprint = gen_empty_fingerprint()
  can = CanBus(None, fingerprint)
  fingerprint[can.ECAN] = {0x1CF: 8}
  fingerprint[can.CAM] = {}
  if lfa_alt:
    fingerprint[can.CAM][0xCB] = 24
  if ccnc:
    fingerprint[can.CAM].update({0x161: 32, 0x162: 32})
  cp = CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)
  return cp, CarInterface.get_params_sp(cp, candidate, fingerprint, [], alpha_long, False, False)


def _flag(cp_sp):
  return bool(cp_sp.safetyParam & FLAG)


class TestMainButtonEngage(unittest.TestCase):
  def test_flag_only_for_long_ccnc_lfa_alt(self):
    cp, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, True)
    assert cp.openpilotLongitudinalControl
    assert _flag(cp_sp)

    # stock longitudinal, no LFA_ALT, no CCNC: unchanged
    assert not _flag(_cp(CAR.GENESIS_GV70_2ND_GEN, False)[1])
    assert not _flag(_cp(CAR.GENESIS_GV70_2ND_GEN, True, lfa_alt=False)[1])
    assert not _flag(_cp(CAR.GENESIS_GV70_2ND_GEN, True, ccnc=False)[1])
    for candidate in (CAR.KIA_EV6, CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_SONATA_2024):
      assert not _flag(_cp(candidate, True, lfa_alt=False, ccnc=False)[1])

  def test_flag_is_the_reserved_bit(self):
    assert FLAG == 32
    _, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, True)
    assert cp_sp.safetyParam & FLAG
    assert not _cp(CAR.GENESIS_GV70_2ND_GEN, False)[1].safetyParam & FLAG

  def _carstate(self, alpha_long=True):
    cp, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, alpha_long)
    return CarState(cp, cp_sp)

  def test_carstate_gate(self):
    assert self._carstate().long_main_button_engage
    assert not self._carstate(alpha_long=False).long_main_button_engage

  def _update(self, alpha_long, camera_main, main_btn, long_btn=0):
    cp, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, alpha_long)
    cs = CarState(cp, cp_sp)
    parsers = cs.get_can_parsers(cp, cp_sp)
    packer = CANPacker(DBC[CAR.GENESIS_GV70_2ND_GEN][Bus.pt])
    can = CanBus(cp)
    ret, engage = None, False
    for i in range(3):
      ts = (i + 1) * 10_000_000
      parsers[Bus.pt].update([(ts, [packer.make_can_msg("CRUISE_BUTTONS", can.ECAN, {"ADAPTIVE_CRUISE_MAIN_BTN": main_btn,
                                                                                      "NORMAL_CRUISE_MAIN_BTN": long_btn})])])
      parsers[Bus.cam].update([(ts, [packer.make_can_msg("SCC_CONTROL", can.CAM, {"MainMode_ACC": camera_main})])])
      ret, ret_sp = cs.update(parsers)
      self.ret_sp = ret_sp
      if i == 0:
        self.first_events = [(be.type, be.pressed) for be in ret.buttonEvents]
      engage = engage or cs.main_button_enable
    return cs, ret, engage

  def test_long_main_is_a_main_press(self):
    # route 94: a long MAIN sends only NORMAL_CRUISE_MAIN_BTN; it must engage as MAIN does and reach card as carStateSP.mainCruiseLong
    _, ret, engage = self._update(True, camera_main=1, main_btn=0, long_btn=1)
    assert (ButtonType.mainCruise, True) in self.first_events
    assert engage and ret.cruiseState.available
    assert self.ret_sp.mainCruiseLong
    self._update(True, camera_main=1, main_btn=1)
    assert not self.ret_sp.mainCruiseLong

  def test_long_main_bit_ignored_without_main_button_engage(self):
    self._update(False, camera_main=0, main_btn=0, long_btn=1)
    assert ButtonType.mainCruise not in [t for t, _ in self.first_events]

  def test_camera_main_is_the_cruise_available_state(self):
    cs, ret, engage = self._update(True, camera_main=1, main_btn=1)
    assert ret.cruiseState.available and cs.main_cruise_enabled
    assert engage  # the camera's main rose with a main press
    _, ret, engage = self._update(True, camera_main=0, main_btn=0)
    assert not ret.cruiseState.available and not engage

  def test_camera_main_without_press_does_not_engage(self):
    _, ret, engage = self._update(True, camera_main=1, main_btn=0)
    assert not ret.cruiseState.available  # raw camera availability is not the panda's driver-qualified main
    assert not engage

  def test_unpaired_camera_rise_then_pause_release_gives_no_enable(self):
    cp, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, True)
    cs = CarState(cp, cp_sp)
    parsers = cs.get_can_parsers(cp, cp_sp)
    packer = CANPacker(DBC[CAR.GENESIS_GV70_2ND_GEN][Bus.pt])
    can = CanBus(cp)

    def frame(i, camera_main, main_btn, cruise_btn):
      ts = (i + 1) * 10_000_000
      parsers[Bus.pt].update([(ts, [packer.make_can_msg("CRUISE_BUTTONS", can.ECAN, {"ADAPTIVE_CRUISE_MAIN_BTN": main_btn, "CRUISE_BUTTONS": cruise_btn})])])
      parsers[Bus.cam].update([(ts, [packer.make_can_msg("SCC_CONTROL", can.CAM, {"MainMode_ACC": camera_main})])])
      ret, _ = cs.update(parsers)
      return ret, cs.update_button_enable(ret.buttonEvents)

    for i in range(3):
      ret, enable = frame(i, 1, 0, 0)  # the camera's main rises by itself
    assert not ret.cruiseState.available
    ret, enable = frame(3, 1, 0, 4)  # pause key down
    assert not ret.cruiseState.available
    ret, enable = frame(4, 1, 0, 0)  # and released
    assert not ret.cruiseState.available and not enable

  def test_paired_press_publishes_available(self):
    _, ret, engage = self._update(True, camera_main=1, main_btn=1)
    assert engage and ret.cruiseState.available

  def test_stock_long_unaffected(self):
    _, _, engage = self._update(False, camera_main=1, main_btn=1)
    assert not engage


class TestCameraMain(unittest.TestCase):
  """The camera's MainMode_ACC is the main cruise state; a main press only pairs with its rising edge into an engage request."""

  def setUp(self):
    cp, cp_sp = _cp(CAR.GENESIS_GV70_2ND_GEN, True)
    self.cs = CarState(cp, cp_sp)

  def _step(self, camera_main, pressed=False, frames=1):
    out = False
    for _ in range(frames):
      out = self.cs.update_camera_main(camera_main, pressed)
    return out

  def test_press_then_camera_rises_engages(self):
    self.assertFalse(self._step(False, pressed=True))
    self.assertFalse(self._step(False, frames=10))
    self.assertTrue(self._step(True))
    self.assertFalse(self._step(True, frames=5))  # one request per edge

  def test_camera_rises_then_press_engages(self):
    self.assertFalse(self._step(True))
    self.assertFalse(self._step(True, frames=10))
    self.assertTrue(self._step(True, pressed=True))

  def test_same_frame_engages(self):
    self.assertTrue(self._step(True, pressed=True))

  def test_camera_ignores_press(self):
    self._step(False, pressed=True)
    self.assertFalse(self._step(False, frames=5 * MAIN_PRESS_FRAMES))
    self.assertFalse(self.cs.camera_main)

  def test_camera_main_without_press_does_not_engage(self):
    self.assertFalse(self._step(True, frames=5))
    self.assertTrue(self.cs.camera_main)
    self._step(True, frames=MAIN_PRESS_FRAMES + 5)
    self.assertFalse(self._step(True, pressed=True))  # a press long after the rise has nothing to pair with

  def test_stale_press_does_not_engage(self):
    self._step(False, pressed=True)
    self._step(False, frames=MAIN_PRESS_FRAMES + 5)
    self.assertFalse(self._step(True))

  def test_falling_edge_is_available_false_and_no_engage(self):
    self._step(True, pressed=True)
    self.assertFalse(self._step(False, pressed=True))
    self.assertFalse(self.cs.camera_main)

  def test_press_then_cancel_then_late_camera_rise_engages_nothing(self):
    self._step(False, pressed=True)
    self.assertFalse(self.cs.update_camera_main(False, False, cancel_pressed=True))
    self.assertFalse(self._step(True))  # the late answer
    self.assertFalse(self.cs.main_qualified)

  def test_cancel_with_main_press_does_not_pair(self):
    self.assertFalse(self.cs.update_camera_main(True, True, cancel_pressed=True))

  def test_pairing_is_single_use(self):
    self.assertTrue(self._step(True, pressed=True))
    self.assertFalse(self._step(False))
    self.assertFalse(self._step(True))  # fall and rise inside the window: the old press is spent
    self.assertFalse(self.cs.main_qualified)

  def test_camera_first_pairing_is_single_use(self):
    self.assertFalse(self._step(True))
    self.assertTrue(self._step(True, pressed=True))
    self.assertFalse(self._step(False))
    self.assertFalse(self._step(True))

  def test_camera_only_rise_is_not_a_qualified_main(self):
    self._step(True, frames=5)
    self.assertFalse(self.cs.main_qualified)
    set_release = [structs.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
    self.assertFalse(self.cs.update_button_enable(set_release))

  def test_unknown_camera_state_keeps_last(self):
    self._step(True, pressed=True)
    self.assertFalse(self._step(None, frames=5))
    self.assertTrue(self.cs.camera_main)

  def test_set_res_needs_camera_main(self):
    set_release = [structs.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
    self.cs.main_qualified = True
    self.assertTrue(self.cs.update_button_enable(set_release))
    self.assertFalse(self.cs.update_button_enable([structs.CarState.ButtonEvent(type=ButtonType.accelCruise, pressed=True)]))
    self.cs.main_qualified = False
    self.assertFalse(self.cs.update_button_enable(set_release))
    self.cs.main_button_enable = True  # an engage request still goes through
    self.assertTrue(self.cs.update_button_enable([]))


FRAME_S = 0.011  # one 100 Hz frame, plus timestamp jitter
LONG_MAIN_MIN_S = 0.5  # a car's long MAIN is held at least this long (the car sets NORMAL_CRUISE_MAIN_BTN); a short MAIN pulse is ~0.12 s


class TestButtonHoldRecorded(unittest.TestCase):
  """Button holds decoded from the recorded 0x1CF by the current CarState equal the logged carState.buttonEvents (within one frame), and a
  MAIN press is classified long (NORMAL_CRUISE_MAIN_BTN) or short right near the 0.5-0.6 s edge (b2 17:26.0 held 0.62 s)."""

  @classmethod
  def setUpClass(cls):
    from opendbc.sunnypilot.car.hyundai.tests import recorded
    reason = recorded.skip_reason()
    if reason:
      raise unittest.SkipTest(reason)
    cls.r = recorded
    cls.names = [n for n in sorted(recorded.index()) if "buttons" in recorded.applicable(n)]

  def test_hold_matches_logged(self):
    holds = {}
    for name in self.names:
      tr = self.r.trace(name)
      logs_long_main = any(v for _, v in tr.logged_long_main)  # older builds logged neither mainCruiseLong nor a long MAIN's mainCruise
      for typ, (a, b), match in self.r.button_pairs(tr):
        at = f"{name} {self.r.fmt(a)} {typ}"
        if match is None and typ in ("mainCruise", "mainLong") and not logs_long_main:
          continue
        self.assertIsNotNone(match, f"{at}: no logged press")
        self.assertAlmostEqual(a, match[1], delta=FRAME_S, msg=at)
        if b is None or match[2] is None:
          self.assertEqual(b, match[2], at)
          continue
        self.assertAlmostEqual(b - a, match[2] - match[1], delta=FRAME_S, msg=at)
        holds[(name, self.r.fmt(a), typ)] = round(b - a, 2)
    for key, hold in {("mainlong_b2_1726", "17:26.00", "mainLong"): 0.62, ("mainlong_b2_1726", "17:31.36", "mainLong"): 1.08,
                      ("mainlong_b3_0322", "3:22.48", "mainLong"): 2.12, ("mainlong_b3_0322", "3:31.70", "mainLong"): 1.04,
                      ("mainlong_b5_0256", "2:56.80", "mainLong"): 1.04, ("lanesafety_99_0042", "0:42.66", "lkas"): 2.40,
                      ("lanesafety_b2_1631", "16:37.00", "lkas"): 2.74}.items():
      if key[0] in self.names:
        self.assertAlmostEqual(holds.get(key, -1), hold, delta=FRAME_S, msg=str(key))

  def test_main_long_short_classification(self):
    for name in self.names:
      pairs = self.r.button_pairs(self.r.trace(name))
      longs = [p[1] for p in pairs if p[0] == "mainLong"]
      for typ, (a, b), _ in pairs:
        if typ != "mainCruise" or b is None:
          continue
        is_long = any(la <= a + FRAME_S and (lb is None or lb >= a) for la, lb in longs)
        kind = "long" if is_long else "short"
        self.assertEqual(is_long, b - a >= LONG_MAIN_MIN_S, f"{name} {self.r.fmt(a)}: MAIN held {b - a:.2f} s classified {kind}")


if __name__ == "__main__":
  unittest.main()
