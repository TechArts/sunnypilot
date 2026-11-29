"""Behaviour checks on recorded GV70 CAN (recorded.py fixtures, env GV70_FIXTURES), kept apart from the unit tests so those need no fixtures."""
import unittest

from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.sunnypilot.car.hyundai.ccnc import ALERTS_3_DISTANCE_1, ALERTS_3_DISTANCE_4, LONG_MAIN_LIMITER_OFF_FRAMES, \
  LONG_MAIN_RETRY_FRAMES, LONG_MAIN_RETRY_LAST_FRAME
from opendbc.sunnypilot.car.hyundai.tests import recorded
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP

FRAME_S = 0.011  # one 100 Hz frame, plus timestamp jitter
LONG_MAIN_MIN_S = 0.5  # a car's long MAIN is held at least this long (the car sets NORMAL_CRUISE_MAIN_BTN); a short MAIN pulse is ~0.12 s
LIMITER_OFF_S = LONG_MAIN_LIMITER_OFF_FRAMES * DT_CTRL
RETRY_S = LONG_MAIN_RETRY_FRAMES * DT_CTRL
RETRY_LAST_S = LONG_MAIN_RETRY_LAST_FRAME * DT_CTRL
LATE_ANSWER_S = 0.01  # a camera main seen in the retry's first 10 ms is the first short MAIN's late answer
TOL = 0.006  # s: CarState runs at the recorded can events, the controller at the recorded carControl a few ms later
MAIN_FIXTURES = ("mainlong_b2_1726", "mainlong_b3_0322", "mainlong_b5_0256")


class _Recorded(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    reason = recorded.skip_reason()
    if reason:
      raise unittest.SkipTest(reason)
    cls.r = recorded


class TestDistancePopupRecorded(_Recorded):
  """The distance pop-up on recorded CAN (routes b3 3:53, 99 1:59, 6b 2:10): the recorded camera 0x161 and carControl personality through the
  current controller. Bug (2510774de): the camera's own 4-level gap reached the dash, pop-ups 8/7/10 ("Distance 4") next to a 3/2/1 icon."""

  def test_popup_and_icon_show_personality_never_camera_gap(self):
    popups = 0
    for name in ("distbtn_b3_0353", "distbtn_99_0159", "distbtn_6b_0210"):
      for s in self.r.trace(name).apply:
        if s.popup is None:
          continue
        alerts_3, distance = s.popup
        at = f"{name} {self.r.fmt(s.t)}"
        self.assertIn(distance, (0, s.bars), f"{at}: DISTANCE {distance}, personality {s.bars}")
        self.assertNotEqual(distance, 4, at)
        if s.camera_alerts_3 and not ALERTS_3_DISTANCE_1 <= s.camera_alerts_3 <= ALERTS_3_DISTANCE_4:
          self.assertEqual(alerts_3, s.camera_alerts_3, f"{at}: the camera's own ALERTS_3 text {s.camera_alerts_3} must win")
        elif alerts_3:
          self.assertEqual(alerts_3, 6 + s.bars, f"{at}: pop-up ALERTS_3 {alerts_3} (Distance {alerts_3 - 6}), personality {s.bars}")
          popups += 1
    self.assertGreater(popups, 0)


class TestButtonHoldRecorded(_Recorded):
  """Button holds decoded from the recorded 0x1CF by the current CarState equal the logged carState.buttonEvents (within one frame), and a
  MAIN press is classified long (NORMAL_CRUISE_MAIN_BTN) or short right near the 0.5-0.6 s edge (b2 17:26.0 held 0.62 s)."""

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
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


class TestMainEngageRecorded(_Recorded):
  """Long MAIN on recorded CAN, open loop: the recorded 0xB5 (limiter), 0x1CF (the car's long MAIN) and the camera's SCC_CONTROL go through
  the current CarState and CarController. Routes b2 17:26.0 and b3 3:22.5: the short MAIN went out 6 ms after the limiter's off frame and the
  camera dropped it (6cd9e33b9); the synthetic loop tests had a camera that always answered."""

  @classmethod
  def setUpClass(cls):
    super().setUpClass()
    cls.names = [n for n in sorted(recorded.index()) if n in MAIN_FIXTURES or n.startswith("mainlong_ab_")]

  def _presses(self, name, **kw):
    """[(t_down, t_up, runs)] of the long MAIN presses that started a short MAIN."""
    return [(press[0], press[1], runs) for press, runs in self.r.press_runs(self.r.trace(name, **kw)) if press is not None and runs]

  def _camera_main_at(self, tr, t):
    return next((s.camera_main for s in reversed(tr.can) if s.t <= t), False)

  def test_short_main_waits_after_limiter_off(self):
    """Bug: the short MAIN went out 6 ms after the limiter's first off frame (b2 17:26.0, b3 3:22.5) and the camera dropped it."""
    checked = []
    for name in self.names:
      tr = self.r.trace(name)
      for a, _, runs in self._presses(name):
        off = self.r.limiter_first_off(tr, a, runs[0][0])
        if off is None:
          continue
        gap = runs[0][0] - off
        checked.append(f"{name} {self.r.fmt(a)}")
        self.assertGreaterEqual(gap, LIMITER_OFF_S - TOL, f"{name} {self.r.fmt(a)}: short MAIN {gap * 1000:.0f} ms after the limiter's off frame")
    self.assertIn("mainlong_b2_1726 17:26.00", checked)
    self.assertIn("mainlong_b3_0322 3:22.48", checked)

  def test_one_retry_only_while_camera_main_stays_off(self):
    """Bug: no retry when the camera dropped the short MAIN (b2 17:26.0, b3 3:22.5 stayed off); a retry after the camera's main rose would
    turn it off again."""
    retried = []
    for name in self.names:
      tr = self.r.trace(name)
      for a, _, runs in self._presses(name):
        if self._camera_main_at(tr, a):
          continue  # from cruise main on: the short MAIN turns it off, no retry
        first = runs[0][0]
        answered = any(s.camera_main for s in tr.can if first <= s.t < first + RETRY_S)
        label = f"{name} {self.r.fmt(a)}"
        if answered or first + RETRY_S - a > RETRY_LAST_S + TOL:
          self.assertEqual(len(runs), 1, f"{label}: retry although the camera's main rose (or too late in the press)")
        else:
          self.assertEqual(len(runs), 2, f"{label}: {len(runs) - 1} retries, the camera's main stayed off")
          self.assertAlmostEqual(runs[1][0] - first, RETRY_S, delta=0.02 + TOL, msg=label)
          self.assertLessEqual(runs[1][0] - a, RETRY_LAST_S + 0.02 + TOL, label)
          retried.append(label)
    self.assertIn("mainlong_b2_1726 17:26.00", retried)
    self.assertIn("mainlong_b3_0322 3:22.48", retried)
    self.assertNotIn("mainlong_b5_0256 2:56.80", retried)

  def test_no_retry_after_late_camera_answer(self):
    """Bug (6cd9e33b9): the camera's main rising in the retry's first 10 ms (the first short MAIN's late answer) still let the whole retry
    out, a second press that turns the camera's main off again. The recorded camera never answered these presses: its main is forced on
    from the retry's start."""
    for name, down in (("mainlong_b2_1726", "17:26.00"), ("mainlong_b3_0322", "3:22.48")):
      a, _, runs = next(p for p in self._presses(name) if self.r.fmt(p[0]) == down)
      self.assertEqual(len(runs), 2, f"{name} {down}: no retry to answer late")
      retry = runs[1][0]
      tr = self.r.trace(name, camera_main_from=retry)
      rise = self.r.camera_main_rise(tr, a, retry + 0.1)
      self.assertIsNotNone(rise)
      self.assertLessEqual(rise - retry, LATE_ANSWER_S, f"{name}: the forced answer is not late (in the retry's first 10 ms)")
      sent_after = [s.t for s in tr.apply if s.short_main and rise < s.t < a + 1.0]
      self.assertEqual(sent_after, [], f"{name} {down}: {len(sent_after)} short MAIN frames after the camera's main rose at {self.r.fmt(rise)}")

class TestNavSpeedLimitRecorded(_Recorded):
  """Bug (430854b5d): tests built CarState with CP_SP=None and crashed at carstate.py:390. Here the real CarInterface builds
  CarState(CP, CP_SP) with the CP_SP of the fixture's fingerprint, and update_canfd_ext's navSpeedLimit from the recorded 0x4A3 must equal the
  logged carStateSP.navSpeedLimit frame by frame (routes 93 Winnetka, 84 CA-138)."""

  def test_recorded_nav_limit_matches_logged(self):
    for name in ("sl_93_winnetka", "sl_84_ca138"):
      tr = self.r.trace(name)
      self.assertIsInstance(tr.cp_sp, structs.CarParamsSP)
      self.assertTrue(tr.cp_sp.flags & HyundaiFlagsSP.CCNC)
      pairs = self.r.nav_compared(tr)
      self.assertGreater(len(pairs), 1000)
      self.assertTrue(any(p for _, p, _ in pairs), f"{name}: no nav speed limit parsed")
      bad = [(self.r.fmt(t), round(p * CV.MS_TO_MPH), round(lg * CV.MS_TO_MPH)) for t, p, lg in pairs if abs(p - lg) > self.r.NAV_MATCH]
      self.assertEqual(bad, [], f"{name}: (t, parsed mph, logged mph) differ on {len(bad)} frames")

if __name__ == "__main__":
  unittest.main()
