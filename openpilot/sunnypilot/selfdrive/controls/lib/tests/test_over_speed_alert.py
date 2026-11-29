"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace
from typing import cast
from unittest import mock

import pytest

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.controls.lib import over_speed_alert
from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import (
  OverSpeedAlert, OverSpeedAlertHelper, over_speed, over_speed_margin_ms, OVER_SPEED_HOLD_TIME, OVER_SPEED_REARM_CLEAR_TIME)
from openpilot.sunnypilot.selfdrive.driver_profile import OverSpeed
from openpilot.selfdrive.test.gv70_fixtures import replays
from openpilot.selfdrive.test.gv70_fixtures.testing import near, needs_fixtures

LIMIT = 35 * CV.MPH_TO_MS
HOLD = round(OVER_SPEED_HOLD_TIME / DT_MDL)
REARM = round(OVER_SPEED_REARM_CLEAR_TIME / DT_MDL)


def run(alert, frames, v_mph, limit=LIMIT, margin=10, metric=False):
  return [alert.step(v_mph * CV.MPH_TO_MS, limit, margin, metric) for _ in range(frames)]


def sm_of(mph, follow=False, offset=0, school_pending=False):
  return cast(messaging.SubMaster, {'carState': SimpleNamespace(vEgo=mph * CV.MPH_TO_MS),
                                    'carStateSP': SimpleNamespace(speedLimitFollow=follow, speedLimitFollowOffset=float(offset),
                                                                  speedLimitSchoolPending=school_pending)})


class TestOverSpeedAlert(unittest.TestCase):
  def test_margin_units(self):
    self.assertAlmostEqual(over_speed_margin_ms(10, False), 10 * CV.MPH_TO_MS)
    self.assertAlmostEqual(over_speed_margin_ms(10, True), 10 * CV.KPH_TO_MS)

  def test_threshold_is_strict(self):
    m = over_speed_margin_ms(10, False)
    self.assertFalse(over_speed(LIMIT + m, LIMIT, m))
    self.assertTrue(over_speed(LIMIT + m + 0.01, LIMIT, m))

  def test_fires_once_after_hold(self):
    a = OverSpeedAlert()
    out = run(a, HOLD + 100, 46)
    self.assertEqual(out.index(True), HOLD - 1)
    self.assertEqual(sum(out), 1)

  def test_at_margin_never_fires(self):
    self.assertFalse(any(run(OverSpeedAlert(), 3 * HOLD, 45)))

  def test_hold_resets_when_dip_below(self):
    a = OverSpeedAlert()
    self.assertFalse(any(run(a, HOLD - 1, 46)))
    self.assertFalse(any(run(a, 1, 40)))
    self.assertFalse(any(run(a, HOLD - 1, 46)))
    self.assertTrue(any(run(a, 1, 46)))

  def test_rearm_needs_clear_time(self):
    a = OverSpeedAlert()
    self.assertTrue(any(run(a, HOLD, 46)))
    self.assertFalse(any(run(a, REARM - 1, 40)))  # just short of re-arming
    self.assertFalse(any(run(a, HOLD + 10, 46)))  # still disarmed
    self.assertFalse(any(run(a, REARM - 1, 40)))
    run(a, 1, 40)  # re-armed
    self.assertTrue(any(run(a, HOLD, 46)))

  def test_over_speed_resets_rearm_clear_timer(self):
    a = OverSpeedAlert()
    run(a, HOLD, 46)
    run(a, REARM - 1, 40)
    run(a, 1, 46)  # back over: the clear stretch restarts
    self.assertFalse(any(run(a, REARM - 1, 40)))
    self.assertFalse(any(run(a, HOLD + 10, 46)))

  def test_no_limit(self):
    a = OverSpeedAlert()
    self.assertFalse(any(run(a, 3 * HOLD, 90, limit=0.)))

  def test_limit_lost_counts_as_clear(self):
    a = OverSpeedAlert()
    self.assertFalse(any(run(a, HOLD - 1, 46)))
    run(a, 1, 46, limit=0.)
    self.assertFalse(any(run(a, HOLD - 1, 46)))

  def test_off(self):
    a = OverSpeedAlert()
    self.assertFalse(any(run(a, 3 * HOLD, 90, margin=0)))

  def test_off_resets_state(self):
    a = OverSpeedAlert()
    self.assertTrue(any(run(a, HOLD, 46)))
    run(a, 1, 46, margin=0)
    self.assertTrue(any(run(a, HOLD, 46)))

  def test_metric_margin(self):
    a = OverSpeedAlert()
    limit = 50 * CV.KPH_TO_MS
    self.assertFalse(any(a.step(59 * CV.KPH_TO_MS, limit, 10, True) for _ in range(2 * HOLD)))
    self.assertTrue(any(a.step(61 * CV.KPH_TO_MS, limit, 10, True) for _ in range(HOLD)))

  def test_limit_drop_starts_fresh_hold(self):
    a = OverSpeedAlert()
    lim40, lim25 = 40 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS
    self.assertFalse(any(run(a, 3 * HOLD, 40, limit=lim40)))  # at the limit: fine
    out = run(a, HOLD + 5, 40, limit=lim25)  # 40 -> 25 mph at 40 mph
    self.assertFalse(any(out[:HOLD - 1]))
    self.assertTrue(out[HOLD - 1])

  def test_limit_change_after_firing_rearms_with_fresh_hold(self):
    a = OverSpeedAlert()
    self.assertTrue(any(run(a, HOLD, 46)))
    self.assertFalse(any(run(a, HOLD + 5, 46)))  # latched
    out = run(a, HOLD, 46, limit=35.5 * CV.MPH_TO_MS)  # the limit moves: a new road
    self.assertFalse(any(out[:HOLD - 1]))
    self.assertTrue(out[HOLD - 1])

  def test_outage_then_recovery_while_speeding_chimes_again(self):
    a = OverSpeedAlert()
    self.assertTrue(any(run(a, HOLD, 46)))
    run(a, 3, 46, limit=0.)  # brief outage
    out = run(a, HOLD, 46)
    self.assertFalse(any(out[:HOLD - 1]))
    self.assertTrue(out[HOLD - 1])

  def test_helper_uses_the_limit_in_force_while_a_lower_one_is_ahead(self):
    class FakeParams:
      def get(self, key, return_default=False):
        return 10 if key == "SpeedLimitOverSpeedAlert" else 0

      def get_bool(self, key):
        return False

    with mock.patch.object(over_speed_alert, "Params", FakeParams):
      helper = OverSpeedAlertHelper()
    lim40, lim25 = 40 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS
    def sm_at(mph):  # the helper reads carState.vEgo and carStateSP's speed-limit follow
      return sm_of(mph)
    at40, at52 = sm_at(40), sm_at(52)
    # a 25 ahead the vote already slows for: the 40 is in force until its start; 40 mph is fine there
    events = mock.Mock()
    for _ in range(3 * HOLD):
      helper.update(at40, lim40, events)
    events.add.assert_not_called()
    for _ in range(HOLD):  # the 25 applies now
      helper.update(at40, lim25, events)
    events.add.assert_called_once()
    # speeding over the 40 during the approach still chimes
    with mock.patch.object(over_speed_alert, "Params", FakeParams):
      helper = OverSpeedAlertHelper()
    events = mock.Mock()
    for _ in range(HOLD):
      helper.update(at52, lim40, events)
    events.add.assert_called_once()

  def test_freeway_margin(self):
    def helper_with(param_margin, freeway_margin, metric=False):
      class FakeParams:
        def get(self, key, return_default=False):
          return param_margin if key == "SpeedLimitOverSpeedAlert" else 0

        def get_bool(self, key):
          return metric
      with mock.patch.object(over_speed_alert, "Params", FakeParams):
        return OverSpeedAlertHelper(OverSpeed(freeway_margin_mph=freeway_margin))
    lim65, lim54, lim40 = 65 * CV.MPH_TO_MS, 54 * CV.MPH_TO_MS, 40 * CV.MPH_TO_MS
    h = helper_with(10, 20)
    # a 65 freeway: 20 over; 55 is the class boundary (freeway_min_mph), 54 stays on the street margin; town keeps 10
    self.assertEqual((h.margin_for(lim65), h.margin_for(55 * CV.MPH_TO_MS), h.margin_for(lim54), h.margin_for(lim40)), (20, 20, 10, 10))
    self.assertEqual(helper_with(10, 0).margin_for(lim65), 10)  # 0 = the param's margin
    self.assertEqual(helper_with(0, 20).margin_for(lim65), 0)  # the param at 0 keeps the chime off
    self.assertEqual(helper_with(10, 20, metric=True).margin_for(90 * CV.KPH_TO_MS), 20)  # km/h display: 90 is the class
    # follow at 80 in a 65 (freeway offset +15): silent; 84 too; 86 chimes
    def chimes(mph):
      events = mock.Mock()
      for _ in range(HOLD):
        h.update(sm_of(mph), lim65, events)
      return events.add.called
    self.assertFalse(chimes(80))
    self.assertFalse(chimes(84))
    self.assertTrue(chimes(86))

  def test_follow_offset_floor(self):
    class FakeParams:
      def get(self, key, return_default=False):
        return 10 if key == "SpeedLimitOverSpeedAlert" else 0

      def get_bool(self, key):
        return False
    with mock.patch.object(over_speed_alert, "Params", FakeParams):
      h = OverSpeedAlertHelper(OverSpeed(freeway_margin_mph=20))
    lim65, lim25 = 65 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS
    # offset +16 on a freeway (b2): margin max(20, 21) = 21; +13: the freeway 20 stays; street +11 in a 25 (b2 46:23): 16, not 10
    self.assertEqual((h.margin_for(lim65, 16), h.margin_for(lim65, 13), h.margin_for(lim25, 11), h.margin_for(lim25, 0)), (21, 20, 16, 10))
    self.assertEqual(h.margin_for(lim25, None), 10)  # not following: the param
    self.assertEqual(h.margin_for(lim25, -5), 10)  # never below the param
    h.margin = 0
    self.assertEqual(h.margin_for(lim25, 11), 0)  # the param at 0 keeps it off while following
    h.margin = 10

    def chimes(mph, follow, offset=11, school_pending=False):
      events = mock.Mock()
      h.alert.reset()
      for _ in range(HOLD):
        h.update(sm_of(mph, follow, offset, school_pending), lim25, events)
      return events.add.called
    self.assertFalse(chimes(36, True))  # openpilot's own 25 + 11
    self.assertFalse(chimes(41, True))
    self.assertTrue(chimes(42, True))
    self.assertTrue(chimes(36, False))
    # a school 25 waiting for SET-: the set speed stays at 41, the published offset is that held gap (16), not a follow offset: the param's 10
    self.assertTrue(chimes(40, True, offset=16, school_pending=True))
    self.assertFalse(chimes(40, True, offset=16))


@needs_fixtures
class TestOverSpeedRecorded:
  """OverSpeedAlertHelper on the recorded drives (research/test-fixtures-and-tests-2026-11-28.md test 5): margin 10, the profile's freeway
  margin (0), the limit in force from the replayed vote and the follow's offset from the replayed speed-limit follow."""

  def test_no_chime_at_the_follow_speed(self):
    # b2 28:46.9: follow +13 on a freeway 65, the car at openpilot's own set speed (13 such chimes were logged before 1458ee98f)
    assert replays.REPLAYS["over_speed"]("overspeed_b2_2846") == []

  @pytest.mark.parametrize("name,mmss", [("overspeed_b3_1001", "10:01.5"), ("school_ab_0121", "1:24.9"), ("sl_b3_0940", "10:01.5")])
  def test_true_chime_kept(self, name, mmss):
    lines = replays.REPLAYS["over_speed"](name)
    assert len(lines) == 1 and near(lines, mmss, "over-speed chime")

  def test_big_drop_chimes_after_the_vote_applies(self):
    # ac 17:07.7 the vote applies 30 at 48 mph (the logged build 17:11.1, its chime 17:13.1): the chime comes with the hold after it
    assert near(replays.REPLAYS["over_speed"]("bigdrop_ac_1707"), "17:09.7", "in 30")

  def test_36_in_a_25_chimes_again_with_the_low_limit_cap(self):
    # b2 46:23.4, the driver braked hard: 36 in a 25 while following at the street offset +11. 1458ee98f put the chime at 11 + 5 = 16 over,
    # so it went silent; the low-limit cap (a34156e85: at most +5 on limits <= 30) makes the follow's offset +5 and the chime 10 over again
    lines = replays.REPLAYS["over_speed"]("overspeed_b2_4623")
    assert len(lines) == 1 and near(lines, "46:23.4", "36 mph in 25")


if __name__ == "__main__":
  unittest.main()
