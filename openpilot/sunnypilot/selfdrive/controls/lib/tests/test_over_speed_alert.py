"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace
from typing import cast
from unittest import mock

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.cereal import messaging
from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import OverSpeedAlert, OverSpeedAlertHelper, over_speed, over_speed_margin_ms
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, OverSpeed

CFG = DEFAULT_PROFILE.over_speed

LIMIT = 35 * CV.MPH_TO_MS
HOLD = round(CFG.hold_s / DT_MDL)
REARM = round(CFG.rearm_clear_s / DT_MDL)


def run(alert, frames, v_mph, limit=LIMIT, margin=10, metric=False, a_ego=0.):
  return [alert.step(v_mph * CV.MPH_TO_MS, limit, margin, metric, a_ego) for _ in range(frames)]


def sm_of(mph, follow=False, offset=0, set_mph=None, long=False, gas=False, a_ego=0.):
  v_cruise = 255. if set_mph is None else set_mph * CV.MPH_TO_KPH
  return cast(messaging.SubMaster, {'carState': SimpleNamespace(vEgo=mph * CV.MPH_TO_MS, aEgo=a_ego, vCruise=v_cruise, gasPressed=gas),
                                    'carStateSP': SimpleNamespace(speedLimitFollow=follow, speedLimitFollowOffset=float(offset)),
                                    'carControl': SimpleNamespace(enabled=long, longActive=long)})


def helper_with(margin: int, cfg: OverSpeed | None = None, metric: bool = False) -> OverSpeedAlertHelper:
  """The helper on this test's own Params (OpenpilotTestCase isolates them): SpeedLimitOverSpeedAlert margin, IsMetric."""
  params = Params()
  params.put("SpeedLimitOverSpeedAlert", margin, block=True)
  params.put_bool("IsMetric", metric, block=True)
  return OverSpeedAlertHelper(cfg or OverSpeed())


class TestRampDrop(OpenpilotTestCase):
  """Exit ramps (f5 54:01, ff 40:08, f9 42:51): the limit drops >= 10 mph and the driver is already braking for it, so the hold waits;
  a real over-speed still chimes (f6 26:55 / 27:31 had no such drop)."""
  GRACE = round(15. / DT_MDL)
  HIGH = 55 * CV.MPH_TO_MS

  def dropped(self):
    a = OverSpeedAlert()
    self.assertFalse(any(run(a, 10, 50, limit=self.HIGH)))
    return a

  def test_no_chime_while_braking_after_a_big_drop(self):
    a = self.dropped()
    self.assertFalse(any(run(a, self.GRACE - 10, 50, a_ego=-1.0)))

  def test_the_hold_resumes_when_the_driver_stops_slowing(self):
    a = self.dropped()
    self.assertFalse(any(run(a, HOLD // 2, 50, a_ego=-1.0)))
    out = run(a, HOLD + 5, 50, a_ego=-0.2)
    self.assertEqual(out.index(True), HOLD - 1)

  def test_the_pause_ends_after_the_grace_period(self):
    a = self.dropped()
    out = run(a, self.GRACE + HOLD, 50, a_ego=-1.0)
    self.assertEqual(sum(out), 1)
    self.assertGreaterEqual(out.index(True), self.GRACE - 10)

  def test_a_drop_across_a_lost_limit_counts(self):
    a = OverSpeedAlert()
    run(a, 10, 50, limit=self.HIGH)
    run(a, 5, 50, limit=0.)
    self.assertFalse(any(run(a, self.GRACE - 20, 50, a_ego=-1.0)))

  def test_a_small_drop_or_no_drop_chimes_as_before(self):
    a = OverSpeedAlert()
    run(a, 10, 50, limit=LIMIT + 5 * CV.MPH_TO_MS)
    self.assertEqual(run(a, HOLD, 50, a_ego=-1.0).index(True), HOLD - 1)
    self.assertEqual(run(OverSpeedAlert(), HOLD, 50, a_ego=-1.0).index(True), HOLD - 1)


class TestOpenpilotSlowing(OpenpilotTestCase):
  """14e 20:28.1: a 65 -> 30 ramp drop, follow set 34, openpilot long slowing at about -0.5 m/s^2 (back and forth across the ramp
  grace's -0.5): no chime while openpilot brings the car down to its set speed; a set speed over the limit, or the gas, still chimes."""
  LIM65, LIM30 = 65 * CV.MPH_TO_MS, 30 * CV.MPH_TO_MS

  def chimes(self, **kw):
    h = helper_with(5)
    events = mock.Mock()
    for _ in range(10):
      h.update(sm_of(49, True, 15, set_mph=80, long=True), self.LIM65, events, self.LIM65)
    for i in range(6 * HOLD):
      mph = max(34., 49 - 15 * i / (6 * HOLD))
      h.update(sm_of(mph, True, 4, a_ego=-0.6 if i % 3 else -0.4, **kw), self.LIM30, events, self.LIM30)
    return events.add.called

  def test_no_chime_while_openpilot_slows_to_its_set_speed(self):
    self.assertFalse(self.chimes(set_mph=34, long=True))

  def test_still_over_after_the_ramp_grace_chimes(self):
    # review R1: a 65 -> 30 exit at -0.5 with set 34 is still over limit + margin when the 15 s grace ends: the chime is bounded, not off
    h = helper_with(5)
    events = mock.Mock()
    for _ in range(10):
      h.update(sm_of(65, True, 15, set_mph=80, long=True), self.LIM65, events, self.LIM65)
    grace = round(15. / DT_MDL)
    fired_at = None
    for i in range(grace + 2 * HOLD):
      mph = 65 - 0.5 * CV.MS_TO_MPH * i * DT_MDL
      h.update(sm_of(mph, True, 4, set_mph=34, long=True, a_ego=-0.5), self.LIM30, events, self.LIM30)
      if fired_at is None and events.add.called:
        fired_at = i
    self.assertIsNotNone(fired_at)
    self.assertGreaterEqual(fired_at, grace)

  def test_a_set_speed_over_the_limit_chimes(self):
    self.assertTrue(self.chimes(set_mph=45, long=True))

  def test_the_gas_or_no_openpilot_long_chimes(self):
    self.assertTrue(self.chimes(set_mph=34, long=True, gas=True))
    self.assertTrue(self.chimes(set_mph=34, long=False))


class TestOverSpeedAlert(OpenpilotTestCase):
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

  def test_limit_change_after_firing_keeps_the_latch_until_rearm(self):
    a = OverSpeedAlert()
    lim36 = 35.5 * CV.MPH_TO_MS
    self.assertTrue(any(run(a, HOLD, 46)))
    self.assertFalse(any(run(a, HOLD + 5, 46, limit=lim36)))  # the limit moves: still latched
    self.assertFalse(any(run(a, REARM - 1, 40, limit=lim36)))
    run(a, 1, 40, limit=lim36)  # re-armed by the clear stretch, not by the change
    self.assertTrue(any(run(a, HOLD, 47, limit=lim36)))

  def test_flapping_limit_chimes_once(self):
    """c3 3:25-3:31 (29a): a lone nav 30 replaced the 35 for 3 s while the car held 44-45 mph; the old latch chimed at 3:27.2 and 3:30.3."""
    a = OverSpeedAlert()
    lim30, lim35 = 30 * CV.MPH_TO_MS, 35 * CV.MPH_TO_MS
    out = run(a, 50, 44.0, limit=lim35)  # under 35 + 10
    out += run(a, round(3.0 / DT_MDL), 44.3, limit=lim30)  # 30: over 40, chimes after the hold
    out += run(a, 2, 44.5, limit=lim35)
    out += run(a, HOLD + 20, 45.4, limit=lim35)  # over 45 for longer than the hold
    out += run(a, 10, 44.3, limit=lim30) + run(a, HOLD + 20, 45.4, limit=lim35)  # 30 -> 35 again
    self.assertEqual(sum(out), 1)

  def test_limit_drop_after_a_chime_chimes_again_after_the_hold(self):
    a = OverSpeedAlert()
    lim45, lim35 = 45 * CV.MPH_TO_MS, 35 * CV.MPH_TO_MS
    self.assertTrue(any(run(a, HOLD, 57, limit=lim45)))
    self.assertFalse(any(run(a, HOLD + 5, 57, limit=lim45)))  # latched
    out = run(a, HOLD + 20, 56, limit=lim35)  # a new, lower road while still over its limit + 10
    self.assertFalse(any(out[:HOLD - 1]))
    self.assertTrue(out[HOLD - 1])
    self.assertEqual(sum(out), 1)

  def test_brief_outage_keeps_the_latch(self):
    a = OverSpeedAlert()
    self.assertTrue(any(run(a, HOLD, 46)))
    run(a, 3, 46, limit=0.)
    self.assertFalse(any(run(a, HOLD + 5, 46)))
    run(a, REARM, 46, limit=0.)  # no limit for the re-arm time counts as clear
    self.assertTrue(any(run(a, HOLD, 46)))

  def test_helper_uses_the_limit_in_force_while_a_lower_one_is_ahead(self):
    helper = helper_with(10)
    lim40, lim25 = 40 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS
    at40, at52 = sm_of(40), sm_of(52)
    # a 25 ahead the vote already slows for: the 40 is in force until its start; 40 mph is fine there
    events = mock.Mock()
    for _ in range(3 * HOLD):
      helper.update(at40, lim40, events, lim40)
    events.add.assert_not_called()
    for _ in range(HOLD):  # the 25 applies now
      helper.update(at40, lim25, events, lim25)
    events.add.assert_called_once()
    # speeding over the 40 during the approach still chimes
    helper = helper_with(10)
    events = mock.Mock()
    for _ in range(HOLD):
      helper.update(at52, lim40, events, lim40)
    events.add.assert_called_once()

  def test_freeway_margin(self):
    lim65, lim54, lim40 = 65 * CV.MPH_TO_MS, 54 * CV.MPH_TO_MS, 40 * CV.MPH_TO_MS
    h = helper_with(10, OverSpeed(freeway_margin_mph=20))
    # a 65 freeway: 20 over; 55 is the class boundary (freeway_min_mph), 54 stays on the street margin; town keeps 10
    self.assertEqual((h.margin_for(lim65), h.margin_for(55 * CV.MPH_TO_MS), h.margin_for(lim54), h.margin_for(lim40)), (20, 20, 10, 10))
    # follow at 80 in a 65 (freeway offset +15): silent; 84 too; 86 chimes
    def chimes(mph):
      events = mock.Mock()
      for _ in range(HOLD):
        h.update(sm_of(mph), lim65, events, lim65)
      return events.add.called
    self.assertFalse(chimes(80))
    self.assertFalse(chimes(84))
    self.assertTrue(chimes(86))
    self.assertEqual(helper_with(10, OverSpeed(freeway_margin_mph=0)).margin_for(lim65), 10)  # 0 = the param's margin
    self.assertEqual(helper_with(0, OverSpeed(freeway_margin_mph=20)).margin_for(lim65), 0)  # the param at 0 keeps the chime off
    km_h = helper_with(10, OverSpeed(freeway_margin_mph=20), metric=True)
    self.assertEqual(km_h.margin_for(90 * CV.KPH_TO_MS), 20)  # km/h display: 90 is the class

  def test_follow_offset_floor(self):
    h = helper_with(10, OverSpeed(freeway_margin_mph=20))
    lim65, lim25 = 65 * CV.MPH_TO_MS, 25 * CV.MPH_TO_MS
    # offset +16 on a freeway (b2): margin max(20, 21) = 21; +13: the freeway 20 stays; street +11 in a 25 (b2 46:23): 16, not 10
    self.assertEqual((h.margin_for(lim65, 16), h.margin_for(lim65, 13), h.margin_for(lim25, 11), h.margin_for(lim25, 0)), (21, 20, 16, 10))
    self.assertEqual(h.margin_for(lim25, None), 10)  # not following: the param
    self.assertEqual(h.margin_for(lim25, -5), 10)  # never below the param
    h.margin = 0
    self.assertEqual(h.margin_for(lim25, 11), 0)  # the param at 0 keeps it off while following
    h.margin = 10

    def chimes(mph, follow, offset=11):
      events = mock.Mock()
      h.alert.reset()
      for _ in range(HOLD):
        h.update(sm_of(mph, follow, offset), lim25, events, lim25)
      return events.add.called
    self.assertFalse(chimes(36, True))  # openpilot's own 25 + 11
    self.assertFalse(chimes(41, True))
    self.assertTrue(chimes(42, True))
    self.assertTrue(chimes(36, False))

  def test_follow_gap_from_the_profile(self):
    lim25 = 25 * CV.MPH_TO_MS
    self.assertEqual(helper_with(10, OverSpeed(follow_gap_mph=10)).margin_for(lim25, 11), 21)
    self.assertEqual(helper_with(10, OverSpeed(follow_gap_mph=0)).margin_for(lim25, 11), 11)  # at the follow's own set speed
    self.assertEqual(helper_with(10, OverSpeed(follow_gap_mph=0)).margin_for(lim25, 3), 10)  # never below the param


if __name__ == "__main__":
  unittest.main()
