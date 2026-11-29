"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The speed-limit follow alerts read the limit (m/s, shown in the driver's unit) and the follow's own offset (carStateSP.speedLimitFollowOffset,
already in the driver's unit), never the set speed: the planner raises the event up to 50 ms late, when carState can already show cruise off.
"""
from openpilot.cereal import messaging
from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.selfdrived.events import speed_limit_follow_alert, speed_limit_school_zone_alert
from openpilot.selfdrive.test.gv70_fixtures import replays
from openpilot.selfdrive.test.gv70_fixtures.testing import events, needs_fixtures

V_CRUISE_UNSET = 255  # km/h: carState.vCruiseCluster with cruise off


def _inputs(limit_mph, offset, set_kph=V_CRUISE_UNSET):
  lp = messaging.new_message('longitudinalPlanSP')
  lp.longitudinalPlanSP.speedLimit.resolver.speedLimitLast = limit_mph * CV.MPH_TO_MS
  cs_sp = messaging.new_message('carStateSP')
  cs_sp.carStateSP.speedLimitFollowOffset = offset
  cs = messaging.new_message('carState')
  cs.carState.vCruiseCluster = set_kph
  return cs.carState.as_reader(), {'longitudinalPlanSP': lp.longitudinalPlanSP.as_reader(), 'carStateSP': cs_sp.carStateSP.as_reader()}


def test_follow_alert_shows_the_offset_in_mph():
  cs, sm = _inputs(40, 5, 45 * CV.MPH_TO_KPH)
  assert speed_limit_follow_alert(None, cs, sm, False, 0, None).alert_text_1 == "Following the speed limit +5 mph"


def test_follow_alert_uses_the_follows_offset_with_cruise_shown_off():
  # route ab 75.605 s: the alert came after carState showed cruise off (vCruiseCluster 255 km/h = 158 mph) and read "+118 mph"
  cs, sm = _inputs(40, 5)
  assert speed_limit_follow_alert(None, cs, sm, False, 0, None).alert_text_1 == "Following the speed limit +5 mph"


def test_follow_alert_negative_offset():
  cs, sm = _inputs(25, -3)
  assert speed_limit_follow_alert(None, cs, sm, False, 0, None).alert_text_1 == "Following the speed limit -3 mph"


def test_follow_alert_in_kph():
  cs, sm = _inputs(40, 8)
  assert speed_limit_follow_alert(None, cs, sm, True, 0, None).alert_text_1 == "Following the speed limit +8 km/h"


def test_follow_alert_without_a_limit():
  cs, sm = _inputs(0, 5)
  assert speed_limit_follow_alert(None, cs, sm, False, 0, None).alert_text_1 == "Following the speed limit (none known yet)"


def test_school_zone_alert():
  cs, sm = _inputs(25, 0)
  a = speed_limit_school_zone_alert(None, cs, sm, False, 0, None)
  assert (a.alert_text_1, a.alert_text_2) == ("School zone 25 mph", "Press SET- to slow down")


FOLLOW_FIXTURES = ["mainlong_ab_0115", "mainlong_ab_0543", "mainlong_b2_1726", "mainlong_b3_0322", "mainlong_b5_0256", "sloffset_b2_2212"]


def _alert_offsets(name):
  return [int(rest.split()[-2]) for _, rest in events(replays.REPLAYS["follow_alert"](name))
          if rest.startswith(("Following the speed limit +", "Following the speed limit -"))]


@needs_fixtures
class TestFollowAlertRecorded:
  """The follow alert on the recorded engages (research/test-fixtures-and-tests-2026-11-28.md test 7): the replayed card (VCruiseHelper +
  SpeedLimitFollow) publishes the offset, the planner raises the event, the alert text reads it."""

  def test_alert_shows_the_follows_offset_not_the_cruise_off_set_speed(self):
    # ab 1:15.6 and 5:47.8: the logged alerts read "+118 mph" / "+133 mph", the set speed after cruise went off 50 ms earlier (aa4648131)
    assert _alert_offsets("mainlong_ab_0115") == [5]
    assert _alert_offsets("mainlong_ab_0543") == [0]

  def test_alert_never_over_30(self):
    for name in FOLLOW_FIXTURES:
      assert all(abs(n) <= 30 for n in _alert_offsets(name)), name

  def test_alert_offset_is_the_published_offset(self):
    for name in FOLLOW_FIXTURES:
      follow = [(t, int(rest.split()[1])) for t, rest in events(replays.REPLAYS["follow"](name)) if rest.split()[1] != "off"]
      for t, rest in events(replays.REPLAYS["follow_alert"](name)):
        if rest.startswith("Following the speed limit") and "none known" not in rest:
          published = [n for ft, n in follow if ft <= t][-1]
          assert int(rest.split()[-2]) == published, (name, t, rest)

  def test_res_and_set_taps_step_the_offset_in_order(self):
    # b2 22:19.7-22:21.5: RES+ x3, SET- x1 with 3 mph steps (CustomAccShortPressIncrement 3 on that drive)
    assert _alert_offsets("sloffset_b2_2212") == [5, 8, 11, 14, 11]
