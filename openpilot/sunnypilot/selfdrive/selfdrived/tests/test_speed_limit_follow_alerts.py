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
