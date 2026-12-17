"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The speed-limit follow alerts read the limit (m/s, shown in the driver's unit) and the follow's own offset (carStateSP.speedLimitFollowOffset,
already in the driver's unit), never the set speed: the planner raises the event up to 50 ms late, when carState can already show cruise off.
"""
from types import SimpleNamespace
from typing import cast

from openpilot.cereal import custom, messaging
from openpilot.common.constants import CV
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import V_CRUISE_UNSET
from openpilot.selfdrive.test.longitudinal_maneuvers.harness import gv70_planner
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.selfdrived.events import speed_limit_follow_alert

SP_EventName = custom.OnroadEventSP.EventName


def _alert_text(limit_mph, offset, metric):
  lp = messaging.new_message('longitudinalPlanSP')
  lp.longitudinalPlanSP.speedLimit.resolver.speedLimitLast = limit_mph * CV.MPH_TO_MS
  cs_sp = messaging.new_message('carStateSP')
  cs_sp.carStateSP.speedLimitFollowOffset = offset
  cs = messaging.new_message('carState')
  cs.carState.vCruiseCluster = V_CRUISE_UNSET  # cruise shown off: the alert must not read the set speed
  sm = {'longitudinalPlanSP': lp.longitudinalPlanSP.as_reader(), 'carStateSP': cs_sp.carStateSP.as_reader()}
  return speed_limit_follow_alert(None, cs.carState.as_reader(), sm, metric, 0, None).alert_text_1


class TestSpeedLimitFollowAlert(OpenpilotTestCase):
  @parameterized.expand([
    ("mph", 40, 5, False, "Following the speed limit +5 mph"),
    ("negative_offset", 25, -3, False, "Following the speed limit -3 mph"),
    ("kph", 40, 8, True, "Following the speed limit +8 km/h"),
    ("no_limit", 0, 5, False, "Following the speed limit (none known yet)"),
  ])
  def test_follow_alert_text(self, _name, limit_mph, offset, metric, expected):
    assert _alert_text(limit_mph, offset, metric) == expected


class TestPlannerFollowAlert(OpenpilotTestCase):
  def test_planner_raises_the_follow_alert(self):
    """The planner hooks SpeedLimitFollowAlert to carStateSP and carControl and adds speedLimitFollowActive."""
    lp = gv70_planner()
    for helper in (lp.e2e_alerts_helper, lp.red_light_alert_helper, lp.stop_cue_helper, lp.over_speed_alert_helper):
      helper.update = lambda *args, **kwargs: None
    cs_sp = custom.CarStateSP.new_message(speedLimitFollow=True, speedLimitFollowOffset=5.0)
    sm = cast(messaging.SubMaster, {'carStateSP': cs_sp, 'carControl': SimpleNamespace(enabled=True)})
    LongitudinalPlannerSP.update(lp, sm)
    assert SP_EventName.speedLimitFollowActive in lp.events_sp.names
    LongitudinalPlannerSP.update(lp, sm)
    assert SP_EventName.speedLimitFollowActive not in lp.events_sp.names  # once per change, not every frame
