"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.stop_sign_stop import NEAR_M, NEW_SIGN_M, StopSignStop


class TestStopSignStop(OpenpilotTestCase):
  def test_a_crawl_at_the_sign_is_held_until_the_car_stops(self):
    s = StopSignStop()
    assert not s.update(8.0, NEAR_M - 5.0)  # still slowing at speed: the model's own stop
    assert s.update(2.2, NEAR_M - 6.0)  # crawling near the line without a stop
    assert not s.update(0.1, NEAR_M - 7.0)  # stopped
    assert not s.update(2.0, NEAR_M - 8.0)  # moving off after the stop

  def test_a_stop_counts_once_per_sign(self):
    s = StopSignStop()
    s.update(0.1, 5.0)
    assert not s.update(2.0, 4.0)
    assert s.update(2.0, 5.0 + NEW_SIGN_M + 1.0)  # the next sign's line, close behind this one

  def test_no_sign_or_far_from_it_never_holds(self):
    s = StopSignStop()
    assert not s.update(2.0, None)
    assert not s.update(2.0, NEAR_M + 5.0)
