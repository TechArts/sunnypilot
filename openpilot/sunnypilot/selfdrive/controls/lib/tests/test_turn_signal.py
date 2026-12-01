from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, TURN_STEER_ANGLE_DEG


def cs(mph, left=False, right=False, angle=0.0, torque=0.0):
  return SimpleNamespace(vEgo=mph * CV.MPH_TO_MS, leftBlinker=left, rightBlinker=right, steeringAngleDeg=angle, steeringTorque=torque,
                         steeringPressed=torque != 0.0, leftBlindspot=False, rightBlindspot=False, brakePressed=False)


def run(dh, states, lateral_active=True):
  for s in states:
    dh.update(s, lateral_active(s) if callable(lateral_active) else lateral_active, 0.0)
  return dh.lane_change_state


def below_20_paused(s):
  # the driver's blinker-pause setting: no lateral below 20 mph with a blinker on
  return not ((s.leftBlinker or s.rightBlinker) and s.vEgo < 20 * CV.MPH_TO_MS)


class TestTurnSignal(OpenpilotTestCase):
  def test_turn_from_a_stop_starts_no_lane_change(self):
    # route ce 3:05-3:12: left blinker on at 1.8 mph, left turn, past 20 mph with the hand still turning the wheel left
    dh = DesireHelper()
    turn = [cs(2, left=True)] * 20 + [cs(10, left=True, angle=170, torque=300)] * 20 + [cs(21, left=True, angle=40, torque=270)] * 40
    assert run(dh, turn, below_20_paused) == LaneChangeState.off

  def test_turn_past_the_angle_cancels_and_stays_off(self):
    dh = DesireHelper()
    assert run(dh, [cs(30, right=True)] * 2) == LaneChangeState.preLaneChange
    assert run(dh, [cs(25, right=True, angle=-(TURN_STEER_ANGLE_DEG + 10))] * 5) == LaneChangeState.off
    assert run(dh, [cs(25, right=True, angle=-5, torque=-300)] * 20) == LaneChangeState.off

  def test_lane_change_at_speed_still_works(self):
    dh = DesireHelper()
    run(dh, [cs(35)] * 2)
    assert run(dh, [cs(35, left=True)] * 2) == LaneChangeState.preLaneChange
    assert run(dh, [cs(35, left=True, angle=3, torque=250)] * 2) == LaneChangeState.laneChangeStarting

  def test_a_new_blinker_after_the_turn_changes_lanes(self):
    dh = DesireHelper()
    run(dh, [cs(2, left=True)] * 10 + [cs(25, left=True, angle=30, torque=250)] * 10, below_20_paused)
    assert dh.lane_change_state == LaneChangeState.off
    run(dh, [cs(30)] * 2)
    assert run(dh, [cs(30, left=True)] * 2 + [cs(30, left=True, angle=3, torque=250)] * 2) == LaneChangeState.laneChangeStarting
