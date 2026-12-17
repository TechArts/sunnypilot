from functools import cache
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper, LaneChangeState, LANE_CHANGE_TIME_MAX, TURN_STEER_ANGLE_DEG
from openpilot.sunnypilot.selfdrive.controls.lib.auto_lane_change import AutoLaneChangeMode
from openpilot.sunnypilot.selfdrive.controls.lib.blinker_pause_lateral import BlinkerPauseLateral


def cs(mph, left=False, right=False, angle=0.0, torque=0.0):
  return SimpleNamespace(vEgo=mph * CV.MPH_TO_MS, leftBlinker=left, rightBlinker=right, steeringAngleDeg=angle, steeringTorque=torque,
                         steeringPressed=torque != 0.0, leftBlindspot=False, rightBlindspot=False, brakePressed=False)


def nudgeless():
  # the driver's setting: auto lane change after one second, no nudge
  dh = DesireHelper()
  dh.alc.update_params = lambda: None
  dh.alc.lane_change_set_timer = AutoLaneChangeMode.ONE_SECOND
  return dh


def run(dh, states, lateral_active=True, lane_change_prob=0.0):
  for s in states:
    dh.update(s, lateral_active(s, dh) if callable(lateral_active) else lateral_active, lane_change_prob)
  return dh.lane_change_state


@cache
def blinker_pause():
  # the driver's blinker-pause setting: no lateral below 20 mph with a blinker on, re-engage delay 0
  bpl = BlinkerPauseLateral()
  bpl.enabled, bpl.is_metric, bpl.min_speed, bpl.reengage_delay = True, False, 20, 0
  return bpl


def below_20_paused(s, dh):
  # controlsd's lateral: the blinker pause, given the lane-change state modeld last published
  return not blinker_pause().update(s, dh.lane_change_state == LaneChangeState.laneChangeStarting)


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

  def test_turn_from_a_stop_nudgeless(self):
    dh = nudgeless()
    turn = [cs(2, left=True)] * 20 + [cs(10, left=True, angle=170)] * 20 + [cs(21, left=True, angle=40)] * 40
    assert run(dh, turn, below_20_paused) == LaneChangeState.off

  def test_nudgeless_lane_change_at_speed(self):
    dh = nudgeless()
    run(dh, [cs(35)] * 2)
    assert run(dh, [cs(35, left=True)] * 25) == LaneChangeState.laneChangeStarting  # after the one-second wait, no nudge

  def test_slowing_below_20_with_the_blinker_on_needs_a_new_blinker(self):
    # in traffic: blinker held while the car drops below 20 mph and speeds up again: like a turn, it needs the blinker off and on again
    dh = DesireHelper()
    run(dh, [cs(25)] * 2)
    states = [cs(25, left=True)] * 2 + [cs(15, left=True)] * 10 + [cs(25, left=True, angle=3, torque=250)] * 10
    assert run(dh, states, below_20_paused) == LaneChangeState.off
    run(dh, [cs(25)] * 2)
    assert run(dh, [cs(25, left=True)] * 2 + [cs(25, left=True, angle=3, torque=250)] * 2) == LaneChangeState.laneChangeStarting

  def test_wheel_past_the_angle_during_the_lane_change_ends_off(self):
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(30, left=True)] * 2 + [cs(30, left=True, angle=3, torque=250)] * 2)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    seen = set()
    for _ in range(40):
      dh.update(cs(25, left=True, angle=TURN_STEER_ANGLE_DEG + 20), True, 0.0)
      seen.add(dh.lane_change_state)
    assert dh.lane_change_state == LaneChangeState.off
    assert LaneChangeState.preLaneChange not in seen

  def test_one_lane_change_per_blinker(self):
    # route d2 5:38-5:44.7: lane change, blinker held into a right turn at 21 mph, the turn's torque read as a nudge for a second change
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(30, right=True)] * 2 + [cs(30, right=True, angle=-3, torque=-250)] * 2)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    run(dh, [cs(30, right=True)] * 10)  # lane_change_prob 0: the change has finished
    assert dh.lane_change_state == LaneChangeState.off
    assert run(dh, [cs(21, right=True, angle=-60, torque=-600)] * 30) == LaneChangeState.off
    run(dh, [cs(30)] * 2)
    assert run(dh, [cs(30, right=True)] * 2 + [cs(30, right=True, angle=-3, torque=-250)] * 2) == LaneChangeState.laneChangeStarting

  def test_one_lane_change_per_blinker_nudgeless(self):
    dh = nudgeless()
    run(dh, [cs(35)] * 2)
    assert run(dh, [cs(35, left=True)] * 25) == LaneChangeState.laneChangeStarting
    assert run(dh, [cs(35, left=True)] * 60) == LaneChangeState.off  # held blinker: no second automatic change

  def test_one_lane_change_per_blinker_lateral_resumes(self):
    # lateral drops after the change and comes back with the blinker still held: the blinker stays spent
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(30, right=True)] * 2 + [cs(30, right=True, angle=-3, torque=-250)] * 2)
    run(dh, [cs(30, right=True)] * 10)
    run(dh, [cs(30, right=True)] * 5, lateral_active=False)
    assert run(dh, [cs(30, right=True)] * 2 + [cs(30, right=True, angle=-3, torque=-250)] * 4) == LaneChangeState.off

  def test_lane_change_slowing_below_20_is_finished(self):
    # route 137 4:12.9-4:16.2: left lane change into a turn pocket at 28 mph, slowing to 20 mph with the blinker on mid-change: the pause
    # dropped lateral and the change ended half done. It finishes now; then the pause hands the pocket to the driver, the blinker spent
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(28, left=True)] * 2 + [cs(28, left=True, angle=3, torque=250)] * 2, below_20_paused, 1.0)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    assert run(dh, [cs(15, left=True)] * 20, below_20_paused, 1.0) == LaneChangeState.laneChangeStarting
    assert run(dh, [cs(15, left=True)], below_20_paused, 0.0) == LaneChangeState.off  # the model's change is done
    assert not below_20_paused(cs(15, left=True), dh)
    assert run(dh, [cs(15, left=True, angle=3, torque=250)] * 10, below_20_paused, 1.0) == LaneChangeState.off

  def test_lane_change_below_20_ends_at_the_time_limit(self):
    # a change the model never reports done keeps lateral below 20 mph for at most LANE_CHANGE_TIME_MAX
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(28, left=True)] * 2 + [cs(28, left=True, angle=3, torque=250)] * 2, below_20_paused, 1.0)
    frames = 0
    while dh.lane_change_state == LaneChangeState.laneChangeStarting and frames < 1000:
      run(dh, [cs(15, left=True)], below_20_paused, 1.0)
      frames += 1
    assert frames * 0.05 <= LANE_CHANGE_TIME_MAX + 0.1
    assert not below_20_paused(cs(15, left=True), dh)

  def test_blinker_switched_during_the_change_is_not_spent(self):
    dh = DesireHelper()
    run(dh, [cs(30)] * 2 + [cs(30, left=True)] * 2 + [cs(30, left=True, angle=3, torque=250)] * 2)
    assert dh.lane_change_state == LaneChangeState.laneChangeStarting
    run(dh, [cs(30, left=True, right=True)] * 3 + [cs(30, right=True)] * 10)
    assert dh.lane_change_state == LaneChangeState.preLaneChange
    assert run(dh, [cs(30, right=True, angle=-3, torque=-250)] * 2) == LaneChangeState.laneChangeStarting
