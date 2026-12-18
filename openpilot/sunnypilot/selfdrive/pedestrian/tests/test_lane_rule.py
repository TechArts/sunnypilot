import numpy as np

from openpilot.sunnypilot.selfdrive.pedestrian.lane_rule import LaneRule, Path, Person

FRAME_DT = 0.25


def run(rule: LaneRule, frames, v: float = 8.0, a_ego: float = 0.0, path: Path | None = None) -> bool:
  """frames: per frame, the people seen. True when it chimed."""
  chimed = False
  for k, people in enumerate(frames):
    rule.update(k * FRAME_DT, v, a_ego, path or Path.straight(), people)
    chimed |= rule.alert
  return chimed


def walker(d: float, y0: float, v_lat: float, n: int = 6, radar: bool = False):
  return [[Person(1, d, y0 + v_lat * k * FRAME_DT, v_lat if radar else None)] for k in range(n)]


RIGHT_TURN = Path(np.arange(0.0, 40.0, 1.0), -0.02 * np.arange(0.0, 40.0, 1.0) ** 2)  # 4.5 m right at 15 m


class TestLaneRule:
  def test_in_the_path_of_a_turn_chimes(self):
    assert run(LaneRule(), [[Person(1, 15.0, -4.5)]] * 3, path=RIGHT_TURN)

  def test_straight_ahead_of_a_turn_is_quiet(self):
    # standing where the car would be going straight, but the planned path turns right 4.5 m away
    assert not run(LaneRule(), [[Person(1, 15.0, 0.0)]] * 6, path=RIGHT_TURN)

  def test_stop_point_short_of_the_person_is_quiet(self):
    # 10 m/s at -3 m/s^2 stops in 16.7 m: more than STOP_MARGIN short of 20 m
    assert not run(LaneRule(), [[Person(1, 20.0, 0.0)]] * 3, v=10.0, a_ego=-3.0)

  def test_stop_point_past_the_person_chimes(self):
    # -2 m/s^2 stops in 25 m: past the person at 20 m
    assert run(LaneRule(), [[Person(1, 20.0, 0.0)]] * 3, v=10.0, a_ego=-2.0)

  def test_closing_with_range_noise_is_quiet(self):
    # 0.4 m in, 0.3 m out, 0.4 m in: closing overall, not every frame
    ys = [3.0, 2.6, 2.9, 2.5, 2.8, 2.4]
    assert not run(LaneRule(), [[Person(1, 15.0, y)] for y in ys])

  def test_stepping_in_chimes(self):
    assert run(LaneRule(), walker(15.0, 3.0, -1.4))

  def test_walking_away_is_quiet(self):
    assert not run(LaneRule(), walker(15.0, 2.0, 1.4))

  def test_radar_mover_in_the_lane_counts_only_crossing(self):
    # a slow radar mover in the lane is a car ahead; one crossing it is a person
    assert not run(LaneRule(crossing_only=True), [[Person(1, 15.0, 0.2, 0.1)]] * 6)
    assert run(LaneRule(crossing_only=True), walker(15.0, 0.8, -1.2, radar=True))

  def test_crawling_past_a_walker_is_quiet(self):
    # 107 23:33: 6 mph through a parking lot, a person 9 m ahead in the lane: an ordinary stop (0.4 m/s^2)
    assert not run(LaneRule(), [[Person(1, 9.0, -0.7)]] * 4, v=2.8)

  def test_beyond_the_horizon_is_quiet(self):
    # 40 m at 8 m/s: 5 s away
    assert not run(LaneRule(), [[Person(1, 40.0, 0.0)]] * 6)

  def test_rearms_after_a_quiet_spell(self):
    rule = LaneRule()
    danger, quiet = [[Person(1, 15.0, 0.0)]] * 2, [[]] * 2
    chimes = 0
    for k, people in enumerate(danger + quiet + danger + [[]] * 13 + danger):
      rule.update(k * FRAME_DT, 8.0, 0.0, Path.straight(), people)
      chimes += rule.alert
    assert chimes == 2
