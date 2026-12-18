from types import SimpleNamespace

from openpilot.sunnypilot.selfdrive.pedestrian.person_hazard import PERSON_H, ROAD, PersonHazard

DT_CS = 0.01
FRAME_DT = 0.2


def box_at(d: float, y: float, score: float = 0.8):
  """A person box (full-res px) for a person d m ahead, y m to the left."""
  h = ROAD.focal * PERSON_H / d
  cx = ROAD.width / 2 - y * ROAD.focal / d
  return (cx - 0.2 * h, 500.0, cx + 0.2 * h, 500.0 + h, score)


def drive(person, v: float, seconds: float, a_ego: float = 0.0, score: float = 0.8):
  """Drive straight from v at a_ego (down to a stop); person(t) -> (ground x, ground y) or None. True when it chimed."""
  ph = PersonHazard()
  cs = SimpleNamespace(vEgo=v, aEgo=a_ego, yawRate=0.0)
  chimed, next_frame, t, car_x = False, 0.0, 0.0, 0.0
  while t < seconds:
    if t >= next_frame:
      p = person(t)
      ph.update(t, cs, [] if p is None or p[0] - car_x <= 0.5 else [box_at(p[0] - car_x, p[1], score)])
      next_frame += FRAME_DT
    else:
      ph.update(t, cs, None)
    chimed |= ph.alert
    car_x += cs.vEgo * DT_CS
    cs.vEgo = max(cs.vEgo + a_ego * DT_CS, 0.0)
    t = round(t + DT_CS, 4)
  return chimed


class TestPersonHazard:
  def test_walker_stepping_into_the_path_chimes(self):
    # 25 mph, a person 30 m ahead on the left kerb walking right at 1.4 m/s: in the lane in ~2 s
    assert drive(lambda t: (30.0, 3.5 - 1.4 * t), 11.0, seconds=2.0)

  def test_person_on_the_sidewalk_is_quiet(self):
    assert not drive(lambda t: (30.0, 4.5), 11.0, seconds=2.5)

  def test_driver_stopping_short_is_quiet(self):
    # -4 m/s^2 from 25 mph stops in 15 m, well short of the walker 30 m ahead
    assert not drive(lambda t: (30.0, 3.5 - 1.4 * t), 11.0, seconds=2.0, a_ego=-4.0)

  def test_braking_that_would_not_stop_short_chimes(self):
    # 138 2:00: 16 mph slowing at 0.6 m/s^2 for the light, a walker crossing 12 m ahead; at that braking the car stops 41 m on
    assert drive(lambda t: (12.0, 3.0 - 1.4 * t), 7.0, seconds=1.5, a_ego=-0.6)

  def test_person_standing_in_the_lane_chimes(self):
    assert drive(lambda t: (25.0, 0.3), 11.0, seconds=1.5)

  def test_low_scores_never_confirm(self):
    assert not drive(lambda t: (30.0, 3.5 - 1.4 * t), 11.0, seconds=2.0, score=0.3)

  def test_slow_car_is_quiet(self):
    # 3 mph creeping past a crossing walker: a car length to stop
    assert not drive(lambda t: (6.0, 2.0 - 1.4 * t), 1.5, seconds=2.0)
