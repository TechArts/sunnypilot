"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The lane rule: when a person is a danger. Both person alarms (the radar's movers, the camera's people) feed it the people they see in the
car frame (m ahead, m to the left) and it chimes when
  - the person is in the car's way while the car is at their spot: the time they are inside the corridor (LANE_HALF of openpilot's planned
    path at their range: now, or from their closing speed on it) overlaps the time the car occupies their range (from PRE_S before its
    front reaches them until its rear passes, at the current deceleration; for good when it would stop over them); and
  - the car would not stop short of them: the stop point at the current braking (v^2 / 2b) is not STOP_MARGIN short of the person. Braking
    for a light with a person past the stop line still chimes (138 2:01, driver 2026-12-17); and
  - stopping STOP_MARGIN short of them takes a firm stop (MIN_NEED): a walker 9 m ahead of a car crawling through a parking lot isn't.
A closing speed is the slope of the person's distance from the path over ENTER_S; from the camera every one of the last ENTER_MIN_N frames
must be closer as well (box-height range noise), the radar's movers are steady already. They enter the corridor at that speed and leave it
at no more than EXIT_V: a noisy fast closing must not have them past the car before it arrives (138 2:01.7).
The planned path is the model's, not the car's current arc: the car's own yaw rate is zero in this car's logs, and the path sees a turn
coming before the wheel does.
"""
import math
from collections import defaultdict, deque
from dataclasses import dataclass

import numpy as np

LANE_HALF = 1.4  # m from the planned path: half the car (0.95) and a margin
ENTER_MAX = 6.0  # m from the path: a walker crossing from the far side of the road (138 2:01: 4-5 m)
ENTER_M = 0.3  # m a person must have closed on the path over their history
ENTER_MIN_N = 2  # camera frames, each closer: one frame is range noise; three at 4 fps miss 138 2:01.7
ENTER_S = 1.0  # s of a person's history the closing is measured over
WALK_MAX = 2.5  # m/s sideways: a faster closing is range noise
EXIT_V = 1.4  # m/s: the most a person is assumed to walk on out of the corridor
CROSS_MIN = 0.5  # m/s sideways a radar mover must be crossing at to count inside the corridor: a slower one in the lane is a car ahead
HORIZON_S = 3.5  # s until the car's front reaches the person: later it isn't a danger yet
PRE_S = 0.5  # s before the car's front reaches a person's range they count as in its way
CAR_LEN = 4.7  # m
STOP_MARGIN = 2.0  # m short of the person the car's stop point must be for the driver to count as stopping
MIN_BRAKE = 0.3  # m/s^2 of deceleration below which the car isn't stopping
MIN_NEED = 1.5  # m/s^2 to stop STOP_MARGIN short of the person: less is an ordinary stop
MIN_SPEED = 2.0  # m/s: below it the car stops in a car length
MIN_D = 1.0  # m ahead
REARM_S = 3.0  # s with no danger before it chimes again


@dataclass(frozen=True)
class Person:
  track_id: int
  d: float  # m ahead
  y: float  # m, + left
  v_lat: float | None = None  # m/s over the ground, + left; None when the source doesn't measure it (the camera)


class Path:
  """openpilot's planned path: lateral position (+ left) at each distance ahead."""

  def __init__(self, xs, ys_left):
    self.xs = np.asarray(xs, dtype=float)
    self.ys = np.asarray(ys_left, dtype=float)

  @classmethod
  def from_model(cls, position) -> 'Path':
    """modelV2.position: device frame, y to the right."""
    return cls(position.x, -np.asarray(position.y))

  @classmethod
  def straight(cls) -> 'Path':
    return cls([0.0, 200.0], [0.0, 0.0])

  def offset(self, d: float, y: float) -> float:
    """m a point (d ahead, y left) is left of the path at its range."""
    return y - float(np.interp(d, self.xs, self.ys))


def stop_point(v: float, a_ego: float) -> float:
  """m ahead the car stops at its current deceleration; inf when it isn't braking."""
  b = max(-a_ego, 0.0)
  return math.inf if b < MIN_BRAKE else v * v / (2.0 * b)


def time_to(s: float, v: float, a_ego: float) -> float:
  """s until the car has covered s m at its current speed and deceleration; inf when it stops first."""
  b = max(-a_ego, 0.0)
  if b < MIN_BRAKE:
    return s / v
  disc = v * v - 2.0 * b * s
  return math.inf if disc < 0.0 else (v - math.sqrt(disc)) / b


@dataclass(frozen=True)
class Danger:
  person: Person
  lat: float  # m from the path
  kind: str  # 'in_lane' or 'entering'
  arrive_s: float  # s until the car's front reaches the person's range
  stop_m: float
  closing: float  # m/s toward the path (0: standing)


class LaneRule:
  def __init__(self, crossing_only: bool = False):
    """crossing_only: the radar's movers. A person inside the corridor counts only while crossing it (CROSS_MIN): a slow mover in the lane
    is a car ahead; their closing needn't close every frame: the mover filter has kept them steady."""
    self.crossing_only = crossing_only
    self.hist: dict[int, deque] = defaultdict(deque)  # track id -> (t, offset from the path)
    self.danger: Danger | None = None  # this frame: the soonest danger
    self.alert = False  # this frame: the chime sounds
    self._last_danger_t = -1e3

  def _closing(self, h: deque) -> float:
    """m/s the person is closing on the path (toward it, at most WALK_MAX); 0 when not clearly closing."""
    if len(h) <= ENTER_MIN_N:
      return 0.0
    ts = np.array([x[0] for x in h])
    side = np.array([abs(x[1]) for x in h])
    if ts[-1] - ts[0] <= 0.0 or side[0] - side[-1] < ENTER_M:
      return 0.0
    if not self.crossing_only and np.any(np.diff(side[-(ENTER_MIN_N + 1):]) > 0.0):
      return 0.0
    return float(min(max(-np.polyfit(ts - ts[0], side, 1)[0], 0.0), WALK_MAX))

  def _in_way(self, p: Person, lat: float, closing: float) -> tuple[str, float, float] | None:
    """(kind, s from now the person is inside the corridor from, until), or None when they never are."""
    if abs(lat) <= LANE_HALF:
      if not self.crossing_only:
        return 'in_lane', 0.0, math.inf
      if p.v_lat is None or abs(p.v_lat) < CROSS_MIN:
        return None
      exit_m = LANE_HALF - math.copysign(1.0, p.v_lat) * lat  # to the far edge, the way they walk
      return 'in_lane', 0.0, exit_m / min(abs(p.v_lat), EXIT_V)
    if closing <= 0.0 or abs(lat) > ENTER_MAX:
      return None
    return 'entering', (abs(lat) - LANE_HALF) / closing, (abs(lat) + LANE_HALF) / min(closing, EXIT_V)

  def update(self, t: float, v: float, a_ego: float, path: Path, people: list[Person]) -> None:
    self.alert, self.danger = False, None
    seen = set()
    for p in people:
      seen.add(p.track_id)
      lat = path.offset(p.d, p.y)
      h = self.hist[p.track_id]
      h.append((t, lat))
      while h and t - h[0][0] > ENTER_S:
        h.popleft()
      if v < MIN_SPEED or p.d < MIN_D:
        continue
      stop_m = stop_point(v, a_ego)
      if stop_m + STOP_MARGIN <= p.d or v * v / (2.0 * max(p.d - STOP_MARGIN, 0.1)) < MIN_NEED:
        continue
      arrive_s = min(time_to(p.d, v, a_ego), v / max(-a_ego, MIN_BRAKE))  # stopping within the margin: at the stop
      if arrive_s > HORIZON_S:
        continue
      closing = self._closing(h)
      way = self._in_way(p, lat, closing)
      if way is None:
        continue
      kind, t_in, t_out = way
      car_from, car_until = arrive_s - PRE_S, time_to(p.d + CAR_LEN, v, a_ego)
      if t_in > min(car_until, HORIZON_S) or t_out < car_from:
        continue
      if self.danger is None or arrive_s < self.danger.arrive_s:
        self.danger = Danger(p, lat, kind, arrive_s, stop_m, closing)
    for k in [k for k in self.hist if k not in seen]:
      h = self.hist[k]
      while h and t - h[0][0] > ENTER_S:
        h.popleft()
      if not h:
        del self.hist[k]
    if self.danger is not None:
      if t - self._last_danger_t > REARM_S:
        self.alert = True
      self._last_danger_t = t
