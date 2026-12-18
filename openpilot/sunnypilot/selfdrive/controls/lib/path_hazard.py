"""
A person (or another slow mover) the radar sees walking into the car's path: the path-hazard chime.

The radar's tracks are moved to the ground with the car's own motion (vEgo, yawRate: pass vEgo x -controlsState.curvature, this car's
carState.yawRate is zero), and a track whose ground position over the last HIST_S runs as a straight line at walking-to-jogging pace
(MOVER_V) is a mover. Parked cars, poles and the kerb stand still on the ground; the cars the cross-traffic chime is for move faster.
The movers go through the lane rule (pedestrian/lane_rule.LaneRule), crossing ones only inside the corridor.
"""
import math
from collections import defaultdict, deque
from dataclasses import dataclass

import numpy as np

from openpilot.sunnypilot.selfdrive.pedestrian.lane_rule import LaneRule, Path, Person

HIST_S = 1.0  # s of a track's ground positions the fit uses
HIST_MIN_PTS = 12  # radarTracks at 20 Hz: 0.6 s
MAX_RESIDUAL_M = 0.4  # m: one object moving steadily, not a cluster of returns
MAX_STILL = 0.5  # share of frames a track may keep its position: a parked object's points step, a walker glides
MOVER_V = (0.7, 4.0)  # m/s over the ground: a walk (1.4) to a jog or a slow bike
TRACK_D = (2.0, 40.0)  # m ahead
TRACK_Y = 8.0  # m sideways


@dataclass(frozen=True)
class Mover:
  track_id: int
  d_rel: float
  y_rel: float  # m, + left
  v_lon: float  # m/s over the ground, + ahead (car frame)
  v_lat: float  # m/s over the ground, + left


class MoverTracker:
  """The radar's tracks on the ground (the car's odometry), and the movers among them."""

  def __init__(self):
    self.hist: dict[int, deque] = defaultdict(deque)
    self.x = self.y = self.psi = 0.0
    self.t: float | None = None

  def reset(self) -> None:
    self.hist.clear()
    self.t = None

  def odometry(self, t: float, v: float, yaw_rate: float) -> None:
    if self.t is not None:
      dt = min(max(t - self.t, 0.0), 0.2)
      self.x += v * math.cos(self.psi) * dt
      self.y += v * math.sin(self.psi) * dt
      self.psi += yaw_rate * dt
    self.t = t

  def update(self, t: float, points) -> list[Mover]:
    """points: radarTracks points (trackId, dRel, yRel). The movers in this frame, in the car frame."""
    c, s = math.cos(self.psi), math.sin(self.psi)
    out = []
    seen = set()
    for p in points:
      seen.add(p.trackId)
      h = self.hist[p.trackId]
      h.append((t, self.x + p.dRel * c - p.yRel * s, self.y + p.dRel * s + p.yRel * c))
      while h and t - h[0][0] > HIST_S:
        h.popleft()
      if len(h) < HIST_MIN_PTS or not (TRACK_D[0] <= p.dRel <= TRACK_D[1]) or abs(p.yRel) > TRACK_Y:
        continue
      ts, xs, ys = (np.array(a) for a in zip(*h, strict=True))
      tt = ts - ts[0]
      ax, bx = np.polyfit(tt, xs, 1)
      ay, by = np.polyfit(tt, ys, 1)
      if max(np.max(np.abs(xs - (ax * tt + bx))), np.max(np.abs(ys - (ay * tt + by)))) > MAX_RESIDUAL_M:
        continue
      if not (MOVER_V[0] <= math.hypot(ax, ay) <= MOVER_V[1]):
        continue
      if np.mean((np.diff(xs) == 0.0) & (np.diff(ys) == 0.0)) > MAX_STILL:
        continue
      out.append(Mover(int(p.trackId), float(p.dRel), float(p.yRel), ax * c + ay * s, -ax * s + ay * c))
    for k in [k for k in self.hist if k not in seen]:
      del self.hist[k]
    return out


class PathHazard:
  def __init__(self):
    self.tracker = MoverTracker()
    self.rule = LaneRule(crossing_only=True)
    self.movers: list[Mover] = []  # the last radar frame's movers

  @property
  def alert(self) -> bool:
    return self.rule.alert

  def update(self, t: float, CS, radar_t: float | None, points, path: Path | None = None) -> None:
    """t: this frame (s); radar_t, points: a new radarTracks message, or None; path: openpilot's planned path, straight when None."""
    self.rule.alert = False
    self.tracker.odometry(t, CS.vEgo, CS.yawRate)
    if radar_t is None:
      return
    self.movers = self.tracker.update(radar_t, points)
    people = [Person(m.track_id, m.d_rel, m.y_rel, m.v_lat) for m in self.movers]
    self.rule.update(radar_t, CS.vEgo, CS.aEgo, path or Path.straight(), people)
