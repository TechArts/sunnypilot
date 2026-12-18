"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The camera person chime: the people the road camera sees, through the lane rule (lane_rule.LaneRule).
A person box becomes a ground point: range from its height (PERSON_H tall), bearing from its centre column; points are tracked on the
ground with the car's odometry (CS.yawRate: pass vEgo x -controlsState.curvature, this car's carState.yawRate is zero), and a track
counts once it has CONFIRM_N boxes in CONFIRM_S with a mean score of CONFIRM_SCORE.
"""
import math
from collections import deque
from dataclasses import dataclass, field

import numpy as np

from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.sunnypilot.selfdrive.pedestrian.lane_rule import LaneRule, Path, Person

PERSON_H = 1.7  # m
MIN_BOX_H = 40.0  # px at full res: smaller is beyond ~48 m on the road camera, or noise
MAX_RANGE = 40.0  # m
ASSOC_M = 1.0  # m, plus ASSOC_FRAC of the range (range from height is ~15 % noisy)
ASSOC_FRAC = 0.15
HIST_S = 1.5
CONFIRM_N = 3
CONFIRM_S = 0.6
CONFIRM_SCORE = 0.45
STALE_S = 0.5  # s since a track's last box: older, it isn't seen now


@dataclass(frozen=True)
class Camera:
  width: int
  height: int
  focal: float  # px


_OS = DEVICE_CAMERAS[('tici', 'os04c10')]  # the comma four's sensor: every GV70 recording is 1344 x 760
ROAD = Camera(_OS.narrow_road.width, _OS.narrow_road.height, _OS.narrow_road.focal_length)
# a fisheye, so pinhole range and bearing are rough away from the centre; the same person's box is 2.7-3.0x taller on the road camera
# (138, 2:01.2-2:02.0), which puts it at 380-420 px: openpilot's value
WIDE = Camera(_OS.wide_road.width, _OS.wide_road.height, _OS.wide_road.focal_length)


def ground_point(box, cam: Camera) -> tuple[float, float] | None:
  """(range ahead, offset + left) in m of a person box (x0, y0, x1, y1, ...) in full-res px; None when too small or too far."""
  x0, y0, x1, y1 = box[:4]
  h = y1 - y0
  if h < MIN_BOX_H:
    return None
  d = cam.focal * PERSON_H / h
  if d > MAX_RANGE:
    return None
  return d, -(0.5 * (x0 + x1) - cam.width / 2) * d / cam.focal


@dataclass
class Track:
  pts: deque = field(default_factory=deque)  # (t, ground x, ground y, score)
  track_id: int = 0


class PersonHazard:
  def __init__(self, cam: Camera = ROAD):
    self.cam = cam
    self.tracks: list[Track] = []
    self.x = self.y = self.psi = 0.0
    self.t: float | None = None
    self._next_id = 1
    self.rule = LaneRule()
    self.people: list[Person] = []  # the last camera frame's confirmed people, car frame

  def _odometry(self, t: float, v: float, yaw_rate: float) -> None:
    if self.t is not None:
      dt = min(max(t - self.t, 0.0), 0.2)
      self.x += v * math.cos(self.psi) * dt
      self.y += v * math.sin(self.psi) * dt
      self.psi += yaw_rate * dt
    self.t = t

  def _to_ground(self, d: float, y: float) -> tuple[float, float]:
    c, s = math.cos(self.psi), math.sin(self.psi)
    return self.x + d * c - y * s, self.y + d * s + y * c

  def _to_car(self, gx: float, gy: float) -> tuple[float, float]:
    c, s = math.cos(self.psi), math.sin(self.psi)
    dx, dy = gx - self.x, gy - self.y
    return dx * c + dy * s, -dx * s + dy * c

  def _associate(self, t: float, boxes) -> None:
    free = list(self.tracks)
    for b in sorted(boxes, key=lambda b: -b[4]):
      gp = ground_point(b, self.cam)
      if gp is None:
        continue
      gx, gy = self._to_ground(*gp)
      gate = ASSOC_M + ASSOC_FRAC * gp[0]
      best, best_dist = None, gate
      for tr in free:
        _, lx, ly, _ = tr.pts[-1]
        dist = math.hypot(gx - lx, gy - ly)
        if dist <= best_dist:
          best, best_dist = tr, dist
      if best is None:
        best = Track(track_id=self._next_id)
        self._next_id += 1
        self.tracks.append(best)
      else:
        free.remove(best)
      best.pts.append((t, gx, gy, float(b[4])))
    for tr in self.tracks:
      while tr.pts and t - tr.pts[0][0] > HIST_S:
        tr.pts.popleft()
    self.tracks = [tr for tr in self.tracks if tr.pts]

  def _person(self, tr: Track, t: float) -> Person | None:
    recent = [p for p in tr.pts if t - p[0] <= CONFIRM_S]
    if len(recent) < CONFIRM_N or t - tr.pts[-1][0] > STALE_S or np.mean([p[3] for p in recent]) < CONFIRM_SCORE:
      return None
    d, y = self._to_car(tr.pts[-1][1], tr.pts[-1][2])
    return Person(tr.track_id, float(d), float(y))

  @property
  def alert(self) -> bool:
    return self.rule.alert

  def update(self, t: float, CS, boxes=None, path: Path | None = None) -> None:
    """t: this frame (s); boxes: a new camera frame's person boxes (x0, y0, x1, y1, score) in full-res px, or None between frames;
    path: openpilot's planned path (lane_rule.Path), straight ahead when None."""
    self.rule.alert = False
    self._odometry(t, CS.vEgo, CS.yawRate)
    if boxes is None:
      return
    self._associate(t, boxes)
    self.people = [p for p in (self._person(tr, t) for tr in self.tracks) if p is not None]
    self.rule.update(t, CS.vEgo, CS.aEgo, path or Path.straight(), self.people)
