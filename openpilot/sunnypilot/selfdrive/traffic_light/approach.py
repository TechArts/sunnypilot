"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic light colour while approaching a mapped light (GV70 fork, shadow): the road camera only inside a window projected around the signal
the map says is ahead (the map lookup's distance to the stop line, the model's path there, the camera's calibration), so streetlights and
tail lights outside it don't count. State per frame: a green in the window wins (a red or flashing-yellow turn arrow beside a green through
light is not a yellow), else amber with at least as many amber lamps as red ones (a lit lamp: sunlit yellow signs, leaves, decorations and
building trim are not), else red; a change needs APPROACH_FRAMES frames in a row, and a state is held HOLD_S through frames with nothing in
the window. A red read at this light never changes to amber (a red light turns green, then amber): at night in the last 15-30 m to the
line the window takes in streetlights, which read amber beside the heads still lit red (route 140, 13f). A new light (the distance jumps
up NEW_LIGHT_M) starts with no red read: a red held over from the last one does not keep its amber from reading.
"""
import numpy as np

from openpilot.common.transformations.camera import view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc

NONE, RED, GREEN, AMBER = lc.NONE, lc.RED, lc.GREEN, lc.AMBER
APPROACH_M = 200.0  # m: a mapped light this close ahead opens the window
FAR_M = 35.0  # m past the stop line the window reaches: far-side mast arms
HALF_W_M = 9.0  # m either side of the path
HEAD_H = (3.5, 7.5)  # m above the road
CAM_H = 1.25  # m, the camera above the road when the calibration has none
MIN_X_M = 3.0
NEW_LIGHT_M = 10.0  # m
APPROACH_FRAMES = 2
HOLD_S = 1.0
TEAL_HUE_MAX = 190.0  # deg: green lamps run into teal, where blue sky is never this saturated
MIN_S_TEAL = 0.6
# m: an amber blob wider than this at the stop line's distance is not a lamp. A lens is 0.2-0.3 m, its glow at night up to 0.85 m across in the
# fixtures; sunlit gold street decorations read 0.95-1.4 m and autumn leaves 1.5-2 m. The heads sit at the line or past it, so a lamp
# looks no bigger than its size at the line's distance.
AMBER_MAX_M = 1.0
# at a stop, a red lamp that can be a signal's is above the horizon line: a signal's red lamp is 3 m or more above the road, the camera ~1.4 m,
# and the tail lamps of every car ahead are below it. The lead's box, LEAD_HALF_W either side of it up to LEAD_H above the road, holds its
# high brake lamp, a pickup's cab lamp, a van's roof lamps and STOP decal (drives 13c-141 finding 7), and also the far heads seen over its roof
# (lead_de_1724): a red there is no evidence of a red light, but can still be the head a green comes on under.
LEAD_H = 2.0  # m
LEAD_HALF_W = 1.2  # m
HORIZON_M = 1e4  # m: any distance ahead at the camera's height is on the horizon line
# a red the lead uncovers is a signal's head only as high in the frame as a head HEAD_H[0] above the road UNCOVER_M ahead: the next lane's
# SUV high brake lamp, just above the horizon line, slides out of the box as the lead moves up (13c 17:35); a head over the lead's roof
# 40 m out is ~40 px above it (115 1:50)
UNCOVER_M = 60.0  # m


def window_box(d: float, y_path: float, rpy, cam_h: float, intrinsics: np.ndarray, scale: float) -> tuple[float, float, float, float] | None:
  """The window's bbox (x0, y0, x1, y1) in a frame scaled by scale from the camera's full resolution; None when it is behind the camera."""
  view_from_calib = view_frame_from_device_frame @ rot_from_euler(rpy)
  pts = []
  for x in (max(d, MIN_X_M), d + FAR_M):
    for y in (y_path - HALF_W_M, y_path + HALF_W_M):
      for h in HEAD_H:
        p = view_from_calib @ np.array([x, y, cam_h - h])
        if p[2] <= 0.5:
          return None
        pts.append((intrinsics @ (p / p[2]))[:2] * scale)
  a = np.array(pts)
  return float(a[:, 0].min()), float(a[:, 1].min()), float(a[:, 0].max()), float(a[:, 1].max())


def _project(rpy, intrinsics: np.ndarray, scale: float, pts) -> np.ndarray:
  """Pixels of calibrated-frame points (x ahead, y right, z down from the camera) in a frame scaled by scale from the camera's full resolution."""
  p = np.asarray(pts, dtype=float) @ (view_frame_from_device_frame @ rot_from_euler(rpy)).T
  return (p / p[:, 2:]) @ intrinsics.T[:, :2] * scale


def _reds_above(blobs: list[lc.Blob], line: np.ndarray) -> list[lc.Blob]:
  (u0, v0), (u1, v1) = line
  return [b for b in blobs if b.colour != 'red' or b.y < v0 + (v1 - v0) * (b.x - u0) / (u1 - u0)]


def head_reds(blobs: list[lc.Blob], rpy, intrinsics: np.ndarray, scale: float) -> list[lc.Blob]:
  """blobs (lc.blobs_in() of a frame scaled by scale from the camera's full resolution) without the reds at or below the horizon line."""
  return _reds_above(blobs, _project(rpy, intrinsics, scale, [(HORIZON_M, -HORIZON_M, 0.0), (HORIZON_M, HORIZON_M, 0.0)]))


def signal_reds(blobs: list[lc.Blob], rpy, cam_h: float, intrinsics: np.ndarray, scale: float) -> list[lc.Blob]:
  """The red blobs as high in the frame as a signal head UNCOVER_M ahead (head_reds' frame and scale)."""
  line = _project(rpy, intrinsics, scale, [(UNCOVER_M, -HALF_W_M, cam_h - HEAD_H[0]), (UNCOVER_M, HALF_W_M, cam_h - HEAD_H[0])])
  return [b for b in _reds_above(blobs, line) if b.colour == 'red']


def lead_box(lead: tuple[float, float], rpy, cam_h: float, intrinsics: np.ndarray, scale: float) -> lc.Box:
  """The bbox (x0, y0, x1, y1) of lead = (dRel, yRel), the radar lead, in a frame scaled by scale from the camera's full resolution."""
  x, y = lead[0] + RADAR_TO_CAMERA, -lead[1]  # radar y is + left, the device frame's + right
  a = _project(rpy, intrinsics, scale, [(x, y + dy, cam_h - h) for dy in (-LEAD_HALF_W, LEAD_HALF_W) for h in (0.0, LEAD_H)])
  return float(a[:, 0].min()), float(a[:, 1].min()), float(a[:, 0].max()), float(a[:, 1].max())


def clip_box(box, width: int, height: int) -> tuple[int, int, int, int] | None:
  x0, y0 = max(int(box[0]), 0), max(int(box[1]), 0)
  x1, y1 = min(int(np.ceil(box[2])), width), min(int(np.ceil(box[3])), height)
  return (x0, y0, x1, y1) if x1 - x0 >= 2 and y1 - y0 >= 2 else None


def px_per_m(d: float, intrinsics: np.ndarray, scale: float) -> float:
  """Pixels per metre across, d m ahead (at least MIN_X_M), in a frame scaled by scale from the camera's full resolution."""
  return float(intrinsics[0, 0]) * scale / max(d, MIN_X_M)


def window_counts(rgb: np.ndarray, scale: float, px_m: float) -> dict[str, int] | None:
  """Lamp-sized red, amber and green blobs in the window's RGB; scale = the frame's chroma width / lc.SCALE_REF_W, px_m = px_per_m() at the
  stop line. An amber blob counts only as a lit lamp: a pixel at lc.AMBER_MIN_PEAK_V, one at lc.AMBER_MIN_PEAK_S, a median hue of at most
  lc.AMBER_LAMP_HUE_MAX (blobs of lc.AMBER_HUE_MIN_AREA x scale^2 px or more) and no wider than AMBER_MAX_M (the area of a disc that
  wide); green takes the teal of a green lamp too. None when a colour lights more than lc.MAX_MASK_PX (a sunset sky or a lit facade
  filling the window near the light: no read, and no slow flood fill)."""
  hue, s, mx = lc.hsv(rgb)
  red, green, amber = lc.hsv_masks(hue, s, mx, amber=True)
  green |= (hue > lc.GREEN_HUE[1]) & (hue <= TEAL_HUE_MAX) & (s >= MIN_S_TEAL) & (mx >= lc.MIN_V)
  found = lc.lamps({'red': red, 'green': green, 'amber': amber}, scale)
  if found is None:
    return None
  amber_max_px = np.pi / 4 * (AMBER_MAX_M * px_m) ** 2
  hue_min_px = lc.AMBER_HUE_MIN_AREA * scale * scale

  def lit(ys: np.ndarray, xs: np.ndarray) -> bool:
    return bool(len(ys) <= amber_max_px and mx[ys, xs].max() >= lc.AMBER_MIN_PEAK_V and s[ys, xs].max() >= lc.AMBER_MIN_PEAK_S and
                (len(ys) < hue_min_px or np.median(hue[ys, xs]) <= lc.AMBER_LAMP_HUE_MAX))
  return {'red': len(found['red']), 'green': len(found['green']), 'amber': sum(lit(ys, xs) for ys, xs in found['amber'])}


def frame_state(counts: dict[str, int]) -> int:
  if counts['green']:
    return GREEN
  if counts['amber'] and counts['amber'] >= counts['red']:
    return AMBER
  return RED if counts['red'] else NONE


class ApproachTracker:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.state = NONE
    self._candidate, self._run, self._last_seen = NONE, 0, -1e9
    self._d: float | None = None
    self._red_here = False  # read red at this light

  def update(self, t: float, counts: dict[str, int] | None, d: float | None = None) -> int:
    """d: m to the mapped light's line (None: no change of light)."""
    if d is not None and self._d is not None and d > self._d + NEW_LIGHT_M:
      self._red_here = False
    self._d = d if d is not None else self._d
    s = NONE if counts is None else frame_state(counts)
    if s == AMBER and self.state == RED and self._red_here:
      s = RED
    if s == NONE:
      self._run = 0
      if t - self._last_seen > HOLD_S:
        self.state = NONE
      return self.state
    self._last_seen = t
    self._run = self._run + 1 if s == self._candidate else 1
    self._candidate = s
    if self._run >= APPROACH_FRAMES:
      self._red_here = self._red_here or s == RED
      self.state = s
    return self.state
