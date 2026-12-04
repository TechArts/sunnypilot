"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic light colour while approaching a mapped light (GV70 fork, shadow): the road camera only inside a window projected around the signal
the map says is ahead (the map lookup's distance to the stop line, the model's path there, the camera's calibration), so streetlights and
tail lights outside it don't count (2026-12-04, routes dd 2:25 and da 11:25: 4-11 amber blobs in the frame, 1-3 in the window, all the
signal's). State per frame: a green in the window wins (a red or flashing-yellow turn arrow beside a green through light is not a yellow),
else amber, else red; a change needs APPROACH_FRAMES frames in a row, and a state is held HOLD_S through frames with nothing in the window.
"""
import numpy as np

from openpilot.common.transformations.camera import view_frame_from_device_frame
from openpilot.common.transformations.orientation import rot_from_euler
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc

NONE, RED, GREEN, AMBER = 0, 3, 4, 5  # custom.TrafficLightSP.State
AMBER_HUE = (25.0, 55.0)  # deg
MIN_S_AMBER = 0.5
APPROACH_M = 200.0  # m: a mapped light this close ahead opens the window
FAR_M = 35.0  # m past the stop line the window reaches: far-side mast arms
HALF_W_M = 9.0  # m either side of the path
HEAD_H = (3.5, 7.5)  # m above the road
CAM_H = 1.25  # m, the camera above the road when the calibration has none
MIN_X_M = 3.0
APPROACH_FRAMES = 2
HOLD_S = 1.0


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


def clip_box(box, width: int, height: int) -> tuple[int, int, int, int] | None:
  x0, y0 = max(int(box[0]), 0), max(int(box[1]), 0)
  x1, y1 = min(int(np.ceil(box[2])), width), min(int(np.ceil(box[3])), height)
  return (x0, y0, x1, y1) if x1 - x0 >= 2 and y1 - y0 >= 2 else None


def nv12_box_rgb(data: np.ndarray, stride: int, uv_offset: int, box: tuple[int, int, int, int]) -> np.ndarray:
  """RGB of a box of an NV12 frame at chroma resolution (box in chroma px: full-res / 2), BT.601 limited range as nv12_top_rgb."""
  x0, y0, x1, y1 = box
  data = np.asarray(data)
  yp = data[2 * y0 * stride:2 * y1 * stride].reshape(-1, stride)[:, 2 * x0:2 * x1].astype(np.float32)
  y = (yp[0::2, 0::2] + yp[0::2, 1::2] + yp[1::2, 0::2] + yp[1::2, 1::2]) * 0.25
  uv = data[uv_offset + y0 * stride:uv_offset + y1 * stride].reshape(-1, stride)[:, 2 * x0:2 * x1].astype(np.float32) - 128.0
  u, v = uv[:, 0::2], uv[:, 1::2]
  c = 1.164 * (y - 16.0)
  return np.stack((c + 1.596 * v, c - 0.391 * u - 0.813 * v, c + 2.018 * u), axis=-1).clip(0, 255).astype(np.uint8)


def amber_mask(rgb: np.ndarray) -> np.ndarray:
  img = rgb.astype(np.float32) / 255.0
  r, g, b = img[..., 0], img[..., 1], img[..., 2]
  mx, mn = img.max(axis=2), img.min(axis=2)
  d = np.maximum(mx - mn, 1e-6)
  s = np.where(mx > 0, (mx - mn) / np.maximum(mx, 1e-6), 0.0)
  hue = np.where(mx == r, (60 * (g - b) / d) % 360, np.where(mx == g, 60 * (b - r) / d + 120, 60 * (r - g) / d + 240))
  return (hue >= AMBER_HUE[0]) & (hue <= AMBER_HUE[1]) & (s >= MIN_S_AMBER) & (mx >= lc.MIN_V)


def window_counts(rgb: np.ndarray, scale: float) -> dict[str, int] | None:
  """Lamp-sized red, amber and green blobs in the window's RGB; scale = the frame's chroma width / lc.SCALE_REF_W. None when a colour
  lights more than lc.MAX_MASK_PX (a sunset sky or a lit facade filling the window near the light: no read, and no slow flood fill)."""
  red, green = lc.colour_masks(rgb)
  masks = (('red', red), ('amber', amber_mask(rgb)), ('green', green))
  if any(int(mask.sum()) > lc.MAX_MASK_PX * scale * scale for _, mask in masks):
    return None
  a_min, a_max = lc.BLOB_AREA[0] * scale * scale, lc.BLOB_AREA[1] * scale * scale
  return {name: sum(a_min <= a <= a_max for _, _, a in lc.components(mask)) for name, mask in masks}


def frame_state(counts: dict[str, int]) -> int:
  if counts['green']:
    return GREEN
  if counts['amber']:
    return AMBER
  return RED if counts['red'] else NONE


class ApproachTracker:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.state = NONE
    self._candidate, self._run, self._last_seen = NONE, 0, -1e9

  def update(self, t: float, counts: dict[str, int] | None) -> int:
    s = NONE if counts is None else frame_state(counts)
    if s == NONE:
      self._run = 0
      if t - self._last_seen > HOLD_S:
        self.state = NONE
      return self.state
    self._last_seen = t
    self._run = self._run + 1 if s == self._candidate else 1
    self._candidate = s
    if self._run >= APPROACH_FRAMES:
      self.state = s
    return self.state
