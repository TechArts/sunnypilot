"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic light colour at a stop, from the road camera: is a red head lit, and has a green come on under it? Bright saturated red and green
blobs above the horizon line; the red heads are the reds that stay lit through the first RED_REF_S of the stop, and "green" is a new
green blob just under a red head that has gone off, for GREEN_FRAMES frames in a row. The thresholds were set on the recorded low-res
video (qcamera, 526 px wide: SCALE_REF_W) and scale with the image width; the full-res camera is read at its chroma resolution.
The GV70 fixture replay of the recorded stops (gv70_fixtures/replays.py) runs this same code.
"""
from dataclasses import dataclass

import numpy as np

SCALE_REF_W = 526  # px, the width the pixel thresholds below were set at
ROI_Y = 0.55  # the part of the image height above the horizon line; the hood's reflections are below
RED_HUE = (340.0, 15.0)  # deg, wraps through 0
GREEN_HUE = (130.0, 175.0)  # deg; 175-200 is blue sky in daylight
AMBER_HUE = (25.0, 55.0)  # deg
MIN_S_AMBER = 0.5
AMBER_MIN_PEAK_V = 0.85  # an amber blob's brightest pixel: lit lamps peak above it, sunlit yellow signs and leaves below
# a lit amber lamp's most saturated pixel reaches AMBER_MIN_PEAK_S (0.82-1.0 in the fixtures, day and night); a building's cream and
# yellow trim in a low sun is as bright but paler (0.5-0.79, 14d 11:19-11:25)
AMBER_MIN_PEAK_S = 0.8
# and its median hue is amber, AMBER_LAMP_HUE_MAX or less (29-45); yellow paint and signs in the sun are lemon (48-52). A blob smaller than
# AMBER_HUE_MIN_AREA px at SCALE_REF_W (x scale^2) is not tested: its few chroma pixels take in its surroundings' hue (a far amber at
# 100-120 m: 4-6 px at the os04c10's 672 px chroma width, below its 8 px; hue 45-49)
AMBER_LAMP_HUE_MAX = 47.0  # deg
AMBER_HUE_MIN_AREA = 5  # px at SCALE_REF_W
MIN_S_RED, MIN_S_GREEN, MIN_V = 0.45, 0.35, 0.55
BLOB_AREA = (2, 400)  # px at SCALE_REF_W
MAX_MASK_PX = 20000  # px at SCALE_REF_W; more lit pixels than this is not a frame to read lights in
RED_REF_S = 2.0  # s at the start of a stop that define its red heads
RED_REF_SHARE = 0.6  # of those frames a red head must be lit in
SAME_PX = 6.0  # px at SCALE_REF_W: the same blob in another frame
HEAD_DX, HEAD_DY = 12.0, 30.0  # px at SCALE_REF_W: a green lamp sits under its red lamp
RED_OFF_PX = 4.0  # px at SCALE_REF_W: a red head counts as off with no red blob this close
GREEN_FRAMES = 2
BOXED_RED_FRAMES = 3  # frames in a row a red head seen only inside the lead's box must be lit outside it to make the stop red
STOPPED_SPEED = 0.3  # m/s: below this the car is stopped for traffic light detection

# the published state (custom.TrafficLightSP.State)
NONE, COLLECTING, NO_RED, RED, GREEN, AMBER = range(6)
STATES = {v: n for v, n in enumerate((None, 'collecting', 'noRed', 'red', 'green', 'amber')) if n}


@dataclass(frozen=True)
class Blob:
  colour: str  # 'red' or 'green'
  x: float
  y: float
  area: int


Component = tuple[np.ndarray, np.ndarray]  # ys, xs: its pixels
Box = tuple[float, float, float, float]  # x0, y0, x1, y1


def components(mask: np.ndarray, a_min: float = 0.0, a_max: float = np.inf) -> list[Component]:
  """The pixels (ys, xs) of each 8-connected component of a sparse boolean mask with a_min to a_max pixels."""
  ys, xs = np.nonzero(mask)
  todo = set(zip(ys.tolist(), xs.tolist(), strict=True))
  out = []
  while todo:
    stack = [todo.pop()]
    py: list[int] = []
    px: list[int] = []
    while stack:
      y, x = stack.pop()
      py.append(y)
      px.append(x)
      for dy in (-1, 0, 1):
        for dx in (-1, 0, 1):
          q = (y + dy, x + dx)
          if q in todo:
            todo.remove(q)
            stack.append(q)
    if a_min <= len(py) <= a_max:
      out.append((np.array(py), np.array(px)))
  return out


def hsv(rgb: np.ndarray) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
  """Hue (deg, 0-360, wraps through 0), saturation (0-1) and value (0-1, max channel) of an RGB uint8 image."""
  img = rgb.astype(np.float32) / 255.0
  r, g, b = img[..., 0], img[..., 1], img[..., 2]
  mx, mn = img.max(axis=2), img.min(axis=2)
  d = np.maximum(mx - mn, 1e-6)
  s = (mx - mn) / np.maximum(mx, 1e-6)
  hue = np.where(mx == r, (60 * (g - b) / d) % 360, np.where(mx == g, 60 * (b - r) / d + 120, 60 * (r - g) / d + 240))
  return hue, s, mx


def colour_masks(rgb: np.ndarray) -> tuple[np.ndarray, ...]:
  """Bright saturated red and green pixels of an RGB uint8 image."""
  return hsv_masks(*hsv(rgb))


def hsv_masks(hue: np.ndarray, s: np.ndarray, mx: np.ndarray, amber: bool = False) -> tuple[np.ndarray, ...]:
  """colour_masks() from hsv()'s output, then amber when asked."""
  bright = mx >= MIN_V
  red = ((hue >= RED_HUE[0]) | (hue <= RED_HUE[1])) & (s >= MIN_S_RED) & bright
  green = (hue >= GREEN_HUE[0]) & (hue <= GREEN_HUE[1]) & (s >= MIN_S_GREEN) & bright
  if not amber:
    return red, green
  return red, green, (hue >= AMBER_HUE[0]) & (hue <= AMBER_HUE[1]) & (s >= MIN_S_AMBER) & bright


def lamps(masks: dict[str, np.ndarray], scale: float) -> dict[str, list[Component]] | None:
  """Lamp-sized components of each colour's mask; None when a colour lights more than MAX_MASK_PX (not a frame to read lights in)."""
  if any(int(m.sum()) > MAX_MASK_PX * scale * scale for m in masks.values()):
    return None
  a_min, a_max = BLOB_AREA[0] * scale * scale, BLOB_AREA[1] * scale * scale
  return {n: components(m, a_min, a_max) for n, m in masks.items()}


def blobs_in(top: np.ndarray, scale: float = 1.0) -> list[Blob] | None:
  """The red and green blobs of an image already cut to the part above the horizon line (nv12_top_rgb's output); scale = W / SCALE_REF_W.
  None when too much of the image is lit to read lights in."""
  found = lamps(dict(zip(('red', 'green'), colour_masks(top), strict=True)), scale)
  return None if found is None else [Blob(n, float(xs.mean()), float(ys.mean()), len(xs)) for n, cs in found.items() for ys, xs in cs]


def nv12_box_rgb(data: np.ndarray, stride: int, uv_offset: int, box: tuple[int, int, int, int]) -> np.ndarray:
  """RGB of a box of an NV12 frame at chroma resolution (box in chroma px: full-res / 2). camerad's NV12 is BT.601 limited range
  (common/yuv.cc); luma is averaged over each 2 x 2 block of its chroma sample."""
  x0, y0, x1, y1 = box
  data = np.asarray(data)
  yp = data[2 * y0 * stride:2 * y1 * stride].reshape(-1, stride)[:, 2 * x0:2 * x1].astype(np.float32)
  uv = data[uv_offset + y0 * stride:uv_offset + y1 * stride].reshape(-1, stride)[:, 2 * x0:2 * x1].astype(np.float32) - 128.0
  y = (yp[0::2, 0::2] + yp[0::2, 1::2] + yp[1::2, 0::2] + yp[1::2, 1::2]) * 0.25
  u, v = uv[:, 0::2], uv[:, 1::2]
  c = 1.164 * (y - 16.0)
  return np.stack((c + 1.596 * v, c - 0.391 * u - 0.813 * v, c + 2.018 * u), axis=-1).clip(0, 255).astype(np.uint8)


def nv12_top_rgb(data: np.ndarray, width: int, height: int, stride: int, uv_offset: int, roi: float = ROI_Y) -> np.ndarray:
  """The top roi of an NV12 frame as RGB at its chroma resolution (width/2 x height/2): the colour detail there is."""
  return nv12_box_rgb(data, stride, uv_offset, (0, 0, width // 2, int(height * roi) // 2))


def _near(p: tuple[float, float], pts: list[tuple[float, float]], dist: float) -> bool:
  return any(abs(p[0] - q[0]) <= dist and abs(p[1] - q[1]) <= dist for q in pts)


def _inside(b: Blob, box: Box | None) -> bool:
  return box is not None and box[0] <= b.x <= box[2] and box[1] <= b.y <= box[3]


class LightTracker:
  """One stop at a time: update() with every frame read while stopped, reset() when the car moves."""

  def __init__(self, scale: float = 1.0):
    self.scale = scale
    self.reset()

  def reset(self) -> None:
    self.state = NONE
    self.red_heads: list[tuple[float, float]] = []
    self._t0: float | None = None
    self._ref: list[tuple[list[Blob], Box | None]] = []
    self._seen_green: list[tuple[float, float]] = []
    self._run = 0
    self._uncover_run = 0

  def _persistent(self, frames: list[list[tuple[float, float]]]) -> list[tuple[float, float]]:
    same = SAME_PX * self.scale
    keep: list[tuple[float, float]] = []
    for f in frames:
      for p in f:
        if not _near(p, keep, same) and sum(_near(p, g, same) for g in frames) >= RED_REF_SHARE * max(len(frames), 1):
          keep.append(p)
    return keep

  def update(self, t: float, frame: list[Blob] | None, lead_box: Box | None = None, signal: list[Blob] | None = None) -> int:
    """frame: blobs_in() of one frame, None for an unreadable frame (skipped). lead_box: the lead's (x0, y0, x1, y1) in the frame, None
    without one: the stop reads red only with a red head outside the lead's box in its frames (its lamps are not a red light). A stop whose
    red heads were all inside it reads no red (red_heads kept) until one of them is lit outside the lead's box of the frame, or with no lead,
    for BOXED_RED_FRAMES in a row: the lead moved up or turned off and uncovered a signal's head (115 1:50). signal: the frame's reds that
    can be a signal's head there (all of its reds when None). A green under any red head, boxed or not, is the green."""
    if self._t0 is None:
      self._t0, self.state = t, COLLECTING
    if frame is None:
      return self.state
    if self.state == COLLECTING:
      if t - self._t0 <= RED_REF_S:
        self._ref.append((frame, lead_box))
        return self.state
      self.red_heads = self._persistent([[(b.x, b.y) for b in f if b.colour == 'red'] for f, _ in self._ref])
      outside = self._persistent([[(b.x, b.y) for b in f if b.colour == 'red' and not _inside(b, box)] for f, box in self._ref])
      self._seen_green = [(b.x, b.y) for f, _ in self._ref for b in f if b.colour == 'green']
      self.state = RED if outside else NO_RED
    same, off = SAME_PX * self.scale, RED_OFF_PX * self.scale
    if self.state == NO_RED and self.red_heads:
      uncovered = [(b.x, b.y) for b in (frame if signal is None else signal) if b.colour == 'red' and not _inside(b, lead_box)]
      self._uncover_run = self._uncover_run + 1 if any(_near(r, uncovered, same) for r in self.red_heads) else 0
      if self._uncover_run >= BOXED_RED_FRAMES:
        self.state = RED
    elif self.state != RED:
      return self.state
    dx, dy = HEAD_DX * self.scale, HEAD_DY * self.scale
    new = [(b.x, b.y) for b in frame if b.colour == 'green' and not _near((b.x, b.y), self._seen_green, same)]
    red_now = [(b.x, b.y) for b in frame if b.colour == 'red']
    hit = any(abs(g[0] - r[0]) <= dx and 0 <= g[1] - r[1] <= dy and not _near(r, red_now, off) for g in new for r in self.red_heads)
    self._run = self._run + 1 if hit else 0
    if self._run >= GREEN_FRAMES:
      self.state = GREEN
    return self.state
