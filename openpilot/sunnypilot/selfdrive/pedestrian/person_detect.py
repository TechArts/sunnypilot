"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Person boxes from a road-camera frame with YOLOX (Megvii, Apache-2.0; the 0.1.1rc0 ONNX exports: 416 x 416 BGR 0-255, no mean/std).
The frame is scaled by SCALE (1344 x 760 -> 968 x 547) and cut into overlapping 416 px tiles across a band centred on the horizon row,
so a person 40 m away is still ~45 px tall instead of the whole frame squeezed into 416. Boxes come back in the camera's own px.
Pre- and post-processing are numpy only; the model call is the caller's (tinygrad OnnxRunner offline, a compiled pkl on the device).
"""
from dataclasses import dataclass

import numpy as np

INPUT = 416
STRIDES = (8, 16, 32)
PERSON = 0  # COCO class
SCALE = 0.72
SCORE_MIN = 0.30
NMS_IOU = 0.5
CONTAIN = 0.8  # a box this much inside a higher-scoring one is the same person (upper body inside the full body)
PAD = 114.0
NIGHT_MEAN = 60.0  # mean of a half-size frame below this: brighten before the model
NIGHT_GAMMA = 0.5


@dataclass(frozen=True)
class Box:
  x0: float  # full-res px
  y0: float
  x1: float
  y1: float
  score: float

  @property
  def cx(self) -> float:
    return 0.5 * (self.x0 + self.x1)

  @property
  def h(self) -> float:
    return self.y1 - self.y0


def _grid() -> tuple[np.ndarray, np.ndarray]:
  grids, strides = [], []
  for s in STRIDES:
    n = INPUT // s
    xv, yv = np.meshgrid(np.arange(n), np.arange(n))
    grids.append(np.stack((xv, yv), 2).reshape(-1, 2))
    strides.append(np.full((n * n, 1), s))
  return np.concatenate(grids).astype(np.float32), np.concatenate(strides).astype(np.float32)


GRID, GRID_STRIDE = _grid()


def tile_origins(width: int, height: int, horizon: float, n_tiles: int) -> list[tuple[int, int]]:
  """(x, y) top-left of each INPUT-px tile in a scaled frame: n_tiles evenly across the width, rows centred on the horizon row."""
  y = int(np.clip(round(horizon - INPUT / 2), 0, max(height - INPUT, 0)))
  if n_tiles == 1:
    return [(max((width - INPUT) // 2, 0), y)]
  step = (width - INPUT) / (n_tiles - 1)
  return [(int(round(i * step)), y) for i in range(n_tiles)]


def tile_input(bgr: np.ndarray, origin: tuple[int, int]) -> np.ndarray:
  """(1, 3, INPUT, INPUT) float32 for the model; past the frame's edge is the YOLOX pad grey."""
  x, y = origin
  crop = bgr[y:y + INPUT, x:x + INPUT]
  out = np.full((INPUT, INPUT, 3), PAD, np.float32)
  out[:crop.shape[0], :crop.shape[1]] = crop
  return np.ascontiguousarray(out.transpose(2, 0, 1)[None])


def decode(raw: np.ndarray, origin: tuple[int, int], full_scale: float = 1.0 / SCALE, score_min: float = SCORE_MIN) -> list[Box]:
  """Person boxes in full-res px from one tile's (1, 3549, 85) output; full_scale: full-res px per scaled-frame px."""
  p = raw.reshape(-1, raw.shape[-1])
  score = p[:, 4] * p[:, 5 + PERSON]
  keep = score >= score_min
  if not keep.any():
    return []
  xy = (p[keep, :2] + GRID[keep]) * GRID_STRIDE[keep]
  wh = np.exp(p[keep, 2:4]) * GRID_STRIDE[keep]
  ox, oy = origin
  x0 = (xy[:, 0] - wh[:, 0] / 2 + ox) * full_scale
  y0 = (xy[:, 1] - wh[:, 1] / 2 + oy) * full_scale
  x1 = (xy[:, 0] + wh[:, 0] / 2 + ox) * full_scale
  y1 = (xy[:, 1] + wh[:, 1] / 2 + oy) * full_scale
  return [Box(float(a), float(b), float(c), float(d), float(s)) for a, b, c, d, s in zip(x0, y0, x1, y1, score[keep], strict=True)]


def _overlap(a: Box, b: Box) -> tuple[float, float]:
  """(IoU, intersection over the smaller box)."""
  ix = max(0.0, min(a.x1, b.x1) - max(a.x0, b.x0))
  iy = max(0.0, min(a.y1, b.y1) - max(a.y0, b.y0))
  inter = ix * iy
  area_a, area_b = (a.x1 - a.x0) * (a.y1 - a.y0), (b.x1 - b.x0) * (b.y1 - b.y0)
  union = area_a + area_b - inter
  small = min(area_a, area_b)
  return (inter / union if union > 0 else 0.0), (inter / small if small > 0 else 0.0)


def nms(boxes: list[Box], iou: float = NMS_IOU, contain: float = CONTAIN) -> list[Box]:
  """Greedy, highest score first; also merges one person seen by two overlapping tiles."""
  out: list[Box] = []
  for b in sorted(boxes, key=lambda b: -b.score):
    if all(i < iou and c < contain for i, c in (_overlap(b, k) for k in out)):
      out.append(b)
  return out


def gamma_lut(gamma: float) -> np.ndarray:
  return np.clip(255.0 * (np.arange(256) / 255.0) ** gamma, 0, 255).astype(np.uint8)


NIGHT_LUT = gamma_lut(NIGHT_GAMMA)


def night_lut(bgr: np.ndarray) -> np.ndarray | None:
  """The brightening LUT for a dark frame (mean of every 8th pixel below NIGHT_MEAN), else None."""
  return NIGHT_LUT if float(bgr[::8, ::8].mean()) < NIGHT_MEAN else None


def detect(bgr: np.ndarray, run, horizon: float, n_tiles: int = 3, score_min: float = SCORE_MIN, lut: np.ndarray | None = None,
           full_scale: float = 1.0 / SCALE) -> list[Box]:
  """Person boxes (full-res px) in a scaled BGR frame; horizon: its row in that frame; run(x) -> the model's (1, 3549, 85) output for
  one tile; lut brightens a night frame first (gamma_lut); full_scale: full-res px per frame px."""
  if lut is not None:
    bgr = lut[bgr]
  h, w = bgr.shape[:2]
  boxes: list[Box] = []
  for origin in tile_origins(w, h, horizon, n_tiles):
    boxes += decode(run(tile_input(bgr, origin)), origin, full_scale, score_min)
  return nms(boxes)
