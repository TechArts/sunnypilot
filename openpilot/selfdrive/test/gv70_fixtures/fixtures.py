"""The read half of the GV70 replay fixtures (the driver's notes: tools/analysis/fixture_lib.py writes them).

A fixture is a route directory with only a window's messages: <root>/<name>/<route>--<seg>/rlog.zst holds the exact logged bytes of the kept
services, and segment 0 always starts with the route's initData, carParams and first carState, so the time base (seconds from the route's
first carState, the drive reports' m:ss) is the drive's. The root is $GV70_FIXTURES; without it every fixture test skips. The fixtures hold
GPS tracks of the driver's own streets: they never go into this repo, only their pinned replay outputs (expected.json) do.

A fixture may also hold clip.npz: the road camera's top rows over the window at 5 Hz (clip(); nv12() rebuilds a frame as VisionIPC gives
it to traffic_lightd)."""
import functools
import glob
import math
import os
import re
from types import SimpleNamespace

import numpy as np

from opendbc.sunnypilot.car.hyundai.tests.recorded import ENV, check_sha256, fixture_dir, fmt, index, root

__all__ = ["ENV", "check_sha256", "clip", "events", "fmt", "has_clip", "index", "nv12", "root", "segments", "services", "valid"]

CLIP = "clip.npz"


def segments(name: str) -> list[str]:
  paths = glob.glob(os.path.join(fixture_dir(name), "*--*", "rlog.zst"))
  return sorted(paths, key=lambda p: int(re.search(r"--(\d+)/rlog\.zst$", p).group(1)))


@functools.lru_cache(maxsize=4)
def _load(name: str) -> tuple[tuple, tuple]:
  from openpilot.tools.lib.logreader import LogReader
  check_sha256(name, index()[name])
  out, ok, t0 = [], [], None
  for path in segments(name):
    for m in LogReader(path):
      w = m.which()
      if t0 is None:
        if w != "carState":
          continue
        t0 = m.logMonoTime
      out.append(((m.logMonoTime - t0) * 1e-9, w, getattr(m, w)))
      ok.append(m.valid)
  if t0 is None:
    raise ValueError(f"fixture {name}: no carState in segment 0")
  return tuple(out), tuple(ok)


def events(name: str) -> tuple:
  """((t, service, message reader), ...) of the fixture in log order; t in s from the route's first carState."""
  return _load(name)[0]


def valid(name: str) -> tuple:
  """Each event's valid flag, in events() order."""
  return _load(name)[1]


@functools.cache
def services(name: str) -> frozenset[str]:
  return frozenset(w for _, w, _ in events(name))


def has_clip(name: str) -> bool:
  return os.path.exists(os.path.join(fixture_dir(name), CLIP))


def clip(name: str) -> SimpleNamespace | None:
  """The fixture's road-camera clip or None: t (s, the events' time base), frame_id, y (N, R, W) the top R rows of luma, uv (N, R/2, W)
  their interleaved NV12 chroma, width and height of the full frame, rate_hz."""
  from openpilot.sunnypilot.selfdrive.traffic_light.light_colour import ROI_Y
  path = os.path.join(fixture_dir(name), CLIP)
  if not has_clip(name):
    return None
  with np.load(path) as z:
    c = SimpleNamespace(t=z["t"], frame_id=z["frame_id"], y=z["y"], uv=z["uv"], width=int(z["width"]), height=int(z["height"]),
                        rate_hz=float(z["rate_hz"]))
  n, r, w = c.y.shape
  if w != c.width or r % 2 or r < math.ceil(c.height * ROI_Y) or c.uv.shape != (n, r // 2, w) or len(c.t) != n or len(c.frame_id) != n:
    raise ValueError(f"fixture {name}: {CLIP} shapes y {c.y.shape} uv {c.uv.shape} t {len(c.t)} for {c.width} x {c.height}")
  return c


def nv12(c: SimpleNamespace, i: int) -> SimpleNamespace:
  """Clip frame i as a full-height NV12 buffer (the rows below the clip zero), stride = width: what traffic_lightd reads off VisionIPC."""
  w, h = c.width, c.height
  r = c.y.shape[1]
  data = np.zeros(w * h * 3 // 2, np.uint8)
  data[:r * w] = c.y[i].reshape(-1)
  data[w * h:w * h + (r // 2) * w] = c.uv[i].reshape(-1)
  return SimpleNamespace(data=data, width=w, height=h, stride=w, uv_offset=w * h)


def head(name: str, service: str):
  """A head message (initData, carParams) of segment 0: they come before the first carState."""
  from openpilot.tools.lib.logreader import LogReader
  for m in LogReader(segments(name)[0]):
    if m.which() == service:
      return getattr(m, service)
    if m.which() == "carState":
      return None
  return None


@functools.lru_cache(maxsize=4)
def init_params(name: str) -> dict[str, bytes]:
  init = head(name, "initData")
  return {} if init is None else {e.key: bytes(e.value) for e in init.params.entries}
