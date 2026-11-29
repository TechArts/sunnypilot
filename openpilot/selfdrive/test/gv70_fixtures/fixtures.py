"""The read half of the GV70 replay fixtures (the driver's notes: tools/analysis/oneoff/fixture_lib.py writes them).

A fixture is a route directory with only a window's messages: <root>/<name>/<route>--<seg>/rlog.zst holds the exact logged bytes of the kept
services, and segment 0 always starts with the route's initData, carParams and first carState, so the time base (seconds from the route's
first carState, the drive reports' m:ss) is the drive's. The root is $GV70_FIXTURES; without it every fixture test skips. The fixtures hold
GPS tracks of the driver's own streets: they never go into this repo, only their pinned replay outputs (expected.json) do."""
import functools
import glob
import hashlib
import json
import os
import re

ENV = "GV70_FIXTURES"


def root() -> str | None:
  path = os.environ.get(ENV)
  return os.path.expanduser(path) if path else None


def index() -> dict:
  r = root()
  if r is None:
    return {}
  with open(os.path.join(r, "index.json")) as f:
    return json.load(f)


def segments(name: str) -> list[str]:
  paths = glob.glob(os.path.join(root(), name, "*--*", "rlog.zst"))
  return sorted(paths, key=lambda p: int(re.search(r"--(\d+)/rlog\.zst$", p).group(1)))


def check_sha256(name: str, entry: dict) -> None:
  """The index's sha256 of each segment file (make_fixtures.py), so a changed fixture cannot silently move the pinned outputs."""
  for rel, want in entry.get("sha256", {}).items():
    with open(os.path.join(root(), name, rel), "rb") as f:
      got = hashlib.sha256(f.read()).hexdigest()
    if got != want:
      raise ValueError(f"fixture {name}: {rel} sha256 {got[:12]} != index {want[:12]}")


def fmt(t: float) -> str:
  """Route time as m:ss.ss."""
  return f"{int(t // 60)}:{t % 60:05.2f}"


@functools.lru_cache(maxsize=4)
def events(name: str) -> tuple:
  """((t, service, message reader), ...) of the fixture in log order; t in s from the route's first carState."""
  from openpilot.tools.lib.logreader import LogReader
  check_sha256(name, index()[name])
  out, t0 = [], None
  for path in segments(name):
    for m in LogReader(path):
      w = m.which()
      if t0 is None:
        if w != "carState":
          continue
        t0 = m.logMonoTime
      out.append(((m.logMonoTime - t0) * 1e-9, w, getattr(m, w)))
  if t0 is None:
    raise ValueError(f"fixture {name}: no carState in segment 0")
  return tuple(out)


def head(name: str, service: str):
  """A head message (initData, carParams) of segment 0: they come before the first carState."""
  from openpilot.tools.lib.logreader import LogReader
  for m in LogReader(segments(name)[0]):
    if m.which() == service:
      return getattr(m, service)
    if m.which() == "carState":
      return None
  return None


def init_params(name: str) -> dict[str, bytes]:
  init = head(name, "initData")
  return {} if init is None else {e.key: bytes(e.value) for e in init.params.entries}
