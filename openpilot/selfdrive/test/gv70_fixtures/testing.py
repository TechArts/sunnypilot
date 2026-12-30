"""Helpers for the tests that assert behaviour on the fixtures (next to their synthetic tests): the skip decorator, the line parsers and the
scenario check (test_scenarios.py, score.py)."""
import re
import unittest

from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays

needs_fixtures = unittest.skipIf(fixtures.root() is None, f"${fixtures.ENV} not set (the GV70 fixtures are not in the repo)")


def seconds(mmss: str) -> float:
  m, s = mmss.split(":")
  return int(m) * 60 + float(s)


def events(lines: list[str]) -> list[tuple[float, str]]:
  """'m:ss.ss detail' -> (route seconds, detail)."""
  out = []
  for line in lines:
    t, _, rest = line.partition(" ")
    out.append((seconds(t), rest))
  return out


def matching(lines: list[str], pattern: str, mmss: str | None = None, tol: float = 0.15) -> list[str]:
  """The lines whose detail matches the regex (re.search), within tol s of m:ss.s when one is given."""
  rx, t = re.compile(pattern), None if mmss is None else seconds(mmss)
  return [line for line, (ts, rest) in zip(lines, events(lines), strict=True) if rx.search(rest) and (t is None or abs(ts - t) <= tol)]


TOL = 0.5  # s, an expectation without its own
CONTEXT_S = 10.0  # s of the channel shown around a failed expectation


def in_force(lines: list[str], at: str, tol: float) -> list[str]:
  """The lines in force over at +- tol: the last one at or before the span's start, then those inside it."""
  t0, t1 = seconds(at) - tol, seconds(at) + tol
  ts = [t for t, _ in events(lines)]
  before = [x for x, t in zip(lines, ts, strict=True) if t <= t0][-1:]
  return before + [x for x, t in zip(lines, ts, strict=True) if t0 < t <= t1]


def check(scenario: dict) -> tuple[list[str], list[str]]:
  """(failed expectations, channels this environment can't replay: replays.skip_reason) of a scenario."""
  name, failed, skipped = scenario["name"], [], []
  for e in scenario["expect"]:
    channel, at, tol, absent = e["channel"], e.get("at"), e.get("tol", TOL), e.get("absent", False)
    if replays.skip_reason(name, channel) is not None:
      skipped.append(channel)
      continue
    lines = replays.REPLAYS[channel](name)
    where = "anywhere" if at is None else f"at {at} +-{tol:g} s"
    if e.get("held"):
      state = in_force(lines, at, tol)
      hits = [x for x in state if re.search(e["event"], x.partition(" ")[2])]
      if (not hits) if absent else (state and len(hits) == len(state)):
        continue
      failed.append(f"{channel}: {'in force' if absent else 'not held'} /{e['event']}/ {where}; in force: {hits if absent else state}")
      continue
    hits = matching(lines, e["event"], at, tol)
    if bool(hits) != absent:
      continue
    shown = hits if absent else lines if at is None else [x for x, (t, _) in zip(lines, events(lines), strict=True)
                                                            if abs(t - seconds(at)) <= CONTEXT_S]
    failed.append(f"{channel}: {'unexpected' if absent else 'no'} /{e['event']}/ {where}; {'got' if absent else 'channel'}: {shown}")
  return failed, skipped
