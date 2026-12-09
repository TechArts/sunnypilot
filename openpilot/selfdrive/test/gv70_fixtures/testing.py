"""Helpers for the tests that assert behaviour on the fixtures (next to their synthetic tests): the skip decorator and the line parsers."""
import re
import unittest

from openpilot.selfdrive.test.gv70_fixtures import fixtures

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


def near(lines: list[str], mmss: str, word: str, tol: float = 0.15) -> bool:
  """A line containing word within tol s of m:ss.s."""
  t = seconds(mmss)
  return any(abs(ts - t) <= tol and word in rest for ts, rest in events(lines))


def matching(lines: list[str], pattern: str, mmss: str | None = None, tol: float = 0.15) -> list[str]:
  """The lines whose detail matches the regex (re.search), within tol s of m:ss.s when one is given."""
  rx, t = re.compile(pattern), None if mmss is None else seconds(mmss)
  return [line for line, (ts, rest) in zip(lines, events(lines), strict=True) if rx.search(rest) and (t is None or abs(ts - t) <= tol)]
