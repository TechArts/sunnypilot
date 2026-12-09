"""GV70 fixture regression runner: replays every applicable fixture through the current code and compares to the pinned outputs.

  cd sp-port && source .venv/bin/activate && export PYTHONPATH=$PWD:$PWD/opendbc_repo
  python -m openpilot.selfdrive.test.gv70_fixtures.run [names ...] [--update] [-j N]

Planner / card side (replays.py) is pinned in expected.json next to this file; the opendbc CAN side (long MAIN, distance pop-up, button holds,
nav limit: opendbc/sunnypilot/car/hyundai/tests/recorded.py) in that module's recorded_expected.json, so a behaviour change and its pins land
in the same commit of the repo that holds the code. The fixtures come from $GV70_FIXTURES (default ~/workspace/comma/fixtures). Prints a
unified diff per changed (fixture, replay) and exits 1 on any; --update rewrites the pins (only the named fixtures when names are given)."""
import argparse
import difflib
import json
import os
import sys
import time
from concurrent.futures import ProcessPoolExecutor

from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays

EXPECTED_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "expected.json")


def load_expected(path: str = EXPECTED_PATH) -> dict:
  if not os.path.exists(path):
    return {}
  with open(path) as f:
    return json.load(f)


def write_expected(results: dict, path: str = EXPECTED_PATH) -> None:
  with open(path, "w") as f:
    json.dump(results, f, indent=1, sort_keys=True)
    f.write("\n")


def replay_fixture(name: str) -> tuple[str, dict]:
  return name, {r: replays.REPLAYS[r](name) for r in replays.applicable(name)}


def _opendbc_replay_fixture(name: str) -> tuple[str, dict]:
  from opendbc.car.carlog import carlog
  from opendbc.sunnypilot.car.hyundai.tests import recorded
  carlog.setLevel("ERROR")  # the parser's per-message timeouts while a window warms up: noise next to the diff
  return name, recorded.replay_all([name]).get(name, {})


def compute(names: list[str], jobs: int) -> tuple[dict, dict]:
  from opendbc.sunnypilot.car.hyundai.tests import recorded
  can_names = [n for n in names if recorded.applicable(n)]
  with ProcessPoolExecutor(jobs) as ex:
    sp = {n: r for n, r in ex.map(replay_fixture, names) if r}
    odbc = {n: r for n, r in ex.map(_opendbc_replay_fixture, can_names) if r}
  return sp, odbc


def diff(label: str, got: dict, want: dict, names: list[str] | None, skip=None) -> list[str]:
  """Changed, new and vanished (fixture, replay) pins; with names only those fixtures are compared. skip(fixture, replay) -> reason: a
  pinned replay this environment can't compare (replays.skip_reason), listed as skipped, not changed."""
  out = []
  keys = sorted(set(got) | {k for k in want if names is None or k in names})
  for fixture in keys:
    g, w = got.get(fixture, {}), want.get(fixture, {})
    for replay in sorted(set(g) | set(w)):
      reason = skip(fixture, replay) if skip is not None and replay in w else None
      if reason is not None:
        out.append(f"~~~ {label} {fixture}/{replay}: skipped, {reason} ({len(w[replay])} pinned lines)")
      elif replay not in w:
        out.append(f"--- {label} {fixture}/{replay}: not pinned ({len(g[replay])} lines)")
      elif replay not in g:
        out.append(f"--- {label} {fixture}/{replay}: pinned but no longer replayed")
      elif g[replay] != w[replay]:
        out += [f"--- {label} {fixture}/{replay}"] + list(difflib.unified_diff(w[replay], g[replay], "expected", "got", lineterm="", n=1))
  return out


def main(argv=None) -> int:
  ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
  ap.add_argument("names", nargs="*", help="fixtures (default: all in index.json)")
  ap.add_argument("--update", action="store_true", help="rewrite the pinned outputs")
  ap.add_argument("--expected", default=EXPECTED_PATH, help="the sp-port pins file (default: expected.json next to this file)")
  ap.add_argument("-j", "--jobs", type=int, default=os.cpu_count() or 4)
  args = ap.parse_args(argv)
  os.environ.setdefault(fixtures.ENV, os.path.expanduser("~/workspace/comma/fixtures"))
  from opendbc.sunnypilot.car.hyundai.tests import recorded

  t = time.monotonic()
  idx = fixtures.index()
  unknown = [n for n in args.names if n not in idx]
  if unknown:
    print(f"unknown fixtures: {', '.join(unknown)}", file=sys.stderr)
    return 2
  names = args.names or list(idx)
  sp, odbc = compute(names, args.jobs)
  want_sp, want_odbc = load_expected(args.expected), recorded.load_expected()
  only = args.names or None

  def skip(fixture: str, replay: str) -> str | None:
    return replays.skip_reason(fixture, replay) if fixture in idx else None

  lines = diff("sp-port", sp, want_sp, only, skip) + diff("opendbc", odbc, want_odbc, only)

  if args.update:
    # the pins this environment skips stay as they were (and none are made for them)
    for fixture in names:
      kept = {**{r: v for r, v in want_sp.get(fixture, {}).items() if skip(fixture, r) is not None},
              **{r: v for r, v in sp.get(fixture, {}).items() if skip(fixture, r) is None}}
      if kept:
        sp[fixture] = kept
      else:
        sp.pop(fixture, None)
    if only:
      sp = {**{k: v for k, v in want_sp.items() if k not in only}, **sp}
      odbc = {**{k: v for k, v in want_odbc.items() if k not in only}, **odbc}
    write_expected(sp, args.expected)
    recorded.write_expected(odbc)

  replayed = set(sp) | set(odbc)
  checks = sum(len(v) for v in sp.values()) + sum(len(v) for v in odbc.values())
  events = sum(len(x) for v in sp.values() for x in v.values()) + sum(len(x) for v in odbc.values() for x in v.values())
  changed = sum(1 for x in lines if x.startswith(("--- sp-port ", "--- opendbc ")))
  skipped = sum(1 for x in lines if x.startswith("~~~ "))
  print("\n".join(lines))
  rewritten = ", pins rewritten" if args.update else ""
  summary = f"{len(replayed)} fixtures replayed, {checks} checks ({events} pinned lines), {changed} changed, {skipped} skipped{rewritten}"
  print(f"{summary}, {time.monotonic() - t:.1f} s")
  return 0 if args.update or not changed else 1


if __name__ == "__main__":
  sys.exit(main())
