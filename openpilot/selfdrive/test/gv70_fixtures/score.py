"""Scores a build on the scenario database: every scenario's expectations replayed through this checkout's code (test_scenarios.check),
summed per kind, saved as one JSON per run and compared with the previous run of the same label. Use it to rank branches and experiments
on the same test set: pass --scenarios to load the database from another checkout (the newest one), so an older branch is scored on the
same scenarios as the newest.

  cd <checkout> && source .venv/bin/activate && export PYTHONPATH=$PWD GV70_FIXTURES=~/workspace/comma/fixtures \
    GV70_SIGNALS=~/workspace/comma/out/map-signals/signals_la.npz
  python -m openpilot.selfdrive.test.gv70_fixtures.score [--label NAME] [--scenarios PATH/scenarios.py] [--out DIR] [names ...]

Score: a scenario passes when all its expectations hold (known_bad ones count as failed until they pass: a fixed gap raises the score).
Expectations that can't run here (replays.skip_reason) are left out of both sides. Writes <out>/<label>/<UTC time>.json and appends a row
to <out>/SCOREBOARD.md; prints the per-kind table and every scenario whose result changed since the label's last run."""
import argparse
import glob
import importlib.util
import json
import os
import subprocess
import time
from collections import defaultdict

from openpilot.selfdrive.test.gv70_fixtures import fixtures
from openpilot.selfdrive.test.gv70_fixtures.test_scenarios import check

OUT = os.path.expanduser("~/workspace/comma/out/scores")


def load_scenarios(path: str | None) -> list[dict]:
  if path is None:
    from openpilot.selfdrive.test.gv70_fixtures.scenarios import SCENARIOS
    return SCENARIOS
  spec = importlib.util.spec_from_file_location("scenario_db", path)
  assert spec is not None and spec.loader is not None, f"can't load {path}"
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod.SCENARIOS


def build_id() -> dict:
  def git(*a):
    return subprocess.run(["git", *a], capture_output=True, text=True, cwd=os.path.dirname(os.path.abspath(__file__))).stdout.strip()
  return {"branch": git("rev-parse", "--abbrev-ref", "HEAD"), "sha": git("rev-parse", "--short=9", "HEAD"),
          "dirty": bool(git("status", "--porcelain", "--untracked-files=no"))}


def score(scenarios: list[dict]) -> dict:
  have = set(fixtures.index())
  rows = {}
  for s in scenarios:
    key = f"{s['name']}|{s['kind']}"
    if s["name"] not in have:
      rows[key] = {"kind": s["kind"], "result": "no_fixture"}
      continue
    failed, skipped = check(s)
    ran = len(s["expect"]) - len(skipped)
    if ran == 0:
      rows[key] = {"kind": s["kind"], "result": "skipped"}
      continue
    rows[key] = {"kind": s["kind"], "result": "fail" if failed else "pass", "expect_ok": ran - len(failed), "expect_ran": ran,
                 "known_bad": bool(s.get("known_bad")), "failed": failed}
  return rows


def summary(rows: dict) -> dict:
  kinds = defaultdict(lambda: [0, 0, 0, 0])  # scenarios passed, scored, expectations ok, ran
  for r in rows.values():
    if r["result"] in ("pass", "fail"):
      k = kinds[r["kind"]]
      k[0] += r["result"] == "pass"
      k[1] += 1
      k[2] += r["expect_ok"]
      k[3] += r["expect_ran"]
  total = [sum(k[i] for k in kinds.values()) for i in range(4)]
  return {"kinds": dict(kinds), "total": total}


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--label")
  ap.add_argument("--scenarios")
  ap.add_argument("--out", default=OUT)
  ap.add_argument("names", nargs="*")
  a = ap.parse_args()
  scenarios = [s for s in load_scenarios(a.scenarios) if not a.names or s["name"] in a.names]
  bid = build_id()
  label = a.label or f"{bid['branch']}@{bid['sha']}{'+dirty' if bid['dirty'] else ''}"
  rows = score(scenarios)
  summ = summary(rows)
  run = {"label": label, "build": bid, "scenarios_from": a.scenarios or "checkout", "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
         "summary": summ, "rows": rows}
  d = os.path.join(a.out, label.replace("/", "_"))
  os.makedirs(d, exist_ok=True)
  prev = sorted(glob.glob(f"{d}/*.json"))
  with open(f"{d}/{run['at'].replace(':', '')}.json", "w") as f:
    json.dump(run, f, indent=1)
  t = summ["total"]
  print(f"{label}: scenarios {t[0]}/{t[1]}, expectations {t[2]}/{t[3]}")
  for kind, k in sorted(summ["kinds"].items()):
    print(f"  {kind:26s} {k[0]:3d}/{k[1]:<3d} expectations {k[2]}/{k[3]}")
  if prev:
    with open(prev[-1]) as f:
      old = json.load(f)["rows"]
    for key, r in sorted(rows.items()):
      was = old.get(key, {}).get("result")
      if was != r["result"]:
        print(f"  changed {key}: {was} -> {r['result']}")
  board = os.path.join(a.out, "SCOREBOARD.md")
  new = not os.path.exists(board)
  with open(board, "a") as f:
    if new:
      f.write("| at (UTC) | label | build | scenarios | expectations |\n|---|---|---|---|---|\n")
    f.write(f"| {run['at']} | {label} | {bid['branch']} {bid['sha']}{' dirty' if bid['dirty'] else ''} | {t[0]}/{t[1]} | {t[2]}/{t[3]} |\n")


if __name__ == "__main__":
  main()
