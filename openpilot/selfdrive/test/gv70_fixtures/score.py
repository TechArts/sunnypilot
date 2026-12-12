"""Scores a build on the scenario database: every scenario's expectations replayed through this checkout's code (test_scenarios.check),
summed per kind, saved as one JSON per run and compared with the previous run of the same label. Use it to rank branches and experiments
on the same test set: pass --scenarios to load the database from another checkout (the newest one), so an older branch is scored on the
same scenarios as the newest.

  cd <checkout> && source .venv/bin/activate && export PYTHONPATH=$PWD GV70_FIXTURES=~/workspace/comma/fixtures \
    GV70_SIGNALS=~/workspace/comma/out/map-signals/signals_la.npz
  python -m openpilot.selfdrive.test.gv70_fixtures.score [--label NAME] [--scenarios PATH/scenarios.py] [--out DIR] [names ...]

Score: a scenario passes when all its expectations hold (known_bad ones count as failed until they pass: a fixed gap raises the score).
Expectations that can't run here (replays.skip_reason) are left out of both sides. Units: an entry of the database (one moment and one
kind) is a check; a moment (a scenario name, one or more kinds) passes when all its scored checks pass. Writes <out>/<label>/<UTC time>.json
(with the database's identity: sha256 of scenarios.py and its counts), appends a row to <out>/SCOREBOARD.md (the build cell names the
database) and to <out>/SCOREBOARD-db-<sha>.md (one table per database, every unit named); prints the per-kind table and every check whose
result changed since the label's last run."""
import argparse
import glob
import hashlib
import importlib.util
import json
import os
import subprocess
import time
from collections import defaultdict

from openpilot.selfdrive.test.gv70_fixtures import fixtures
from openpilot.selfdrive.test.gv70_fixtures.test_scenarios import check

OUT = os.path.expanduser("~/workspace/comma/out/scores")


def scenarios_path(path: str | None) -> str:
  if path is not None:
    return path
  from openpilot.selfdrive.test.gv70_fixtures import scenarios
  assert scenarios.__file__ is not None
  return scenarios.__file__


def load_scenarios(path: str | None) -> list[dict]:
  if path is None:
    from openpilot.selfdrive.test.gv70_fixtures.scenarios import SCENARIOS
    return SCENARIOS
  spec = importlib.util.spec_from_file_location("scenario_db", path)
  assert spec is not None and spec.loader is not None, f"can't load {path}"
  mod = importlib.util.module_from_spec(spec)
  spec.loader.exec_module(mod)
  return mod.SCENARIOS


def db_id(path: str, scenarios: list[dict]) -> dict:
  """The database scored: the sha256 of its file's bytes (a comment edit is a new database) and its size in entries (checks), moments and expectations."""
  with open(path, "rb") as f:
    sha = hashlib.sha256(f.read()).hexdigest()
  return {"sha256": sha, "entries": len(scenarios), "moments": len({s["name"] for s in scenarios}),
          "expectations": sum(len(s["expect"]) for s in scenarios)}


def build_id() -> dict:
  def git(*a):
    return subprocess.run(["git", *a], capture_output=True, text=True, cwd=os.path.dirname(os.path.abspath(__file__))).stdout.strip()
  return {"branch": git("rev-parse", "--abbrev-ref", "HEAD"), "sha": git("rev-parse", "--short=9", "HEAD"),
          "dirty": bool(git("status", "--porcelain", "--untracked-files=no"))}


def score(scenarios: list[dict]) -> dict:
  have = set(fixtures.index())
  rows = {}
  for s in sorted(scenarios, key=lambda s: s["name"]):  # a moment's kinds in a row: replays._sim keeps one moment's replay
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
  return {"kinds": dict(kinds), "total": total, "units": units(rows)}


def units(rows: dict) -> dict:
  """[passed, scored] per unit: moments (all their scored checks pass), checks, expectations (ok, ran) and the known_bad checks."""
  moments: dict[str, bool] = {}
  scored = [(key, r) for key, r in rows.items() if r["result"] in ("pass", "fail")]
  for key, r in scored:
    name = key.split("|")[0]
    moments[name] = moments.get(name, True) and r["result"] == "pass"
  known_bad = [r for _, r in scored if r["known_bad"]]
  return {"moments": [sum(moments.values()), len(moments)], "checks": [sum(r["result"] == "pass" for _, r in scored), len(scored)],
          "expectations": [sum(r["expect_ok"] for _, r in scored), sum(r["expect_ran"] for _, r in scored)],
          "known_bad": [sum(r["result"] == "pass" for r in known_bad), len(known_bad)],
          "not_scored": {res: sum(r["result"] == res for r in rows.values()) for res in ("skipped", "no_fixture")}}


def main() -> None:
  ap = argparse.ArgumentParser()
  ap.add_argument("--label")
  ap.add_argument("--scenarios")
  ap.add_argument("--out", default=OUT)
  ap.add_argument("names", nargs="*")
  a = ap.parse_args()
  db_path = scenarios_path(a.scenarios)
  db = load_scenarios(a.scenarios)
  scenarios = [s for s in db if not a.names or s["name"] in a.names]
  bid = build_id()
  label = a.label or f"{bid['branch']}@{bid['sha']}{'+dirty' if bid['dirty'] else ''}"
  rows = score(scenarios)
  summ = summary(rows)
  run = {"label": label, "build": bid, "scenarios_from": a.scenarios or "checkout", "db": db_id(db_path, db), "names": a.names,
         "at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()), "summary": summ, "rows": rows}
  d = os.path.join(a.out, label.replace("/", "_"))
  os.makedirs(d, exist_ok=True)
  prev = sorted(glob.glob(f"{d}/*.json"))
  with open(f"{d}/{run['at'].replace(':', '')}.json", "w") as f:
    json.dump(run, f, indent=1)
  t, u, dbi = summ["total"], summ["units"], run["db"]
  sha = dbi["sha256"][:8]
  print(f"{label}: scenarios {t[0]}/{t[1]}, expectations {t[2]}/{t[3]}")
  print(f"  moments {u['moments'][0]}/{u['moments'][1]} · checks {u['checks'][0]}/{u['checks'][1]} · expectations "
        f"{u['expectations'][0]}/{u['expectations'][1]} · known_bad passing {u['known_bad'][0]}/{u['known_bad'][1]} · "
        f"db {sha} ({dbi['entries']} entries, {dbi['moments']} moments, {dbi['expectations']} expectations)")
  for kind, k in sorted(summ["kinds"].items()):
    print(f"  {kind:26s} {k[0]:3d}/{k[1]:<3d} expectations {k[2]}/{k[3]}")
  if prev:
    with open(prev[-1]) as f:
      prev_run = json.load(f)
    old = prev_run["rows"]
    if prev_run.get("db", {}).get("sha256", "")[:8] != sha:
      print(f"  warning: the label's last run scored another database ({prev_run.get('db', {}).get('sha256', 'unknown')[:8]})")
    for key, r in sorted(rows.items()):
      was = old.get(key, {}).get("result")
      if was != r["result"]:
        print(f"  changed {key}: {was} -> {r['result']}")
  if a.names:  # a subset is not a score of the database: no scoreboard rows
    return
  build = f"{bid['branch']} {bid['sha']}{' dirty' if bid['dirty'] else ''}"
  board = os.path.join(a.out, "SCOREBOARD.md")
  new = not os.path.exists(board)
  with open(board, "a", encoding="utf-8") as f:
    if new:
      f.write("| at (UTC) | label | build | scenarios | expectations |\n|---|---|---|---|---|\n")
    f.write(f"| {run['at']} | {label} | {build} · db {sha} | {t[0]}/{t[1]} | {t[2]}/{t[3]} |\n")
  db_board = os.path.join(a.out, f"SCOREBOARD-db-{sha}.md")
  new = not os.path.exists(db_board)
  with open(db_board, "a", encoding="utf-8") as f:
    if new:
      f.write(f"# Scores on scenario database {sha}: {dbi['entries']} entries (checks), {dbi['moments']} moments, "
              f"{dbi['expectations']} expectations\n\n"
              "| at (UTC) | label | build | moments | checks | expectations (ran) | known_bad passing | skipped / no fixture |\n"
              "|---|---|---|---|---|---|---|---|\n")
    f.write(f"| {run['at']} | {label} | {build} | {u['moments'][0]}/{u['moments'][1]} | {u['checks'][0]}/{u['checks'][1]} | "
            f"{u['expectations'][0]}/{u['expectations'][1]} | {u['known_bad'][0]}/{u['known_bad'][1]} | "
            f"{u['not_scored']['skipped']} / {u['not_scored']['no_fixture']} |\n")


if __name__ == "__main__":
  main()
