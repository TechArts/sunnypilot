"""Recorded GV70 CAN windows replayed through the current code, compared to the pinned lines in recorded_expected.json.

Needs the fixtures (env GV70_FIXTURES) and openpilot's LogReader; skipped otherwise. A behaviour change shows as a diff of the pinned lines:
regenerate them with `python -c "from opendbc.sunnypilot.car.hyundai.tests import recorded as r; r.write_expected(r.replay_all())"`.
"""
import difflib
import json
import os

import pytest

from opendbc.sunnypilot.car.hyundai.tests import recorded

with open(recorded.EXPECTED_PATH) as f:
  CASES = [(name, replay) for name, replays in sorted(json.load(f).items()) for replay in sorted(replays)]


@pytest.mark.parametrize("name,replay", CASES, ids=[f"{n}-{r}" for n, r in CASES])
def test_recorded_can(name, replay):
  reason = recorded.skip_reason()
  if reason:
    pytest.skip(reason)
  if not os.path.isdir(os.path.join(recorded.fixtures_root(), name)):
    pytest.skip(f"fixture {name} not in GV70_FIXTURES")
  expected = recorded.load_expected()[name][replay]
  got = recorded.REPLAYS[replay](name)
  if got != expected:
    diff = "\n".join(difflib.unified_diff(expected, got, "expected", "replayed", lineterm=""))
    pytest.fail(f"{name} {replay} differs from recorded_expected.json:\n{diff}")
