"""The pinned GV70 fixture replays (expected.json) as pytest cases: one per (fixture, replay); skipped without $GV70_FIXTURES.
An expected value only changes through `python -m openpilot.selfdrive.test.gv70_fixtures.run --update`, so a behaviour change shows as a
diff of expected.json in review."""
import pytest

from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.run import diff, load_expected
from openpilot.selfdrive.test.gv70_fixtures.testing import needs_fixtures

EXPECTED = load_expected()
CASES = [(f, r) for f, by_replay in sorted(EXPECTED.items()) for r in sorted(by_replay)]


@needs_fixtures
@pytest.mark.parametrize("fixture,replay", CASES)
def test_replay(fixture, replay):
  got = replays.REPLAYS[replay](fixture)
  assert got == EXPECTED[fixture][replay], "\n".join(diff("sp-port", {fixture: {replay: got}}, {fixture: {replay: EXPECTED[fixture][replay]}}, None))


@needs_fixtures
def test_every_applicable_replay_is_pinned():
  missing = [(n, r) for n in fixtures.index() for r in replays.applicable(n) if r not in EXPECTED.get(n, {})]
  assert not missing, f"not pinned (run ... gv70_fixtures.run --update): {missing}"
