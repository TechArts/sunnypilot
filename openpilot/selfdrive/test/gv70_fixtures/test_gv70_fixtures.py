"""The pinned GV70 fixture replays (expected.json) as unittest cases: one per (fixture, replay); skipped without $GV70_FIXTURES.
An expected value only changes through `python -m openpilot.selfdrive.test.gv70_fixtures.run --update`, so a behaviour change shows as a
diff of expected.json in review."""
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.run import diff, load_expected
from openpilot.selfdrive.test.gv70_fixtures.testing import needs_fixtures

EXPECTED = load_expected()
CASES = [(f, r) for f, by_replay in sorted(EXPECTED.items()) for r in sorted(by_replay)]

# fixtures kept for the notes' own studies (safety_replay, lane position, driver monitoring, lag scans): no replay pins them
STUDY_ONLY = {"t24_84_6721", "t24_84_7232", "t24_55_seg2_3", "departure_91_1934", "curve_4d_seg15", "dm_48_3752", "lag_84_33"}


@needs_fixtures
class TestGV70Fixtures(OpenpilotTestCase):
  @parameterized.expand(CASES, ids=lambda fixture, replay: f"{fixture}_{replay}")
  def test_replay(self, fixture, replay):
    if (reason := replays.skip_reason(fixture, replay)) is not None:
      self.skipTest(f"{fixture}/{replay} is pinned but can't be replayed here: {reason}")
    got = replays.REPLAYS[replay](fixture)
    assert got == EXPECTED[fixture][replay], "\n".join(diff("sp-port", {fixture: {replay: got}}, {fixture: {replay: EXPECTED[fixture][replay]}}, None))

  def test_every_applicable_replay_is_pinned(self):
    missing = [(n, r) for n in fixtures.index() for r in replays.applicable(n) if r not in EXPECTED.get(n, {})]
    assert not missing, f"not pinned (run ... gv70_fixtures.run --update): {missing}"

  def test_every_fixture_is_routed(self):
    """A new fixture whose name prefix no applicable() knows would silently get no replay. One whose pins all need what this environment
    lacks (replays.skip_reason: $GV70_SIGNALS, a clip) is routed elsewhere."""
    from opendbc.sunnypilot.car.hyundai.tests import recorded
    unrouted = {n for n in fixtures.index() if not replays.applicable(n) and not recorded.applicable(n) and
                not any(replays.skip_reason(n, r) is not None for r in EXPECTED.get(n, {}))}
    assert unrouted == STUDY_ONLY, f"route in replays.py / recorded.py, or add to STUDY_ONLY: {sorted(unrouted ^ STUDY_ONLY)}"
