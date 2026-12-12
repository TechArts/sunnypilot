"""The scenario database (scenarios.py): recorded drive windows labelled with what should happen and when, replayed through the fork's code
(replays.py). An expectation holds when its channel has a line matching its regex within tol s of its time (anywhere without one), or has
none when it is `absent`. A `held` one is on the state the channel's lines describe (each line holds until the next): every line in force
over at +- tol (the last one before the span and those in it) matches, or with `absent` none does. A scenario the current code fails is
known_bad: an expected failure, so the database keeps the gap and a fix shows as an unexpected success (then drop its known_bad). Skipped
without $GV70_FIXTURES; expectations on the map lookup (replays.MAP_CHANNELS, and replays.PLAN_CHANNELS on a fixture with gpsLocationSP) without
$GV70_SIGNALS."""
import re
import unittest

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.scenarios import SCENARIOS
from openpilot.selfdrive.test.gv70_fixtures.testing import events, matching, needs_fixtures, seconds

KINDS = {"green_start", "lead_start", "stop_sign_stop", "stop_sign_too_fast", "stop_sign_cross_traffic", "stop_then_start", "red_stop",
         "red_late", "yellow_stop", "yellow_go", "green_pass", "open_road_gain", "red_relaunch", "red_follow_lead", "far_lead_gain",
         "stop_sign_ok", "red_cue_good", "speed_limit_school", "over_speed_false", "wrong_head",
         "fault", "lead_depart_chime", "stop_sign_false_cue", "over_speed_true", "cruise_button", "pause_resume", "main_not_accepted",
         "speed_limit_vote", "follow_alert", "red_cue_silent", "stop_sign_cue", "brake_now", "early_stop", "green_queue", "shutdown_banner"}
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


class TestScenarioSchema(unittest.TestCase):
  def test_fields(self):
    bad = []
    for i, s in enumerate(SCENARIOS):
      who = f"#{i} {s.get('name')}"
      if s.get("kind") not in KINDS:
        bad.append(f"{who}: kind {s.get('kind')!r}")
      if not s.get("expect"):
        bad.append(f"{who}: no expect")
      if not isinstance(s.get("known_bad"), (str, type(None))):
        bad.append(f"{who}: known_bad must be a reason or None")
      for f in s.get("truth", []):
        if not (isinstance(f.get("what"), str) and re.fullmatch(r"\d+:\d\d(\.\d+)?", f.get("at", ""))):
          bad.append(f"{who}: truth {f}")
      for e in s.get("expect", []):
        if e.get("channel") not in replays.REPLAYS:
          bad.append(f"{who}: channel {e.get('channel')!r}")
        try:
          re.compile(e.get("event", ""))
        except re.error as err:
          bad.append(f"{who}: event {e.get('event')!r}: {err}")
        if e.get("at") is not None and not re.fullmatch(r"\d+:\d\d(\.\d+)?", e["at"]):
          bad.append(f"{who}: at {e['at']!r}")
        if e.get("held") and e.get("at") is None:
          bad.append(f"{who}: a held expectation needs at")
    assert not bad, "\n".join(bad)


@needs_fixtures
class TestScenarios(OpenpilotTestCase):
  def test_every_scenario_has_its_fixture(self):
    missing = sorted({s["name"] for s in SCENARIOS} - set(fixtures.index()))
    assert not missing, f"not in $GV70_FIXTURES/index.json: {missing}"

  def _check(self, scenario: dict) -> None:
    failed, skipped = check(scenario)
    if skipped and (scenario.get("known_bad") or len(skipped) == len(scenario["expect"])):
      self.skipTest(f"can't replay here: {sorted({f'{c} ({replays.skip_reason(scenario['name'], c)})' for c in skipped})}")
    assert not failed, f"{scenario['name']} ({scenario['kind']}):\n" + "\n".join(failed)

  @parameterized.expand(sorted((s for s in SCENARIOS if not s.get("known_bad")), key=lambda s: s["name"]), ids=lambda s: s["name"])
  def test_scenario(self, scenario):
    self._check(scenario)

  @parameterized.expand(sorted((s for s in SCENARIOS if s.get("known_bad")), key=lambda s: s["name"]), ids=lambda s: s["name"])
  def test_known_bad(self, scenario):
    self._check(scenario)


# known_bad cases as expected failures: a pass is reported as an unexpected success
for _name in [n for n in vars(TestScenarios) if n.startswith("test_known_bad_")]:
  setattr(TestScenarios, _name, unittest.expectedFailure(getattr(TestScenarios, _name)))
