"""Speed-limit vote guards: one-source and big-drop cases as data, shared by the synthetic vote test (test_speed_limit_vote.py) and the fixture
runner (pinned in expected.json under "_synthetic"), so a weakened expectation shows as a changed row and a changed pin, not as a one-line
assert edit (f712314ab turned the dash-and-nav 40 at 62 mph case into a nav-only one; route 84 51:25 then applied 40 at freeway speed).

Each row: name, the state held 1 s before (dash, nav, OSM mph at the same speed), then (dash, nav, OSM) for hold_s at mph, and the applied
limit (mph) expected at the end. None = no value from that source."""
import datetime

GUARDS = [
  # one source (the dash shows the nav's own limit): a drop at freeway speed holds BIG_DROP_HOLD (10 s)
  ("dash_and_nav_40_at_62_holds", (65, 65, None), 40, 40, None, 62, 3.1, 65),
  ("nav_40_dash_65_at_62_holds", (65, 65, None), 65, 40, None, 62, 3.1, 65),
  ("dash_alone_40_at_62_holds", (65, 65, None), 40, None, None, 62, 3.1, 65),
  ("orange_fwy_40_at_55_holds", (65, 65, None), 40, 40, None, 55, 3.1, 65),  # route 84 51:25, OSM invalid
  ("dash_and_nav_40_at_62_applies_after_big_drop_hold", (65, 65, None), 40, 40, None, 62, 10.1, 40),
  # the car has already slowed under the old limit - big_drop: the short BIG_DROP_CAR_HOLD (3 s)
  ("offramp_30_at_46_applies_after_short_hold", (65, 65, None), 30, 30, None, 46, 3.1, 30),  # b3 19:12
  ("offramp_30_at_46_not_before_short_hold", (65, 65, None), 30, 30, None, 46, 2.9, 65),
  # the maps agree
  ("all_three_40_at_55_applies", (65, 65, 65), 40, 40, 40, 55, 1.1, 40),
]


def run_guard(prior, dash, nav, osm, mph, hold_s) -> int:
  """The applied limit (mph) after the prior state for 1 s and the row's inputs for hold_s, at mph (imperial display, a Sunday: no school hours)."""
  from openpilot.common.constants import CV
  from openpilot.common.realtime import DT_MDL
  from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vote import LOCAL_TZ, SpeedLimitVote

  def ms(x):
    return x * CV.MPH_TO_MS if x else 0.

  sunday = datetime.datetime(2026, 11, 22, 12, 0, tzinfo=LOCAL_TZ)
  v = SpeedLimitVote(DT_MDL)
  r = None
  for inputs, seconds in ((prior, 1.0), ((dash, nav, osm), hold_s)):
    for _ in range(max(1, round(seconds / DT_MDL))):
      r = v.update(ms(inputs[0]), ms(inputs[1]), ms(inputs[2]), False, ms(mph), False, sunday)
  return round(r.limit * CV.MS_TO_MPH)


def guard_lines() -> list[str]:
  return [f"{name} -> {run_guard(prior, d, n, o, mph, hold)}" for name, prior, d, n, o, mph, hold, _ in GUARDS]
