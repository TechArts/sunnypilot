"""Behaviour asserted on the recorded GV70 drives that scans a whole fixture (every follow alert, every crawl, every radar frame of a
launch, the plan's aTarget over a stretch). A channel line near a time is a scenario expectation (scenarios.py), not a test here.
Skipped without $GV70_FIXTURES."""
from openpilot.common.constants import CV
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import EARLY_STOP_HOLD_LEAD_SPEED, EARLY_STOP_LEAD_DIST, EARLY_STOP_SPEED
from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.testing import events, needs_fixtures, seconds


FOLLOW_FIXTURES = ["mainlong_ab_0115", "mainlong_ab_0543", "mainlong_b2_1726", "mainlong_b3_0322", "mainlong_b5_0256", "sloffset_b2_2212"]


def _alert_offsets(name):
  return [int(rest.split()[-2]) for _, rest in events(replays.REPLAYS["follow_alert"](name))
          if rest.startswith(("Following the speed limit +", "Following the speed limit -"))]


@needs_fixtures
class TestFollowAlertRecorded(OpenpilotTestCase):
  """The replayed card (VCruiseHelper + SpeedLimitFollow) publishes the offset, the planner raises the event, the alert text reads it."""

  def test_alert_never_over_30(self):
    for name in FOLLOW_FIXTURES:
      assert all(abs(n) <= 30 for n in _alert_offsets(name)), name

  def test_alert_offset_is_the_published_offset(self):
    for name in FOLLOW_FIXTURES:
      follow = [(t, int(rest.split()[1])) for t, rest in events(replays.REPLAYS["follow"](name)) if rest.split()[1] != "off"]
      for t, rest in events(replays.REPLAYS["follow_alert"](name)):
        if rest.startswith("Following the speed limit") and "none known" not in rest:
          published = [n for ft, n in follow if ft <= t][-1]
          assert int(rest.split()[-2]) == published, (name, t, rest)


CRAWLS = ["crawl_ae_0425", "crawl_af_0638", "crawl_29_0256", "relaunch_63_2538", "relaunch_66_0329", "relaunch_66_0215", "earlystop_b2_1757",
          "earlystop_b2_2404", "earlystop_b3_0444", "earlystop_b3_0521"]
LAUNCHES = ["launch1", "launch2", "launch3", "launch_4a_0551", "launch_66_0707", "launch_7d_1944", "launch_7d_2048", "launch_7d_2153",
            "gasrelease_91_2803"]


def latched_intervals(name):
  """[(fire t, release t or inf)] of the replayed early stop."""
  out = []
  for t, rest in events(replays.REPLAYS["early_stop"](name)):
    if rest.startswith("fires"):
      out.append([t, float("inf")])
    elif out:
      out[-1][1] = t
  return out


@needs_fixtures
class TestEarlyStopRecorded(OpenpilotTestCase):
  """The replayed planner's early stop on the recorded stops (open loop: the recorded vEgo, modelV2 and lead, its own aTarget)."""

  @parameterized.expand(CRAWLS)
  def test_enters_stopping_on_every_crawl(self, name):
    ev = events(replays.REPLAYS["early_stop"](name))
    assert ev and ev[0][1].startswith("fires") and float(ev[0][1].split()[-1]) <= EARLY_STOP_SPEED

  @parameterized.expand(LAUNCHES)
  def test_never_holds_a_launch_behind_a_lead_that_drives_off(self, name):
    # a stop before a launch may latch, and so may a launch into a lead that is still stopped (7d 19:48.0: the car pulled up at 1.3 m/s^2 to
    # a lead 4.5 m ahead at 0.0-0.2 m/s while the model planned the stop). Once the close lead moves at the hold's lead speed, never held.
    held = latched_intervals(name)
    for t, w, m in fixtures.events(name):
      lead = m.leadOne if w == "radarState" else None
      if lead is not None and lead.present and lead.dRel < EARLY_STOP_LEAD_DIST and lead.vLead >= EARLY_STOP_HOLD_LEAD_SPEED:
        # one planner frame for the gate to see this radar frame
        assert not any(a <= t - 0.1 and t < b for a, b in held), f"{name}: held at {fixtures.fmt(t)}, lead {lead.dRel:.1f} m at {lead.vLead:.2f}"


def plan_in(name: str, t0: float, t1: float, min_mph: float = 0.0) -> list[float]:
  """The replayed planner's aTarget (open loop, replays.plan) between route seconds t0 and t1, above min_mph."""
  return [a for t, v, a in replays.plan(name) if t0 <= t <= t1 and v * CV.MS_TO_MPH >= min_mph]


@needs_fixtures
class TestCruiseGainRecorded(OpenpilotTestCase):
  """cruise_gain.py on the clear-road stretches where the model crawled toward the set speed (3d boost on, 3f boost off)."""

  @parameterized.expand([("slowgain_dd_0255", "2:56", "3:12"), ("slowgain_dc_0843", "8:44", "8:59"), ("slowgain_da_1226", "12:27", "12:36"),
                         ("slowgain_de_0112", "1:13", "1:20"), ("slowgain_de_0438", "4:39", "5:10")])
  def test_gains_steadily_toward_the_set_speed(self, name, a, b):
    # 3f's model alone: medians +0.03 to +0.2; the gain fades back where the model starts to slow (de 1:18: -0.03 to -0.13)
    plan = sorted(plan_in(name, seconds(a), seconds(b), min_mph=10.0))
    assert plan and plan[len(plan) // 2] >= 0.5, f"{name}: median {plan[len(plan) // 2]:+.2f}"

  def test_launch_behind_a_lead_pulling_away_stays_moderate(self):
    # dd 6:22: plan +1.75 (lead0, with the boost), the car +2.33
    assert max(plan_in("launch_dd_0622", seconds("6:22.6"), seconds("6:27.7"), min_mph=10.0)) <= 1.1


@needs_fixtures
class TestBrakingLeadRecorded(OpenpilotTestCase):
  def test_brakes_early_for_the_slowing_lead(self):
    # da 14:44: logged -0.95 at 14:42-14:44, the driver -3.6; the braking-lead rule asks -1.9 or more by 14:42
    assert min(plan_in("late_da_1444", seconds("14:41"), seconds("14:42"))) <= -1.9
