"""Behaviour asserted on the recorded GV70 drives: the replays (replays.py) of each fixture through the vote, the speed-limit follow and its
alert, the over-speed chime, the lead-depart chime, the red-light and stop-sign cues and the early stop. Skipped without $GV70_FIXTURES.
The synthetic tests of each feature live next to it; expected.json pins the full replay output."""
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from openpilot.selfdrive.controls.lib.longitudinal_planner import EARLY_STOP_HOLD_LEAD_SPEED, EARLY_STOP_LEAD_DIST, EARLY_STOP_SPEED
from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.testing import events, near, needs_fixtures, seconds
from openpilot.sunnypilot.selfdrive.controls.lib import e2e_alerts_helper


def applied(name: str) -> list[tuple[float, int, str]]:
  """(route s, applied limit mph, line) of every change of the vote replayed on the fixture's dash / nav / OSM."""
  return [(t, int(rest.split()[1]), rest) for t, rest in events(replays.REPLAYS["vote"](name))]


@needs_fixtures
class TestVoteRecorded(OpenpilotTestCase):
  def test_offramp_30_after_the_short_hold_not_10s(self):
    # b3 19:12, dash and nav 30, no OSM, the car already at 46 mph: the logged build held 65 until 19:21.7
    assert [x[1] for x in applied("offramp_b3_1912")] == [65, 30]
    assert near(replays.REPLAYS["vote"]("offramp_b3_1912"), "19:14.7", "limit 30")

  def test_nav_snap_holds_65_until_the_car_has_slowed(self):
    # route 84 51:25, Orange Fwy: dash and nav 40, OSM invalid; the logged build applied 40 at 51:19.4 at freeway speed
    ch = applied("navsnap_84_5125")
    assert [x[1] for x in ch] == [65, 40]
    assert ch[1][0] >= 51 * 60 + 31.3 and "at 50 mph" in ch[1][2]

  def test_nav_only_drop_never_applies(self):
    # route 84 47:51: the nav's 40 for 1.1 s under the dash's 65
    assert [x[1] for x in applied("navdrop_84_4751")] == [65]

  def test_big_drops(self):
    assert [x[1] for x in applied("bigdrop_91_9051")][:2] == [65, 45]
    assert near(replays.REPLAYS["vote"]("bigdrop_91_9051"), "90:51.3", "limit 45")
    assert [x[1] for x in applied("bigdrop_ac_1707")] == [65, 30]
    assert near(replays.REPLAYS["vote"]("bigdrop_ac_1707"), "17:07.7", "limit 30")

  def test_camera_45_under_osm_65(self):
    assert [x[1] for x in applied("sl_b3_0940")] == [65, 45]
    assert near(replays.REPLAYS["vote"]("sl_b3_0940"), "9:59.5", "limit 45")

  def test_dash_nav_osm_disagreements(self):
    # route 93 Winnetka (OSM 35) and route 84 CA-138 (the dash's 65): one limit for the whole window
    assert [x[1] for x in applied("sl_93_winnetka")] == [35]
    assert [x[1] for x in applied("sl_84_ca138")] == [65]

  def test_school_zones_keep_the_street_limit(self):
    # ab Lassen St (school sign) and 92: the dash and nav 25, OSM 40
    assert [x[1] for x in applied("school_ab_0121")] == [40]
    assert [x[1] for x in applied("school_92_0203")] == [40]

  def test_freeway_exit_is_plain_20_not_a_school_zone(self):
    # 91 94:10: the ramp's nav 20 under OSM 65 at 40 mph
    assert [x[1] for x in applied("schoolramp_91_9410")] == [65, 20]


@needs_fixtures
class TestOverSpeedRecorded(OpenpilotTestCase):
  """Margin 10, the profile's freeway margin (0), the limit in force from the replayed vote and the follow's offset from the replayed follow."""

  def test_no_chime_at_the_follow_speed(self):
    # b2 28:46.9: follow +13 on a freeway 65, the car at openpilot's own set speed
    assert replays.REPLAYS["over_speed"]("overspeed_b2_2846") == []

  @parameterized.expand([("overspeed_b3_1001", "10:01.5"), ("sl_b3_0940", "10:01.5")])
  def test_true_chime_kept(self, name, mmss):
    lines = replays.REPLAYS["over_speed"](name)
    assert len(lines) == 1 and near(lines, mmss, "over-speed chime")

  def test_big_drop_chimes_after_the_vote_applies(self):
    # ac 17:07.7 the vote applies 30 at 48 mph: the chime comes with the hold after it
    assert near(replays.REPLAYS["over_speed"]("bigdrop_ac_1707"), "17:09.7", "in 30")

  def test_36_in_a_25_chimes_with_the_low_limit_cap(self):
    # b2 46:23.4: 36 in a 25 while following; the low-limit cap makes the follow's offset +5 and the chime 10 over again
    lines = replays.REPLAYS["over_speed"]("overspeed_b2_4623")
    assert len(lines) == 1 and near(lines, "46:23.4", "36 mph in 25")


FOLLOW_FIXTURES = ["mainlong_ab_0115", "mainlong_ab_0543", "mainlong_b2_1726", "mainlong_b3_0322", "mainlong_b5_0256", "sloffset_b2_2212"]


def _alert_offsets(name):
  return [int(rest.split()[-2]) for _, rest in events(replays.REPLAYS["follow_alert"](name))
          if rest.startswith(("Following the speed limit +", "Following the speed limit -"))]


@needs_fixtures
class TestFollowAlertRecorded(OpenpilotTestCase):
  """The replayed card (VCruiseHelper + SpeedLimitFollow) publishes the offset, the planner raises the event, the alert text reads it."""

  def test_alert_shows_the_follows_offset_not_the_cruise_off_set_speed(self):
    # ab 1:15.6 and 5:47.8: the logged alerts read "+118 mph" / "+133 mph", the set speed after cruise went off 50 ms earlier
    assert _alert_offsets("mainlong_ab_0115") == [5]
    assert _alert_offsets("mainlong_ab_0543") == [5]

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

  def test_res_and_set_taps_step_the_offset_in_order(self):
    # b2 22:19.7-22:21.5: RES+ x3, SET- x1 with 3 mph steps (CustomAccShortPressIncrement 3 on that drive)
    assert _alert_offsets("sloffset_b2_2212") == [5, 8, 11, 14, 11]


@needs_fixtures
class TestLeadDepartRecorded(OpenpilotTestCase):
  @parameterized.expand(["leaddep_false_b4_0304", "leaddep_false_b4_1428", "leaddep_drop_83_0625"])
  def test_no_chime_for_a_stopped_lead_whose_radar_distance_jumps(self, name):
    # b4 3:04.6 / 14:28.9: dRel 1.5 <-> 2.7 m and 5.6 <-> 6.6 m with the lead stopped; 83 6:25.3 dropped by the vLead gate
    assert replays.REPLAYS["e2e"](name) == []

  @parameterized.expand([("leaddep_true_92_0847", "8:47.1", 1.02), ("leaddep_true_84_7849", "78:49.5", 1.39)])
  def test_chime_when_the_lead_drives_off(self, name, mmss, v_lead):
    # 92 8:47.1 at vLead 1.02 is the closest true chime to LEAD_DEPART_MIN_SPEED: the gate must not creep up past it
    lines = replays.REPLAYS["e2e"](name)
    assert len(lines) == 1 and near(lines, mmss, "lead_depart chime") and f"vLead {v_lead:.2f}" in lines[0]
    assert e2e_alerts_helper.LEAD_DEPART_MIN_SPEED < v_lead


@needs_fixtures
class TestRedCueRecorded(OpenpilotTestCase):
  """A gate change that silences a real red-light cue fails here."""

  @parameterized.expand([("cue_ac_0754", "7:54.0"), ("cue_ad_0045", "0:45.2"), ("cue_b3_2340", "23:40.9")])
  def test_real_red_cue_fires(self, name, mmss):
    lines = replays.REPLAYS["red_cue"](name)
    assert len(lines) == 1 and near(lines, mmss, "red cue")

  @parameterized.expand(["curvymiss_ae_0318", "nocue_ad_0142", "nocue_b3_2632", "nocue_b5_0810", "stopsign_ab_0017", "crawl_ae_0425"])
  def test_silent_where_no_cue_is_due(self, name):
    # a curvy approach with no stop plan until after the brake, silent hard stops (slow plan only, openpilot already slowing, cruise off)
    assert replays.REPLAYS["red_cue"](name) == []

  @parameterized.expand(["cue_a3_0933", "cue_a4_0519", "cue_a6_0227", "cue_93_1032"])
  def test_easing_in_cues_stay_silenced(self, name):
    # brake recent (a3 9:32.8), gas lift (a4 5:19.4), openpilot slowing: these logged cues are silenced on purpose
    assert replays.REPLAYS["red_cue"](name) == []


@needs_fixtures
class TestStopCueRecorded(OpenpilotTestCase):
  def test_stop_sign_cue_fires_on_the_logged_sign(self):
    # 8d 10:16.2: the only stopSignAlert logged on the port
    lines = replays.REPLAYS["stop_cue"]("stopsign_8d_1016")
    assert len(lines) == 1 and near(lines, "10:16.2", "stop sign cue")

  def test_stop_sign_flag_with_openpilot_cruise_off_is_silent(self):
    assert replays.REPLAYS["stop_cue"]("stopsign_ab_0017") == []

  def test_brake_now_on_the_late_stop_before_the_crawl(self):
    # ae 4:27.9: BRAKE! for the stop the car then crawled past (crawl_ae_0425)
    lines = replays.REPLAYS["stop_cue"]("crawl_ae_0425")
    assert len(lines) == 1 and near(lines, "4:27.9", "BRAKE! cue")

  def test_silent_hard_stops(self):
    for name in ("curvymiss_ae_0318", "nocue_ad_0142", "nocue_b3_2632", "nocue_b5_0810"):
      assert replays.REPLAYS["stop_cue"](name) == [], name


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
  """early_stop() open loop on the recorded stops: the recorded vEgo, aTarget, modelV2 and lead per longitudinalPlan, latched while
  longActive."""

  @parameterized.expand(CRAWLS)
  def test_enters_stopping_on_every_crawl(self, name):
    ev = events(replays.REPLAYS["early_stop"](name))
    assert ev and ev[0][1].startswith("fires") and float(ev[0][1].split()[-1]) <= EARLY_STOP_SPEED

  def test_crawl_past_the_line(self):
    # ae 4:32: crawled 2.4-4 s at 0.4-0.7 m/s past the line at a red before should_stop's 0.3 m/s
    lines = replays.REPLAYS["early_stop"]("crawl_ae_0425")
    assert near(lines, "4:32.6", "fires v 1.00") and near(lines, "4:35.3", "long off")

  def test_green_during_a_crawl_releases(self):
    # a6 2:33.1: the light turned green during the crawl; the model's plan jumps to go (2.4 m/s at 2 s): the hold releases
    lines = replays.REPLAYS["early_stop"]("cue_a6_0227")
    assert near(lines, "2:32.0", "fires") and near(lines, "2:33.1", "releases")

  def test_creeping_lead_releases(self):
    # b3 5:19.9: the lead 6 m ahead creeps at 0.1-0.25 m/s (under the lead gate); the model follows it, its 2 s speed passes the hold's 0.5
    lines = replays.REPLAYS["early_stop"]("earlystop_b3_0521")
    assert near(lines, "5:19.6", "fires") and near(lines, "5:19.9", "releases")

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
  """The replayed planner's aTarget (open loop, replays.planner_frames) between route seconds t0 and t1, above min_mph."""
  return [p.output_a_target for t, cs, p in replays.planner_frames(name) if t0 <= t <= t1 and cs.vEgo * 2.237 >= min_mph]


@needs_fixtures
class TestCruiseGainRecorded(OpenpilotTestCase):
  """accel_boost.py on the clear-road stretches where the model crawled toward the set speed (3d boost on, 3f boost off)."""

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
