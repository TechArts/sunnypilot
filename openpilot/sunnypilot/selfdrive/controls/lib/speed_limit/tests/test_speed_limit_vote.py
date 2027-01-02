"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The speed-limit vote on the cases seen on the GV70's routes 74-8d (research/speed-limit-modes-2026-11-24.md in the driver's notes), and OSM's
lower limit ahead on routes 83-a8 (research/speed-limit-ahead-2026-11-27.md).
"""
import dataclasses
import itertools

import unittest

from openpilot.common.parameterized import parameterized

from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vote import (MPH, SpeedLimitVote, vote, BIG_DROP_CAR_HOLD, BIG_DROP_HOLD,
                                                                         CAR_GAP_HOLD, DROP_HOLD, FRESH_READ_M, IMPLAUSIBLE_MAX_M,
                                                                         LIMIT_AHEAD_CONFIRM, LIMIT_AHEAD_LAG, RAISE_HOLD, SCHOOL_DROP_MEMORY, ADVISORY_MAX_M,
                                                                         SCHOOL_SIGN_MEMORY, STREET_SETTLE, CURVE_SIGN_MEMORY)
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE


def ms(mph):
  return mph * CV.MPH_TO_MS if mph else 0.


def run(v: SpeedLimitVote, seconds: float, dash, nav, osm, speed, sign=False, ahead=None, dist=0., road="", curve=False):
  """(limit mph, from_map) after `seconds` at a constant speed (mph); OSM's limit ahead (None = none) at a fixed distance (m); curve: the
  camera's curve warning sign."""
  r = None
  for _ in range(max(1, round(seconds / DT_MDL))):
    r = v.update(ms(dash), ms(nav), ms(osm), sign, ms(speed), False, ahead=ms(ahead), ahead_dist=dist, road=road, curve_sign=curve)
  return round(r.limit * CV.MS_TO_MPH), r.from_map


class TestVoteFrame(unittest.TestCase):
  def test_truck_sign_on_a_freeway_is_ignored(self):
    # route 79, San Diego Fwy: the camera's 55 (TRUCKS 55), nav and OSM 65, car at 72
    assert vote(55, 65, 65, False, 72, MPH)[0] == 65

  def test_camera_sign_confirmed_by_osm_counts(self):
    assert vote(35, 25, 35, False, 30, MPH)[0] == 35

  def test_nav_on_a_ramp_at_speed_loses_to_osm(self):
    # route 84 71.9: nav 40, OSM 65, car at 62
    assert vote(40, 40, 65, False, 62, MPH)[:2] == (65, True)

  def test_osm_wrong_on_a_highway_keeps_the_car(self):
    # route 84 CA 138 / Chino Valley Fwy: car 65, OSM 55
    assert vote(65, 65, 55, False, 67, MPH)[0] == 65

  def test_low_car_value_at_city_speed_is_kept(self):
    assert vote(25, 25, 35, False, 20, MPH)[0] == 25

  def test_no_car_value_uses_osm(self):
    assert vote(None, None, 45, False, 40, MPH)[:2] == (45, True)

  def test_school_candidate(self):
    assert vote(25, 25, 40, False, 45, MPH)[2]  # nav 25, OSM 40 (route 79 Nordhoff)
    assert vote(20, 25, None, True, 52, MPH)[2]  # School Crossing sign, no OSM (route 8b Sheep Creek Rd)
    assert not vote(25, 25, None, False, 25, MPH)[2]  # a plain 25 street

  def test_a_lone_source_does_not_move_the_limit_in_force(self):
    assert vote(35, 30, None, False, 43, MPH, reading=35, held=35)[0] == 35  # c3 3:24: the camera's 35 in force, the nav 30, OSM invalid
    assert vote(55, 65, None, False, 72, MPH, reading=55, held=65)[0] == 65  # the truck 55 against the nav's 65 in force
    assert vote(35, 30, None, False, 43, MPH, reading=35, held=40)[0] == 30  # neither in force: the nav, as before
    assert vote(65, 45, None, False, 46, MPH, held=65)[0] == 45  # route 91 90:48: the dash lagging the nav is no reading

  def test_school_candidate_needs_a_school_zone_value_on_a_street(self):
    # route 91 94:16, Ronald Reagan Fwy exit: the nav 20 under OSM 65 at 40 mph is a ramp, not a school zone (nor is anything under a freeway OSM)
    assert vote(20, 20, 65, False, 40, MPH) == (20, False, False)
    assert not vote(25, 25, 55, True, 40, MPH)[2]
    # the cost: a 25 school zone with its sign on a road OSM has at 55+ is OSM's limit at speed (a plain 25 once at 45 mph or less)
    assert vote(25, 25, 55, True, 50, MPH) == (55, True, False)
    assert not vote(20, 20, 40, True, 30, MPH)[2]  # below 25: not a school zone (an out-of-hours fallback to OSM's 40 would raise it)
    assert vote(25, 25, 50, False, 40, MPH)[2]


class TestVotePersistence(unittest.TestCase):
  def test_first_limit_applies_at_once(self):
    assert run(SpeedLimitVote(DT_MDL), DT_MDL, 45, 45, 45, 40) == (45, False)

  def test_increase_waits_two_seconds(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 45, 45, 45, 40)
    assert run(v, 1.5, 55, 55, 55, 45)[0] == 45
    assert run(v, 0.6, 55, 55, 55, 45)[0] == 55

  def test_increase_to_a_persisted_osm_limit_is_taken_at_once(self):
    # 174 11:35.5-11:42.7 (logged frames): Newhall Ave, OSM 40, the dash and the nav 30; the nav 40, then the camera 40 0.2 s later
    v = SpeedLimitVote(DT_MDL)
    run(v, 7, 30, 30, 40, 33, road="Newhall Avenue")
    assert run(v, 0.2, 30, 40, 40, 41, road="Newhall Avenue")[0] == 30  # the dash still on the camera's 30
    assert run(v, DT_MDL, 40, 40, 40, 41, road="Newhall Avenue")[0] == 40

  def test_raise_after_a_road_change_waits(self):
    # OSM 40 held on one road, a turn onto another with OSM 40 too, the nav (and the dash) snap to 40 for 0.5 s, then back to 30: the new
    # road's OSM value has no age yet, so the raise waits and the 30 stays
    v = SpeedLimitVote(DT_MDL)
    seen = set()
    for dash_nav, road, s in ((30, "A St", 7.), (40, "B Ave", 0.5), (30, "B Ave", 3.)):
      for _ in range(round(s / DT_MDL)):
        r = v.update(ms(dash_nav), ms(dash_nav), ms(40), False, ms(30), False, road=road)
        seen.add(round(r.limit * CV.MS_TO_MPH))
    assert seen == {30}

  def test_school_zone_base_is_not_a_limit_from_before_an_earlier_drop(self):
    # 16f 5:47-6:08 (logged frames): Lassen St 40, the turn onto Variel Ave (the car 30, OSM 25), a School Crossing sign at 5:58.5 and the
    # nav's 25 at 6:00.3: Lassen's 40 is no source here; the vote keeps the 30 in force
    v = SpeedLimitVote(DT_MDL)
    run(v, 5, 40, 40, 40, 32)
    assert run(v, 6, 30, 30, 25, 20) == (30, False)
    run(v, 1.5, 30, 30, 25, 24, sign=True)
    assert run(v, 6, 30, 25, 25, 22, sign=True) == (30, False)

  def test_school_zone_keeps_the_street_limit(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 40)
    assert run(v, 5, 25, 25, 40, 38) == (40, False)
    assert run(v, 3, 25, 25, 40, 30, sign=True) == (40, False)  # with the School Crossing sign too

  def test_school_sign_without_osm_keeps_the_previous_limit(self):
    # Sheep Creek Rd: the dash 20, nav 25, School Crossing, no OSM, car at 52
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, None, 46)
    assert run(v, 3, 20, 25, None, 52, sign=True) == (40, False)

  def test_metric_thresholds(self):
    # a ramp snap in km/h: nav 60 at 100 km/h under OSM 100 -> OSM; the same at 50 km/h (city) keeps the car
    v = SpeedLimitVote(DT_MDL)
    r = v.update(60 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 100 * CV.KPH_TO_MS, False, 100 * CV.KPH_TO_MS, True)
    assert round(r.limit * CV.MS_TO_KPH) == 100 and r.from_map
    v = SpeedLimitVote(DT_MDL)
    r = v.update(60 * CV.KPH_TO_MS, 60 * CV.KPH_TO_MS, 100 * CV.KPH_TO_MS, False, 50 * CV.KPH_TO_MS, True)
    assert round(r.limit * CV.MS_TO_KPH) == 60

  def test_school_zone_first_without_osm_has_no_limit(self):
    # the first candidate of a drive a school one, no OSM yet: there is no street limit to fall back to
    v = SpeedLimitVote(DT_MDL)
    assert run(v, 1, 20, 25, None, 30, sign=True) == (0, False)

  def test_low_nav_at_freeway_speed_is_a_ramp_not_a_school(self):
    # review: nav snapped to a <= 25 ramp at 62 mph under OSM 65 must not become a school zone
    assert vote(25, 25, 65, False, 62, MPH) == (65, True, False)

  def test_freeway_exit_nav_20_is_a_plain_limit(self):
    # route 91 94:16: the freeway's 65, then the nav 20 on the exit at 40 mph under OSM's 65: the nav's 20, not a school zone
    # (where the school branch would fall back to OSM's 65)
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 65, 65, 65, 45)
    assert run(v, 1.1, 20, 20, 65, 40) == (20, False)

  def test_school_sign_soon_after_the_drop_restores_the_limit_before_it(self):
    # bf 26:33-26:46, a Sunday: a turn at 20 mph with OSM invalid, the nav (the dash with it) 40 -> 25, the School Crossing sign 4.6 s
    # later, the camera's 35 at 26:41.6, OSM's 35 at 26:44.2: the 25 applies as a plain limit until the sign, then the street's own limit
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 46)
    run(v, 0.1, 40, 25, None, 20)
    assert run(v, 4.5, 25, 25, None, 23) == (25, False)
    run(v, 0.1, 25, 25, None, 32, sign=True)
    assert run(v, 3.5, 25, 25, None, 34) == (40, False)
    assert run(v, DROP_HOLD + 0.1, 35, 25, None, 35) == (35, False)
    assert run(v, 2.5, 35, 25, 35, 38)[0] == 35
    assert run(v, SCHOOL_SIGN_MEMORY, 35, 25, None, 40) == (35, False)  # past the zone, OSM invalid again: the nav's 25 alone does not move it

  def test_a_drop_to_25_without_osm_or_a_sign_applies_at_once(self):
    # a turn onto a 25 street OSM has no limit for (route 83 3:05): the nav's 25 after DROP_HOLD; a sign later than SCHOOL_DROP_MEMORY
    # does not bring the 40 back
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, None, 30)
    assert run(v, DROP_HOLD + 0.1, 25, 25, None, 25)[0] == 25
    run(v, SCHOOL_DROP_MEMORY, 25, 25, None, 25)
    run(v, 0.1, 25, 25, None, 25, sign=True)
    assert run(v, 3, 25, 25, None, 25)[0] == 25

  def test_a_camera_25_osm_confirms_applies_in_a_school_zone(self):
    # a sign reading says it: the camera's 25 with OSM's 25, the nav still 40, School Crossing
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 30)
    assert run(v, DROP_HOLD + 0.1, 25, 40, 25, 28, sign=True) == (25, False)

  def test_the_nav_alone_does_not_override_the_cameras_sign_while_osm_is_missing(self):
    # c3 3:24-3:28, Plummer St (35): the camera's 35 confirmed by OSM's 35, the nav 30; OSM invalid for 2 s, then 35 again
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 35, 30, 35, 39)
    assert run(v, 2, 35, 30, None, 43) == (35, False)
    assert run(v, 1, 35, 30, 35, 44) == (35, False)

  def test_the_dash_lagging_the_navs_drop_does_not_delay_it(self):
    # route 91 90:48-90:51, leaving the freeway at 46 mph with OSM invalid: the nav 45, the dash still 65 for 2.6 s, then 45 too
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 65, 65, None, 47)
    assert run(v, 2.6, 65, 45, None, 46)[0] == 65
    assert run(v, BIG_DROP_CAR_HOLD - 2.6 + 0.1, 45, 45, None, 46)[0] == 45


def turn(v: SpeedLimitVote, seconds: float, car, osm, speed, road, bearing, nav=-1):
  """(limit mph, from_map) after `seconds` at a constant speed (mph) on OSM's `road`, heading `bearing` (deg); the nav = the dash (car) unless
  given (None = blank)."""
  r = None
  for _ in range(round(seconds / DT_MDL)):
    r = v.update(ms(car), ms(car if nav == -1 else nav), ms(osm), False, ms(speed), False, road=road, bearing=bearing)
  return round(r.limit * CV.MS_TO_MPH), r.from_map


class TestTurn(unittest.TestCase):
  """The car keeps the limit it read across a turn onto another road (route ac 11:56: Variel Ave's 40 on Mason Ave, OSM 35; route 141 10:02:
  Hiawatha St's 25 on Lindley Ave, OSM 30, for 950 m)."""

  def variel(self):
    v = SpeedLimitVote(DT_MDL)
    assert turn(v, 5, 40, 40, 15, "Variel Avenue", 0.) == (40, False)
    return v

  def hiawatha(self):
    v = SpeedLimitVote(DT_MDL)
    assert turn(v, 5, 25, 25, 15, "Hiawatha Street", 270.) == (25, False)
    return v

  def test_a_limit_from_before_a_turn_gives_way_to_osms_lower_one_for_the_new_road(self):
    v = self.variel()
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.) == (35, True)
    assert turn(v, 20, 40, 35, 37, "Mason Avenue", 270.) == (35, True)

  def test_osms_higher_limit_after_a_turn_waits_for_a_read(self):
    # nothing confirms Lindley Ave's OSM 30: the car's 25 stays until it reads another
    v = self.hiawatha()
    assert turn(v, RAISE_HOLD + 0.5, 25, 30, 20, "Lindley Avenue", 180.) == (25, False)
    assert turn(v, 20, 25, 30, 37, "Lindley Avenue", 180.) == (25, False)
    assert turn(v, RAISE_HOLD + 0.5, 40, 30, 37, "Lindley Avenue", 180.) == (40, False)

  def test_a_new_read_on_the_new_road_counts(self):
    v = self.variel()
    turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.)
    assert turn(v, RAISE_HOLD + 0.5, 45, 35, 30, "Mason Avenue", 270.) == (45, False)
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 30, "Mason Avenue", 270.) == (40, False)  # read on Mason: the car's again

  def test_the_nav_blanking_in_the_turn_is_no_new_read(self):
    v = self.variel()
    turn(v, 1, 40, 40, 12, "Variel Avenue", 330., nav=None)
    turn(v, 1, None, 40, 12, "Variel Avenue", 300., nav=None)
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.) == (35, True)

  def test_back_on_the_road_it_was_read_on_the_cars_limit_again(self):
    # 13e Nordhoff St: the car's 40 posted, OSM 30; a side street and back
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 40, 30, 30, "Nordhoff Street", 90.)
    assert turn(v, RAISE_HOLD + 0.5, 40, 25, 20, "Mason Avenue", 180.) == (25, True)
    assert turn(v, RAISE_HOLD + 0.5, 40, 30, 20, "Nordhoff Street", 90.) == (40, False)

  def test_a_school_zone_under_a_carried_limit_keeps_the_streets_limit(self):
    v = self.variel()
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.) == (35, True)
    r = None
    for _ in range(round(5 / DT_MDL)):  # a School Crossing sign, OSM's way in the zone tagged 20, the car still 40
      r = v.update(ms(40), ms(40), ms(20), True, ms(20), False, road="Mason Avenue", bearing=270.)
    assert round(r.limit * CV.MS_TO_MPH) >= 35

  def test_a_school_zone_does_not_keep_its_streets_limit_across_a_turn(self):
    # 14e 23:34-24:26: San Fernando Mission Blvd's school zone (OSM 40) kept 40, then a right turn onto Monogram Ave (no OSM, a 25 street)
    # within the sign's memory: the car's 25
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 40, 40, 30, "San Fernando Mission Boulevard", 0.)
    for _ in range(round(5 / DT_MDL)):
      v.update(ms(25), ms(25), ms(40), True, ms(30), False, road="San Fernando Mission Boulevard", bearing=0.)
    assert turn(v, 5, 25, 40, 25, "San Fernando Mission Boulevard", 0.)[0] == 40
    assert turn(v, DROP_HOLD + 0.5, 25, None, 12, "Monogram Avenue", 90.) == (25, False)

  def test_the_school_heuristic_does_not_raise_after_a_turn(self):
    # 14e 27:08: the car's 25 from Monogram Ave, a turn onto San Fernando Mission Blvd (OSM 40) at 16 mph: no raise until a read after the turn
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 25, None, 15, "Monogram Avenue", 270.)
    assert turn(v, 10, 25, 40, 16, "San Fernando Mission Boulevard", 0.) == (25, False)
    assert turn(v, RAISE_HOLD + 0.5, 40, 40, 30, "San Fernando Mission Boulevard", 0.) == (40, False)

  def test_a_school_sign_after_the_turn_keeps_the_new_streets_limit(self):
    # 14e 29:43: the car's 25 carried onto Hayvenhurst Ave (OSM 40), its School Crossing sign at 29:45: the street's 40
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 25, None, 15, "Monogram Avenue", 270.)
    turn(v, 2, 25, 40, 20, "Hayvenhurst Avenue", 0.)
    r = None
    for _ in range(round((RAISE_HOLD + 0.5) / DT_MDL)):
      r = v.update(ms(25), ms(25), ms(40), True, ms(29), False, road="Hayvenhurst Avenue", bearing=0.)
    assert (round(r.limit * CV.MS_TO_MPH), r.from_map) == (40, True)

  def test_osms_school_zone_sized_limit_is_never_carried_to(self):
    v = self.variel()
    turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.)
    assert turn(v, 5, 40, 20, 20, "Mason Avenue", 270.)[1] is False  # the zone's sign missed, OSM's way in it tagged 20: not OSM's 20

  def test_a_camera_reading_osm_does_not_confirm_keeps_the_carry(self):
    # the dash reads a 45 on Mason, OSM 35, the nav still Variel's 40: the vote ignores the reading, so the nav's 40 is still the old road's
    v = self.variel()
    turn(v, DROP_HOLD + 0.5, 40, 35, 20, "Mason Avenue", 270.)
    assert turn(v, 5, 45, 35, 37, "Mason Avenue", 270., nav=40) == (35, True)

  def test_a_cross_street_snap_just_after_the_turn_is_no_second_turn(self):
    v = self.variel()
    turn(v, 1, 40, 35, 20, "Mason Avenue", 270.)
    assert turn(v, 1.2, 40, 25, 25, "Lassen Street", 270.) == (35, True)  # mapd on the cross street 9-20 m into Mason: not its 25
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 30, "Mason Avenue", 270.) == (35, True)

  def test_an_unnamed_way_after_the_turn_keeps_the_carry(self):
    v = self.variel()
    turn(v, 1, 40, 35, 20, "Mason Avenue", 270.)
    turn(v, 7, 40, 35, 20, "", 270.)
    assert turn(v, DROP_HOLD + 0.5, 40, 35, 37, "Mason Avenue", 270.) == (35, True)

  def test_a_cross_street_snap_after_an_earlier_turn_is_no_turn(self):
    # route f5 11:22: the car's 40 read on Lassen St (west), a turn south onto a road OSM has no name for, then mapd on Bryant St (25) for 1 s
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 40, 40, 30, "Lassen Street", 270.)
    turn(v, 20, 40, None, 35, "", 180.)
    assert turn(v, 1, 40, 25, 36, "Bryant Street", 180.) == (40, False)
    assert turn(v, 5, 40, None, 36, "", 180.) == (40, False)

  def test_cross_streets_mapd_snaps_to_after_the_turn_keep_the_cars_limit(self):
    # route f5 8:19-11:25: Lassen St's 40 carried onto De Soto Ave (OSM 40), mapd on Gresham St (25) for 1 s at each cross street
    v = SpeedLimitVote(DT_MDL)
    turn(v, 5, 40, 40, 30, "Lassen Street", 270.)
    assert turn(v, 4, 40, 40, 30, "De Soto Avenue", 180.) == (40, False)
    assert turn(v, 1.2, 40, 25, 35, "Gresham Street", 180.) == (40, False)
    assert turn(v, 3, 40, 40, 35, "De Soto Avenue", 180.) == (40, False)

  def test_a_renamed_road_straight_on_keeps_the_cars_limit(self):
    v = self.variel()
    assert turn(v, 10, 40, 35, 30, "Variel Place", 5.) == (40, False)

  def test_without_osm_on_the_new_road_the_car_keeps_its_limit(self):
    v = self.hiawatha()
    assert turn(v, 10, 25, None, 30, "", 180.) == (25, False)
    assert turn(v, 10, 25, None, 30, "Lindley Avenue", 180.) == (25, False)


def drive(v: SpeedLimitVote, seconds: float, car, osm, speed, ahead=None, dist=0., closing=True, road=""):
  """Frames at a constant speed (mph): the distance to OSM's limit ahead shrinks with the travel (grows: closing=False), as the resolver passes
  it (never below 0). Returns the frames' (limit mph, result distance m, distance to the start m) and the distance left."""
  out = []
  for _ in range(round(seconds / DT_MDL)):
    r = v.update(ms(car), ms(car), ms(osm), False, ms(speed), False, ahead=ms(ahead), ahead_dist=max(0., dist), road=road)
    out.append((round(r.limit * CV.MS_TO_MPH), r.distance, dist))
    dist += ms(speed) * DT_MDL * (-1. if closing else 1.)
  return out, dist


def first_at(frames, limit):
  return next((f for f in frames if f[0] == limit), None)


class TestLimitAhead(unittest.TestCase):
  """OSM's lower limit ahead (research/speed-limit-ahead-2026-11-27.md): route 91 Pearblossom Hwy 55 -> 50 at 79 mph, the car's nav 112 m late."""
  START_79 = ms(79) * LIMIT_AHEAD_LAG + (ms(79) ** 2 - ms(50) ** 2) / (2 * DEFAULT_PROFILE.speed_limit.limit_ahead_decel_mps2)  # 819 m

  def approach(self, v, car=55, osm=55, ahead=50, speed=79, dist=1200.):
    run(v, 1, car, car, osm, speed)
    return drive(v, (dist + 5.) / ms(speed), car, osm, speed, ahead, dist)

  def test_lower_limit_ahead_is_taken_where_openpilot_needs_to_start(self):
    frames, _ = self.approach(SpeedLimitVote(DT_MDL))
    assert all(f[0] == 55 for f in frames if f[2] > self.START_79)
    first = first_at(frames, 50)
    assert first is not None and self.START_79 - ms(79) * (DROP_HOLD + 0.1) <= first[2] <= self.START_79
    assert abs(first[1] - first[2]) < 1.  # not in force yet: the resolver's distance to its start
    assert all(f[0] == 50 for f in frames if f[2] < first[2])
    assert frames[-1][1] == 0.  # reached: in force

  def test_not_taken_with_the_car_already_under_it(self):
    # route 113 7:05: moving off at 13 mph from a light (OSM 40, its 35 ahead 20 m on, past the cross street the car turns into)
    frames, _ = drive(SpeedLimitVote(DT_MDL), 3., 40, 40, 13, ahead=35, dist=20.)
    assert all(f[0] == 40 for f in frames)

  def test_let_go_after_a_turn_onto_another_road(self):
    for road_after, expected in (("De Soto Avenue", 40), ("Plummer Street", 35)):
      v = SpeedLimitVote(DT_MDL)
      drive(v, 1., 40, 40, 38, road="Plummer Street")
      frames, _ = drive(v, 90. / ms(38), 40, 40, 38, ahead=35, dist=100., road="Plummer Street")
      assert frames[-1][:2] == (35, 0.)  # taken and reached
      # the turn: OSM's current limit still the old one, its limit ahead gone; on the same road OSM's own limit has a while to follow
      frames, _ = drive(v, RAISE_HOLD + 0.5, 40, 40, 30, road=road_after)
      assert frames[-1][0] == expected, road_after

  def test_kept_while_the_car_lags_then_the_car_takes_over(self):
    v = SpeedLimitVote(DT_MDL)
    self.approach(v)
    frames, _ = drive(v, 100. / ms(79), 55, 50, 79)  # OSM switched, the nav still 55 for 100 m
    assert all(f[:2] == (50, 0.) for f in frames)
    assert run(v, 1, 50, 50, 50, 70)[0] == 50 and v.ahead is None

  def test_never_confirmed_by_the_car_goes_back(self):
    v = SpeedLimitVote(DT_MDL)
    self.approach(v)
    frames, _ = drive(v, (LIMIT_AHEAD_CONFIRM + 200.) / ms(79), 55, 50, 79)
    assert frames[0][0] == 50 and frames[-1][0] == 55  # the vote's own rule then: the car's 55 over OSM's 50

  def test_never_raised_early(self):
    frames, _ = self.approach(SpeedLimitVote(DT_MDL), car=45, osm=45, ahead=55, speed=60, dist=300.)
    assert all(f[0] == 45 for f in frames)

  def test_a_fresh_read_beats_osms_lower_limit_just_past_it(self):
    # route 13e 17:05: the car's 40 (SPEED LIMIT 40 posted) read 21 m before OSM's 30 starts; OSM then 30, the car still 40
    v = SpeedLimitVote(DT_MDL)
    run(v, 3, 45, 45, 40, 25)
    frames, _ = drive(v, 25. / ms(33), 40, 40, 33, ahead=30, dist=21.)
    frames += drive(v, 20., 40, 30, 40)[0]
    assert all(f[0] == 40 for f in frames[round((DROP_HOLD + 0.1) / DT_MDL):]) and v.ahead is None  # from the 45 -> 40 drop on

  def test_a_read_well_before_the_start_still_takes_it(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 45, 45, 40, 25)
    drive(v, (FRESH_READ_M + 20.) / ms(33), 40, 40, 33)  # the car's 40 read FRESH_READ_M + 20 m back
    frames, _ = drive(v, 25. / ms(33), 40, 40, 33, ahead=30, dist=21.)
    assert frames[-1][0] == 30

  def test_car_source_contradicting_osm(self):
    # route 91 46.9: nav 50, OSM 55 with 45 ahead: the two maps disagree on the current limit, nothing early
    frames, _ = self.approach(SpeedLimitVote(DT_MDL), car=50, osm=55, ahead=45, speed=67, dist=1220.)
    assert all(f[0] == 50 for f in frames)
    # the car's limit moving elsewhere during the approach lets it go
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 55, 55, 55, 79)
    drive(v, 3, 55, 55, 79, 50, self.START_79 - 10.)
    frames, _ = drive(v, 3, 60, 55, 79, 50, self.START_79 - 120.)
    assert frames[-1][0] == 60 and v.ahead is None

  def test_stale_or_missing_osm_lets_it_go(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 55, 55, 55, 79)
    drive(v, 3, 55, 55, 79, 50, 500.)
    assert v.ahead is not None
    frames, _ = drive(v, 3, 55, None, 79)  # the resolver passes no OSM limit (and no ahead) when the map data is older than its limit
    assert v.ahead is None and frames[-1][0] == 55

  def test_not_for_a_school_zone_limit_a_big_drop_or_an_unposted_value(self):
    for car, ahead in ((35, 25), (65, 45), (60, 37)):  # route 93 Oxnard St 35 -> 25, a 20 mph drop, route 91 OSM "37"
      frames, _ = self.approach(SpeedLimitVote(DT_MDL), car=car, osm=car, ahead=ahead, speed=car + 5, dist=600.)
      assert all(f[0] == car for f in frames), (car, ahead)

  def test_school_zone_untouched(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 40)
    drive(v, 2, 40, 40, 40, 35, 60.)
    assert run(v, 5, 25, 25, 40, 38)[0] == 40  # a school zone keeps the street's 40
    # OSM's 25 ahead is not taken early; the car's 25 at the zone is a school-zone limit: the street's 40 again
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 40)
    frames, _ = drive(v, 3, 40, 40, 40, 25, 100.)
    assert all(f[:2] == (40, 0.) for f in frames) and v.ahead is None
    assert run(v, 1.1, 25, 25, 40, 38) == (40, False)

  def test_cross_street_start_is_let_go(self):
    # route 92 De Soto Ave: OSM's 30 ahead, the distance growing again well before it is reached
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 40)
    drive(v, 2, 40, 40, 40, 35, 120.)
    assert v.ahead is not None
    drive(v, 2, 40, 40, 40, 35, 84., closing=False)  # 120 m and growing: not on the car's way
    assert v.ahead is None and v.ahead_dropped == (35, 40)
    frames, _ = drive(v, 4, 40, 40, 40, 35, 100.)  # the same pair again, the distance shrinking: not taken again
    first_40 = next(i for i, f in enumerate(frames) if f[0] == 40)  # back to 40 after the raise hold, and stays there
    assert v.ahead is None and all(f[0] == 40 for f in frames[first_40:])

  def test_passing_the_start_before_osm_switches(self):
    # route 84 Chino Valley Fwy: OSM's distance bottoms out at 3 m, grows again and OSM's own limit switches 73 m after its start
    v = SpeedLimitVote(DT_MDL)
    frames, _ = self.approach(v, car=65, osm=65, ahead=55, speed=60, dist=400.)
    assert frames[-1][0] == 55
    frames, _ = drive(v, 70. / ms(60), 65, 65, 60, 55, 3., closing=False)  # past the start, OSM still 65 for 70 m
    frames2, _ = drive(v, 200. / ms(60), 65, 55, 60, 65, 2300.)  # OSM 55 now, 65 again 2.3 km on; the nav still 65
    assert all(f[0] == 55 for f in frames + frames2)

  def test_short_lower_stretch_is_held_until_osm_leaves_it(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 40, 40, 40, 38)
    drive(v, 3, 40, 40, 38, 35, 40.)  # faster than the 35: taken (at or under it there is nothing to slow for)
    frames, _ = drive(v, 3, 40, 35, 38, 40, 30.)  # OSM 35, 40 again in 30 m, the car still 40: kept for the stretch
    assert all(f[0] == 35 for f in frames) and v.ahead is not None
    frames, _ = drive(v, 3, 40, 40, 38)  # OSM's stretch is over
    assert v.ahead is None and frames[-1][0] == 40

  def test_lower_stretch_then_higher_while_the_nav_lags(self):
    # 45 road, a 40 zone from 1000 to 1250 m, the nav 150 m late at both ends: one drop, one raise, never back up inside the zone
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 45, 45, 45, 45)
    out = drive(v, 1005. / ms(45), 45, 45, 45, 40, 1000.)[0]  # to the start
    out += drive(v, 150. / ms(45), 45, 40, 45, 45, 250.)[0]  # OSM 40, the nav still 45
    out += drive(v, 100. / ms(45), 40, 40, 45, 45, 100.)[0]  # the nav 40 too
    out += drive(v, 150. / ms(45), 40, 45, 45)[0]  # OSM 45 at the zone's end, the nav still 40
    out += drive(v, 3, 45, 45, 45)[0]
    limits = [f[0] for f in out]
    changes = [b for a, b in itertools.pairwise(limits) if a != b]
    assert changes == [40, 45], changes

  def test_frozen_gps_distance_is_let_go(self):
    # no fix: mapd repeats the distance from the last position, the car keeps going; let go after the start plus LIMIT_AHEAD_CONFIRM of travel
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 55, 55, 55, 79)
    frames = [v.update(ms(55), ms(55), ms(55), False, ms(79), False, ahead=ms(50), ahead_dist=300.) for _ in range(round(30. / DT_MDL))]
    limits = [round(r.limit * CV.MS_TO_MPH) for r in frames]
    taken_for = sum(lim == 50 for lim in limits) * DT_MDL * ms(79)
    assert limits[-1] == 55 and v.ahead is None and 300. + LIMIT_AHEAD_CONFIRM - 50. < taken_for < 300. + LIMIT_AHEAD_CONFIRM + 50.

  def test_limit_in_force_until_the_start(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1, 55, 55, 55, 79)
    r = None
    for _ in range(round(2. / DT_MDL)):
      r = v.update(ms(55), ms(55), ms(55), False, ms(79), False, ahead=ms(50), ahead_dist=600.)
    assert r is not None and round(r.limit * CV.MS_TO_MPH) == 50 and r.distance == 600.
    assert round(r.in_force * CV.MS_TO_MPH) == 55  # the over-speed alert's limit until the start
    r = v.update(ms(55), ms(55), ms(50), False, ms(79), False)
    assert r.distance == 0. and round(r.in_force * CV.MS_TO_MPH) == 50

  def test_profile_zero_turns_it_off(self):
    p = dataclasses.replace(DEFAULT_PROFILE.speed_limit, limit_ahead_decel_mps2=0.)
    frames, _ = self.approach(SpeedLimitVote(DT_MDL, p))
    assert all(f[0] == 55 for f in frames)


# one-source and big-drop guards: (name, the state held 1 s before (dash, nav, OSM mph), then (dash, nav, OSM) for hold_s at mph, the applied
# limit mph expected at the end); None = no value from that source. A table, so a weakened case shows as a changed row.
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
  # c0 8:08, the 90 -> 405 connector: the nav's 35 (the dash with it: one source) under OSM's 55 at 67 mph is a ramp snap
  ("connector_35_under_osm_55_at_67_holds", (55, 55, 55), 35, 35, 55, 67, 2.7, 55),
]


class TestOneSourceAndBigDropGuards(unittest.TestCase):
  @parameterized.expand(GUARDS, ids=lambda name, *_: name)
  def test_one_source_and_big_drop_guards(self, name, prior, dash, nav, osm, mph, hold_s, expected):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., *prior, mph)
    assert run(v, hold_s, dash, nav, osm, mph)[0] == expected


class TestFreewayConnector(unittest.TestCase):
  """Routes fe 37:27, f9 36:55, 123 48:10: on a freeway-to-freeway connector OSM has no limit and the next road is the 65 freeway, while the
  car's map (dash and nav) drops 65 -> 40-45 at freeway speed."""
  def test_not_applied_at_freeway_speed(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 65, 65, 65, 68)
    assert run(v, BIG_DROP_HOLD + 1., 45, 45, None, 68, ahead=65, dist=500.)[0] == 65
    # rejected for as long as the car shows it: the car slowing later (by the follow or the driver) or OSM's limit ahead going does not apply it
    assert run(v, BIG_DROP_CAR_HOLD + 1., 45, 45, None, 47, ahead=65, dist=100.)[0] == 65
    assert run(v, BIG_DROP_CAR_HOLD + 1., 45, 45, None, 47)[0] == 65
    assert run(v, 1., 65, 65, None, 60)[0] == 65

  def test_applied_when_the_car_slowed_with_it(self):
    # route 91 90:48: the driver at 45 mph as the nav drops 65 -> 45 on the connector
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 65, 65, 65, 62)
    assert run(v, BIG_DROP_CAR_HOLD + 0.1, 45, 45, None, 46, ahead=65, dist=250.)[0] == 45

  def test_applied_when_the_next_road_is_no_freeway_at_the_old_limit(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 65, 65, 65, 68)
    assert run(v, BIG_DROP_HOLD + 0.1, 45, 45, None, 68, ahead=35, dist=400.)[0] == 45  # an exit onto a 35 street

  def test_osm_getting_a_limit_after_the_rejection_decides_with_the_big_drop_hold(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 65, 65, 65, 68)
    run(v, BIG_DROP_HOLD + 1., 45, 45, None, 68, ahead=65, dist=500.)
    assert run(v, BIG_DROP_HOLD - 0.5, 45, 45, 50, 68)[0] == 65  # OSM 50: the car's 45 is no ramp snap under it, but a big drop at speed
    assert run(v, 1., 45, 45, 50, 68) == (45, False)

  def test_the_rejection_ends_after_a_distance_and_the_drop_is_looked_at_again(self):
    secs = IMPLAUSIBLE_MAX_M / ms(68) + 1.
    for ahead, expected in ((None, 45), (65, 65)):  # the freeway still ahead: rejected again
      v = SpeedLimitVote(DT_MDL)
      run(v, 1., 65, 65, 65, 68)
      run(v, BIG_DROP_HOLD + 1., 45, 45, None, 68, ahead=65, dist=500.)
      assert run(v, secs, 45, 45, None, 68, ahead=ahead, dist=500.)[0] == 65
      assert run(v, BIG_DROP_HOLD + 0.1, 45, 45, None, 68, ahead=ahead, dist=500.)[0] == expected, ahead


class TestCurveAdvisory(unittest.TestCase):
  """Freeway exits (drives 16f-187): the nav and the dash drop to a yellow curve plaque's value on a connector or off-ramp, no white limit
  sign, OSM on no road; the camera reports a curve warning sign (ISLA_AddtnlSign) around the drop."""
  def _174_1700(self, curve: bool) -> list[int]:
    # 174 16:55-17:15 (logged frames, s from 1015): OSM 65 then none, the car's 65 at 60 mph; the nav's 25 at 1020.3, the dash's 0.1 s
    # later; the right-curve sign 1028.5-1033.5 while slowing 56 -> 48 mph
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, 65, 61)
    run(v, 3.3, 65, 65, None, 60)
    run(v, 0.1, 65, 25, None, 59)
    out = [run(v, 8.1, 25, 25, None, 57)[0]]
    out.append(run(v, 5., 25, 25, None, 53, curve=curve)[0])
    out.append(run(v, 8., 25, 25, None, 46)[0])  # 17:15.5: the logged chime at 46 mph in the 25
    return out

  def test_the_curves_advisory_is_not_the_limit(self):
    assert self._174_1700(curve=True)[1:] == [65, 65]

  def test_without_a_curve_sign_the_drop_applies(self):
    assert self._174_1700(curve=False) == [65, 25, 25]  # the big-drop hold, then 25 (the logged vote took it at 17:10.3)

  def test_a_curve_sign_before_the_drop_counts(self):
    # 171 17:25.6-17:30.6: the left-curve sign, then the nav's 45 -> 25 at 17:30.2 (45 from the 65 at 17:22.9, ~90 m before)
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, None, 38)
    run(v, 2., 45, 45, None, 26)
    run(v, 3., 45, 45, None, 26, curve=True)
    assert run(v, 15., 25, 25, None, 26)[0] == 45
    assert run(v, 2., 65, 65, 65, 50)[0] == 65  # the next freeway

  def test_a_curve_sign_long_after_the_drop_is_the_streets(self):
    # ff 30:35.9-31:00.5 (logged frames): the parkway's 55 (OSM 55), the nav and dash 30 at a signal at 11 mph; OSM Orange Grove Ave with no
    # limit from 30:59.1; the street's curve sign (a 25 plaque) 24.6 s after the 30
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 55, 55, 55, 10, road="Arroyo Seco Parkway")
    assert run(v, 4., 30, 30, 55, 11, road="Arroyo Seco Parkway")[0] == 30
    run(v, 19., 30, 30, 55, 0, road="Arroyo Seco Parkway")
    run(v, 1.4, 30, 30, None, 15, road="Arroyo Seco Parkway")
    assert run(v, 5.5, 30, 30, None, 25, road="Orange Grove Avenue", curve=True)[0] == 30

  def test_a_named_street_with_no_osm_limit_ends_it(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, None, 60)
    run(v, 5., 30, 30, None, 45, curve=True)
    assert run(v, STREET_SETTLE - 0.5, 30, 30, None, 35, road="Dawes Avenue")[0] == 65  # mapd's short snap to a street under the connector
    run(v, 1., 30, 30, None, 35)
    assert run(v, STREET_SETTLE + DROP_HOLD + 0.2, 30, 30, None, 30, road="Orange Grove Avenue")[0] == 30

  def test_a_55_highway_is_no_freeway_for_it(self):
    # review 7g (a): a 55 road's 35 with a curve sign is a plain drop (a curve plaque and a real 35 look alike there)
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 55, 55, 55, 55)
    assert run(v, DROP_HOLD + 0.2, 35, 35, 55, 35, curve=True)[0] == 35

  def test_a_new_value_after_the_curve_sign_ends_it(self):
    # review 7g (b): 65 -> 25 with a curve sign, then 30 with mapd stale (no road, no OSM): the 30 is a new reading, no sign with it
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, None, 60)
    assert run(v, 5., 25, 25, None, 40, curve=True)[0] == 65
    assert run(v, CURVE_SIGN_MEMORY + 1., 25, 25, None, 35)[0] == 65
    assert run(v, DROP_HOLD + 0.2, 30, 30, None, 30)[0] == 30

  def test_the_street_the_ramp_leads_to_ends_it(self):
    # 174 17:41.8-17:43.5: OSM names San Fernando Rd (50); a lower street after the ramp applies once OSM is on it
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, None, 60)
    run(v, 5., 25, 25, None, 50, curve=True)
    assert run(v, 1.5, 25, 25, None, 40)[0] == 65
    assert run(v, DROP_HOLD + 0.2, 25, 25, 25, 30)[0] == 25

  def test_a_drop_far_from_a_freeway_limit_is_no_advisory(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 40, 40, 40, 38)
    assert run(v, DROP_HOLD + 0.2, 25, 25, None, 30, curve=True)[0] == 25
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, 65, 60)
    run(v, 30., 50, 50, 50, 50)  # 670 m on a 50 road since the freeway limit
    assert run(v, DROP_HOLD + 0.2, 30, 30, None, 40, curve=True)[0] == 30

  def test_it_ends_after_advisory_max_m(self):
    v = SpeedLimitVote(DT_MDL)
    run(v, 2., 65, 65, None, 60)
    run(v, 3., 30, 30, None, 45, curve=True)
    assert run(v, ADVISORY_MAX_M / ms(30) - 5., 30, 30, None, 30)[0] == 65
    assert run(v, 10., 30, 30, None, 30)[0] == 30


class TestCarLimitGapsAndSchoolSigns(unittest.TestCase):
  def test_a_short_blank_of_the_car_limit_keeps_it(self):
    # route 118 0:16: the car's 30 (over OSM's 25 at city speed) blank for 4.1 s at 5 mph, back the same
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 30, 30, 25, 10)
    assert run(v, 4.1, None, None, 25, 5) == (30, False)
    assert run(v, 1., 30, 30, 25, 10) == (30, False)
    assert run(v, CAR_GAP_HOLD + DROP_HOLD + 0.1, None, None, 25, 5) == (25, True)  # gone for longer: OSM's

  def test_a_school_sign_with_the_car_limit_long_in_place_marks_no_zone(self):
    # route ff 1:23: the car's 25 (OSM 30) for 28 s, then the School Crossing flag as a SPEED LIMIT 25 sign passes: the street's own 25
    v = SpeedLimitVote(DT_MDL)
    run(v, SCHOOL_DROP_MEMORY + 1., 25, 25, 30, 20)
    assert run(v, 5., 25, 25, 30, 22, sign=True) == (25, False)

  def test_osm_at_the_zone_value_is_not_the_streets_limit(self):
    # route 117 37:08, Variel (posted 30, OSM 25): the nav's 25 with a School Crossing sign keeps the car's 30
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 30, 30, 25, 20)
    assert run(v, 9., 30, 25, 25, 20, sign=True) == (30, False)

  def test_osm_dash_and_nav_on_the_zone_value_are_the_streets_limit(self):
    # a 35 street drops to 25 with a School Crossing sign, OSM 25 too: a 25 street, the 35 before is not restored
    v = SpeedLimitVote(DT_MDL)
    run(v, 1., 35, 35, 35, 30)
    assert run(v, DROP_HOLD + 0.1, 25, 25, 25, 25, sign=True) == (25, True)
