"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Speed-limit policy "vote" (Hyundai CCNC, GV70): the car's dash value (the nav map limit, replaced by the camera when it reads a sign), the head
unit's nav limit and OSM vote, with guards against wrong-low values: a camera reading counts only when OSM confirms it (truck "55" and ramp
advisories on freeways), the nav snapping to a ramp at speed loses to OSM, a big drop at speed must persist. A big drop at speed where OSM has
no limit for the road but the next road is a freeway at the old limit (a freeway connector the car's map reads as 40-45) is not applied: only
the car already slowed with it confirms it. A lone source never moves a limit two sources agreed on: with OSM missing, the nav alone does not
override the camera's reading in force. The car's limit blanking for a few seconds (stops, turns) keeps its last value. A school zone's
conditional limit is not used where the vote recognizes one (a School Crossing sign, or a much higher OSM): only a clock and a school calendar
could tell a school day from a holiday, so the street's own limit is used there (OSM's when it is above the zone's, else the camera's reading
of it, else the one before the zone). A sign that comes with the car's value long in place marks no zone: that value is the street's own. The
nav's school 25 with neither (no OSM, the sign not seen yet) applies as a plain limit; a sign soon after that drop restores the limit before
it, so a missed school zone costs a short slow-down, never extra speed on a 25 street. The car keeps a limit it read across a turn onto
another road until it reads a new one (Variel Ave's 40 on Mason Ave, OSM 35; Hiawatha St's 25 on Lindley Ave for 950 m): after a
turn onto another OSM road (the heading TURN_DEG off the one TURN_BACK_M before OSM's road changed) with a value read before the turn began,
OSM's limit for the road turned onto, when it is a posted value below the car's, is used on it until the car's value changes (not on the
cross streets mapd snaps to for a moment on the way: f5 De Soto Ave, Gresham St's and Bryant St's 25; a school zone the vote recognizes
keeps its own rule). OSM's higher limit waits for the car to read one: nothing confirms it (Lindley Ave's OSM 30 against the car's 25 on
every pass, its posting not seen). A value read in the turn is the new road's (the nav changes as it takes the turn).

Curve advisory: leaving a freeway, the car's nav (and the dash after it) may drop to the value of a yellow curve plaque on the connector or
off-ramp (171 17:30 25, 174 17:00 25, 176 22:47 35, 177 19:46 35: no white limit sign in view). When the car's value falls to advisory_max or
below, disagree or more under the limit in force, shortly after a freeway limit (advisory_freeway: 60 mph, not a 55 highway's), with OSM on
no road or a freeway-class one, and the camera reports a curve warning sign (ISLA_AddtnlSign) within CURVE_SIGN_MEMORY before or after it,
the limit before the drop stays: the value is the curve's advisory. It lasts while the car's value stays the one it dropped to (another
value with no curve sign that recent is a new reading) and at advisory_max or below, for ADVISORY_MAX_M; OSM on a road under freeway class,
or on a named road with no limit for STREET_SETTLE (the car is on the street the ramp led to: ff 31:00 Orange Grove Ave, no OSM limit, the
car's 30), ends it, and the plain vote decides again.

Lower limit ahead: when the car and OSM agree on the current limit and OSM has a lower one ahead, the vote takes the lower one so early that
openpilot, slowing at the profile's limit_ahead_decel_mps2, is at it where OSM's own limit changes. The car's nav may change a few hundred m
after that point, so the lower limit is kept a while past it while the car still shows the old one, but not after a turn onto another road.
Never for a school-zone-sized limit, a drop the vote would make wait (big_drop), a value that is not a posted one, with the car already at
or under it (nothing to slow for; slow is where the car turns off the road the lower stretch is on), or with the car's limit read shortly
before the start (a sign posted there: OSM's lower stretch is wrong or misplaced).
"""
import dataclasses
from collections import deque
from dataclasses import dataclass

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, SpeedLimit

SCHOOL_SIGN_MEMORY = 30.  # s a "School Crossing" sign keeps a school-zone candidate alive
SCHOOL_DROP_MEMORY = 8.  # s after the car's value drops a School Crossing sign restores the limit before the drop (the camera saw the sign
                         # 0-4.6 s after the nav's 25 at the routes' school zones)

RAISE_HOLD = 2.  # s an increase must persist
DROP_HOLD = 1.  # s a decrease must persist
BIG_DROP_HOLD = 10.  # s a big decrease at speed must persist unless both maps agree
BIG_DROP_CAR_HOLD = 3.  # s ... or when the dash and the nav agree on it and the car has already slowed to big_drop under the old limit
CAR_GAP_HOLD = 10.  # s the car's limit may blank and keep its last value (mostly 2.5-6.5 s at 2-19 mph on the routes, back with the same value)
IMPLAUSIBLE_MAX_M = 3000.  # m a rejected connector drop stays rejected (the connectors were 0.5-0.6 km); then the big-drop hold looks again
CURVE_SIGN_MEMORY = 10.  # s before or after the car's drop a curve warning sign marks it as the curve's advisory (171: the sign 4.6 s
                         # before; 174, 176, 177: 3.3-8.1 s after; ff 31:00: 24.6 s after the street's 30, no advisory)
ADVISORY_FREEWAY_M = 500.  # m after a freeway limit a drop may be a ramp's advisory (171: 65 -> 45 -> 25 within ~90 m)
ADVISORY_MAX_M = 1200.  # m a curve advisory keeps the limit before it, then the plain vote decides again (routes 4d-187: up to 879 m to
                        # the next freeway's limit, 177 19:46)
STREET_SETTLE = 3.  # s OSM names a road with no limit before it ends an advisory (mapd's 1-2 s snaps to the street under a connector:
                    # bf 47:46 and 176 22:46 Dawes Ave, f8 6:20 Port Rd)

LIMIT_AHEAD_LAG = 2.  # s at speed before openpilot slows: the vote's DROP_HOLD and the cruise easing into its decel
LIMIT_STEP = 5  # posted limits are multiples of 5 (mph and km/h); OSM's "37" (a 60 km/h tag read as mph) is not one
LIMIT_AHEAD_NEAR = 25.  # m: the start OSM reported is reached; before it the distance may grow back this much (more: a cross street)
LIMIT_AHEAD_OSM_LATE = 150.  # m past the reported start OSM's own limit may still be the old one (it switched 15-73 m past it on the port routes)
LIMIT_AHEAD_CONFIRM = 400.  # m past the start the car's own limit may still be the old one (the nav changes a few hundred m after OSM); counted
                            # from the car's own travel since the limit was taken, so a frozen GPS position (mapd repeating its distance) ends it too
FRESH_READ_M = 335.  # m: the car's limit read this close before OSM's lower one starts is the posted one there (on the routes the car never
                     # confirmed the 4 takes whose start was 24-308 m past its read: 13e 17:05 the car's 40, SPEED LIMIT 40 posted, ~21 m
                     # before OSM's 30; it confirmed 15 of the 16 from 363 m on)

TURN_DEG = 60.  # the heading this far off the one TURN_BACK_M before OSM's road changed: a turn onto it (not a curve, or mapd snapping to a
                # cross street for a moment: f5 11:22 Bryant St's 25 while going straight on)
TURN_BACK_M = 60.  # m, the heading before the turn (the car slows into it, OSM's road changes in it)
TURN_WINDOW_M = 60.  # m after OSM's road changed the turn may still finish (mapd names the new road mid-turn)
TRAIL_STEP_M = 5.  # m between the headings kept for TURN_BACK_M
TURN_MIN_SPEED = 2.  # m/s: the GPS bearing counts from this speed


@dataclass(frozen=True)
class Units:
  """Thresholds in the displayed unit (the limits are whole mph or km/h)."""
  to_ms: float
  disagree: int  # the car this far below OSM at speed = a ramp / frontage-road snap
  fast: int  # "at speed"
  big_drop: int
  school_max: int  # a school-zone limit is at most this
  school_base_min: int  # OSM at least this means the street's own limit is higher than the school zone's
  school_min: int  # and at least this: a lower car value (a freeway ramp's nav 20) is no school zone
  freeway: int  # OSM at least this is no school zone's street (the ramp's OSM 65); a constant, not the follow's freeway_min_mph (40 there
                # would end every school zone under OSM 40)
  advisory_max: int  # a car value at most this after a freeway limit, with a curve warning sign, is a curve's advisory
  advisory_freeway: int  # a limit in force at least this is a freeway's for the curve advisory (not freeway: a 55 highway or parkway has
                         # curve plaques and real 35 stretches alike)


# school_max / school_base_min / school_min: the profile's (SpeedLimitVote); MPH holds its defaults
MPH = Units(CV.MPH_TO_MS, 10, 45, 15, DEFAULT_PROFILE.speed_limit.school_zone_max_mph, DEFAULT_PROFILE.speed_limit.school_street_min_mph, 25, 55,
            35, 60)
KPH = Units(CV.KPH_TO_MS, 15, 70, 25, 30, 50, 30, 90, 55, 100)  # the profile's _mph thresholds do not apply to a km/h display


@dataclass
class VoteResult:
  limit: float  # m/s, 0 = none
  from_map: bool
  distance: float = 0.  # m to the start of the limit when it is a lower one ahead taken early (not in force yet), else 0
  in_force: float = 0.  # m/s, the limit in force now: the one before that lower limit until its start, else the limit


def _units(v: float, u: Units) -> int | None:
  return int(round(v / u.to_ms)) if v > 0. else None


def vote(dash: int | None, nav: int | None, osm: int | None, school_sign: bool, v: int, u: Units,
         reading: int | None = None, held: int | None = None) -> tuple[int | None, bool, bool]:
  """One frame's (limit, from_map, school_zone) in display units, before persistence. school_zone: the car's value is a school zone's
  conditional limit, which the caller replaces with the street's own limit. reading: the dash value when it is a sign the camera read
  (SpeedLimitVote.reading), else None; held: the limit in force."""
  car = nav if nav is not None else dash
  if car is None:
    return osm, osm is not None, False
  camera_confirmed = dash is not None and nav is not None and dash != nav and osm == dash
  # school zone: the car's school-zone limit with a School Crossing sign, or below a much higher OSM at city speed (at freeway speed that is a
  # ramp snap); never under a freeway-class OSM or below school_min (a ramp's nav 20 under OSM 65 is a ramp)
  low = u.school_min <= car <= u.school_max and (osm is None or osm < u.freeway)
  if low and (school_sign or (not camera_confirmed and osm is not None and osm >= u.school_base_min and v <= u.fast)):
    return car, False, True
  if camera_confirmed:
    return dash, False, False  # the camera's sign, confirmed by OSM
  if osm is None and reading is not None and held == reading:
    return reading, False, False  # the nav alone against the camera's reading in force: no OSM to break the tie, so the limit stays
  if osm is None or car == osm:
    return car, False, False
  if car <= osm - u.disagree and v > u.fast:
    return osm, True, False  # the nav snapped to a ramp or a frontage road
  return car, False, False


class SpeedLimitVote:
  """vote() per frame plus persistence. update() returns the limit to use."""
  def __init__(self, dt: float, cfg: SpeedLimit = DEFAULT_PROFILE.speed_limit):
    self.dt = dt
    self.mph = dataclasses.replace(MPH, school_max=cfg.school_zone_max_mph, school_base_min=cfg.school_street_min_mph,
                                   school_min=min(MPH.school_min, cfg.school_zone_max_mph))
    self.applied: int | None = None
    self.applied_from_map = False
    self.pending: int | None = None  # the limit waiting to persist
    self.pending_time = 0.
    self.school_sign_age = SCHOOL_SIGN_MEMORY + 1.
    self.car_last: int | None = None  # the car's last value (display units)
    self.car_age = 0.  # s the car's value has been car_last
    self.car_seen: tuple[int | None, int | None] = (None, None)  # the last (dash, nav) with a value
    self.car_gap = 0.  # s both have been blank
    self.car_drop_age = SCHOOL_DROP_MEMORY + 1.  # s since the car's value last fell by Units.disagree or more
    self.drop_base: tuple[int | None, bool] = (None, False)  # the applied limit (and from_map) when it did
    self.drop_to: int | None = None  # the car's value it fell to
    self.zone_base: tuple[int | None, bool] | None = None  # drop_base, while the school zone its sign marked lasts
    self.sign_car: int | None = None  # the car's value a School Crossing sign came with long after it: the street's own, no school zone
    self.implausible: int | None = None  # a big drop at speed the map contradicted (the freeway goes on): not applied while it lasts
    self.implausible_travel = 0.  # m since it was rejected
    self.dash_last: int | None = None
    self.osm_last: tuple[int | None, str] = (None, "")  # OSM's last (limit, road name)
    self.osm_age = 0.  # s OSM has had that limit on that road
    # the dash value while it is a sign the camera read: it left the nav's value by itself (the dash changing; the nav changing while the
    # dash keeps the old value is the dash lagging it, up to 2.6 s) or OSM confirmed it; None while the dash shows the nav's own limit
    self.reading: int | None = None
    self.ahead_decel = cfg.limit_ahead_decel_mps2
    self.ahead: tuple[int, int] | None = None  # (OSM's lower limit ahead, the limit before it) being slowed for
    self.ahead_distance = 0.  # m to its start, 0 once reached
    self.ahead_closest = 0.  # m, the shortest distance to its start so far
    self.ahead_past = 0.  # m since its start was reached (by mapd's distance)
    self.ahead_start = 0.  # m to its start when it was taken
    self.ahead_travel = 0.  # m the car has gone since it was taken (its own speed, whatever mapd reports)
    self.ahead_osm_low = False  # OSM's own limit has been the lower one
    self.ahead_dropped: tuple[int, int] | None = None  # the (ahead, current) pair last let go: not taken again while OSM reports the same
    self.ahead_road = ""  # OSM's road name when it was taken
    self.read_car: int | None = None  # the car's value the vote uses (the nav's, else the dash's; a blank bridged): the dash catching up with
                                      # the nav, or a camera reading the vote does not take, is no read
    self.read_at = -FRESH_READ_M  # m, travel where read_car last changed: the car read its limit (its first value: no read)
    self.read_road = ""  # OSM's road name where it did (the first one known since)
    self.carried = ""  # OSM's road the car turned onto with the limit it read before the turn ("" = none)
    self.turn_sign = False  # a School Crossing sign seen since the turn onto the carried road (the zone is on that road)
    self.turn_after = self.read_at  # m: a turn counts when its reference heading is past this (the read; or the change onto the carried road,
                                    # so a cross street mapd snaps to just after the turn is no second turn)
    self.travel = 0.  # m, the car's own
    self.trail: deque[tuple[float, float]] = deque(maxlen=round(TURN_BACK_M / TRAIL_STEP_M) + 1)  # (travel m, heading deg), TRAIL_STEP_M apart
    self.road_last = ""  # OSM's last road name
    self.turn_ref: tuple[float, float] | None = None  # (travel m, heading deg) TURN_BACK_M before OSM's road changed to road_last (None: none known)
    self.turn_from = 0.  # m, travel where it changed
    self.curve_age = CURVE_SIGN_MEMORY + 1.  # s since the camera last reported a curve warning sign
    self.freeway_at = -ADVISORY_FREEWAY_M - 1.  # m, travel when the limit in force was last a freeway's
    self.advisory: tuple[int, bool] | None = None  # the limit (and from_map) in force before a drop that may be a curve's advisory
    self.advisory_at = 0.  # m, travel where that drop was
    self.advisory_age = 0.  # s since that drop
    self.advisory_car: int | None = None  # the car's value it dropped to
    self.advisory_curve = False  # a curve warning sign came with it: the limit before it stays

  def _turn_start(self, road: str, bearing: float, v_ego: float) -> float | None:
    """Travel (m) where the turn onto OSM's road began while the car is turning (or has just turned) onto it, else None: its heading TURN_DEG
    off the one TURN_BACK_M before OSM's road changed."""
    if bearing < 0.:
      self.trail.clear()  # no heading (stale map data): the one before is no reference for the next road change
    moving = bearing >= 0. and v_ego > TURN_MIN_SPEED
    if moving and (not self.trail or self.travel - self.trail[-1][0] >= TRAIL_STEP_M):
      self.trail.append((self.travel, bearing))
    if road and road != self.road_last:
      self.turn_ref = self.trail[0] if self.road_last and self.trail else None
      self.turn_from, self.road_last = self.travel, road
    if (moving and self.turn_ref is not None and self.travel - self.turn_from <= TURN_WINDOW_M
        and abs((bearing - self.turn_ref[1] + 180.) % 360. - 180.) >= TURN_DEG):
      return self.turn_ref[0]
    return None

  def _update_advisory(self, car: int | None, o: int | None, road: str, curve_sign: bool, u: Units) -> None:
    """The curve advisory (see the module docstring): starts when the car's value changes to advisory_max or below, disagree or more under the
    limit in force (advisory_freeway or more), within ADVISORY_FREEWAY_M of it, with OSM on no road or a freeway-class one; a curve warning
    sign within CURVE_SIGN_MEMORY before or after it makes it the curve's. The car's value changing again with no curve sign that recent is
    a new reading (the ramp's end, or a posted limit), which ends it. road: OSM's road name. Call after osm_age and before car_last take this
    frame's values."""
    self.curve_age = 0. if curve_sign else self.curve_age + self.dt
    if self.applied is not None and self.applied >= u.advisory_freeway:
      self.freeway_at = self.travel
    off_freeway = o is not None and o < u.freeway
    street = bool(road) and o is None and self.osm_age >= STREET_SETTLE
    new_value = car != self.advisory_car and self.curve_age > CURVE_SIGN_MEMORY
    if self.advisory is not None and (car is None or off_freeway or street or car > u.advisory_max or new_value
                                      or self.travel - self.advisory_at > ADVISORY_MAX_M):
      self.advisory, self.advisory_curve = None, False
    if (self.advisory is None and car is not None and car != self.car_last and car <= u.advisory_max and self.applied is not None
        and self.applied - car >= u.disagree and not off_freeway and self.travel - self.freeway_at <= ADVISORY_FREEWAY_M):
      self.advisory, self.advisory_at, self.advisory_age, self.advisory_curve = (self.applied, self.applied_from_map), self.travel, 0., False
      self.advisory_car = car
    if self.advisory is not None:
      self.advisory_age += self.dt
      self.advisory_curve = self.advisory_curve or (self.curve_age <= CURVE_SIGN_MEMORY and self.advisory_age <= CURVE_SIGN_MEMORY)

  def _start_distance(self, v_ego: float, limit: float) -> float:
    """How far before a lower limit (m/s) openpilot has to start, at v_ego, to be at it there."""
    return v_ego * LIMIT_AHEAD_LAG + max(0., v_ego ** 2 - limit ** 2) / (2. * self.ahead_decel)

  def _limit_ahead(self, car: int | None, o: int | None, a: int | None, ahead_dist: float, v_ego: float, u: Units, road: str) -> int | None:
    """OSM's lower limit ahead to use now (display units), or None."""
    if self.ahead is not None:
      low, before = self.ahead
      grew = False
      if o == before and a == low:
        grew = ahead_dist > self.ahead_closest + LIMIT_AHEAD_NEAR
        self.ahead_closest = min(self.ahead_closest, ahead_dist)
      self.ahead_osm_low = self.ahead_osm_low or o == low
      reached = self.ahead_osm_low or self.ahead_closest <= LIMIT_AHEAD_NEAR
      if reached:
        self.ahead_past += v_ego * self.dt
      self.ahead_travel += v_ego * self.dt
      self.ahead_distance = 0. if reached else ahead_dist
      if car not in (before, low) or o not in (before, low):
        keep = False  # the car's limit or OSM's went elsewhere (or OSM is stale / missing)
      elif self.ahead_travel > self.ahead_start + LIMIT_AHEAD_CONFIRM:
        keep = False  # the car never confirmed it, or mapd's distance is frozen (no GPS fix)
      elif o == before and a != low and road and self.ahead_road and road != self.ahead_road:
        keep = False  # a turn onto another road before OSM's own limit changed: the lower stretch is on the road left (a renamed way with the
                      # same limit ahead keeps it)
      elif o == before:
        # OSM's lower stretch is over; before the start: OSM still has it ahead (not after a turn onto another road) and the car is heading for
        # it (not a cross street); past it: OSM's own limit has a little while to follow
        keep = not self.ahead_osm_low and (self.ahead_past <= LIMIT_AHEAD_OSM_LATE if reached else (a == low and not grew))
      else:
        keep = car != low  # OSM's own limit is the lower one: until the car has it too (the plain vote takes it then)
      if not keep:
        self.ahead, self.ahead_dropped = None, self.ahead
    if self.ahead_dropped != (a, o):
      self.ahead_dropped = None
    if (self.ahead is None and self.ahead_dropped is None and self.ahead_decel > 0. and a is not None and o is not None and car == o
        and u.school_max < a < o and o - a <= u.big_drop and a % LIMIT_STEP == 0 and v_ego > a * u.to_ms
        and 0. < ahead_dist <= self._start_distance(v_ego, a * u.to_ms) and self.travel - self.read_at + ahead_dist > FRESH_READ_M):
      self.ahead, self.ahead_distance, self.ahead_closest, self.ahead_past = (a, o), ahead_dist, ahead_dist, 0.
      self.ahead_start, self.ahead_travel, self.ahead_osm_low, self.ahead_road = ahead_dist, 0., False, road
    return self.ahead[0] if self.ahead is not None else None

  def update(self, dash: float, nav: float, osm: float, school_sign: bool, v_ego: float, is_metric: bool,
             ahead: float = 0., ahead_dist: float = 0., road: str = "", alive: bool = True, bearing: float = -1.,
             curve_sign: bool = False) -> VoteResult:
    """ahead, ahead_dist: OSM's limit ahead (m/s, 0 = none) and the distance to its start now (m), only from fresh map data (OSM's current limit
    may be missing: the next road's limit on a road OSM has none for); road: OSM's name of the current road ("" = unknown); alive: the car's
    producer is alive (a dead one's blank is no gap to bridge); bearing: the GPS heading (deg, < 0 = unknown); curve_sign: the camera reports a
    curve warning sign."""
    u = KPH if is_metric else self.mph
    sign_onset = school_sign and self.school_sign_age > SCHOOL_SIGN_MEMORY
    self.school_sign_age = 0. if school_sign else self.school_sign_age + self.dt
    d, n, o, a, v = _units(dash, u), _units(nav, u), _units(osm, u), _units(ahead, u), int(round(v_ego / u.to_ms))
    self.travel += v_ego * self.dt
    back_after_gap = False
    if d is None and n is None:
      self.car_gap += self.dt
      if alive and self.car_gap <= CAR_GAP_HOLD:
        d, n = self.car_seen
    else:
      back_after_gap = self.car_gap > CAR_GAP_HOLD
      self.car_seen, self.car_gap = (d, n), 0.
    car = n if n is not None else d
    if car is not None:
      new_read = self.read_car is not None and car != self.read_car
      # the first value, or one back after a blank too long to bridge, is the car's for this road (not a read)
      if new_read or self.read_car is None or back_after_gap:
        self.read_road, self.carried = road, ""
        if new_read:
          self.read_at = self.turn_after = self.travel
      self.read_car = car
    self.read_road = self.read_road or road
    turn_start = self._turn_start(road, bearing, v_ego)
    if road and road == self.read_road:
      self.carried = ""  # back on the road the car read its limit on
    elif road and turn_start is not None and self.read_road:
      if self.read_at >= turn_start:
        self.read_road = road  # read in the turn (before OSM named the new road): the new road's
      elif turn_start > self.turn_after and road != self.carried:
        self.carried, self.turn_after, self.turn_sign = road, self.turn_from, False
    dropped = car is not None and self.car_last is not None and self.car_last - car >= u.disagree
    if dropped:
      self.car_drop_age, self.drop_base, self.drop_to = 0., (self.applied, self.applied_from_map), car
    else:
      self.car_drop_age += self.dt
    self.car_age = self.car_age + self.dt if car == self.car_last else 0.
    if sign_onset:
      self.sign_car = car if self.car_age > SCHOOL_DROP_MEMORY else None
    elif car != self.sign_car:
      self.sign_car = None
    sign_counts = self.sign_car is None
    self.osm_age = self.osm_age + self.dt if (o, road) == self.osm_last else 0.
    self.osm_last = (o, road)
    self._update_advisory(car, o, road, curve_sign, u)
    self.car_last = car if car is not None else self.car_last
    if d is None or n is None or d == n:
      self.reading = None
    elif d != self.dash_last or d == o:
      self.reading = d
    self.dash_last = d
    turned = bool(self.carried) and road != self.read_road
    self.turn_sign = turned and (self.turn_sign or school_sign)
    cand, from_map, school = vote(d, n, o, self.school_sign_age <= SCHOOL_SIGN_MEMORY and sign_counts, v, u, self.reading, self.applied)
    if school and turned and not self.turn_sign:
      # the car's school-zone value is carried across a turn with no School Crossing sign since: the zone (and its street's limit) was the road
      # left (14e 24:08 SFM Blvd's 40 kept on Monogram Ave's 25; 27:08 OSM's 40 taken on the turn): the plain vote and the carry decide
      cand, from_map, _ = vote(d, n, o, False, v, u, self.reading, self.applied)
      school = False
    carry = (bool(self.carried) and road == self.carried and not school and car is not None and o is not None and u.school_min <= o < car
             and o % LIMIT_STEP == 0)
    if carry:
      cand, from_map = o, True  # the car's limit is the road's before the turn: OSM's lower one for this one
    ahead_u = self._limit_ahead(o if carry else car, o, a, ahead_dist, v_ego, u, road)

    if not school:
      self.zone_base = None
    else:  # the street's own limit: OSM's above the zone's (or at it with the dash and the nav), else a sign the camera read above the zone's
      # limit, else the one before the zone
      # the zone's 25 already applied as a plain limit: the one before it. Only a drop onto the zone's value: an earlier drop to another one
      # (16f 5:52.3 Lassen St's 40 -> Variel Ave's 30, the nav's school 25 8 s later) left that limit's road
      if (self.zone_base is None and school_sign and sign_counts and self.car_drop_age <= SCHOOL_DROP_MEMORY
          and car == self.drop_to):
        self.zone_base = self.drop_base
      if o is not None and car is not None and (o > car or (o == car and d == n)):
        cand, from_map = o, True  # all three on the zone's value: that is the street's own limit
      elif self.reading is not None and self.reading > u.school_max:
        cand, from_map = self.reading, False
      elif self.zone_base is not None and self.zone_base[0] is not None:
        cand, from_map = self.zone_base
      else:
        cand, from_map = self.applied, self.applied_from_map

    if self.advisory_curve and self.advisory is not None and not school:
      cand, from_map = self.advisory  # the car's value is the curve's advisory: the limit before it
    if ahead_u is not None and cand is not None and cand > ahead_u:
      cand, from_map = ahead_u, True

    if self.implausible is not None:
      self.implausible_travel += v_ego * self.dt
      if cand != self.implausible or o is not None or self.implausible_travel > IMPLAUSIBLE_MAX_M:
        self.implausible = None  # gone, OSM has a limit now (the plain vote and the big-drop hold decide), or far enough to look again
    if cand is None or cand == self.applied or cand == self.implausible:
      self.pending, self.pending_time = None, 0.
    else:
      if cand != self.pending:
        self.pending, self.pending_time = cand, 0.
      self.pending_time += self.dt
      big_drop = False
      if self.applied is None:
        hold = 0.
      elif cand > self.applied:
        # the dash and the nav catching up with OSM's limit that has persisted already: no second wait (174 11:42.5: OSM 40 for 8 s, the nav
        # 40, the camera 40 0.2 s later; the 2 s hold chimed at 41 mph in the old 30). Both maps changing together (a cross street snap) waits,
        # so does a new road (OSM's age restarts on any road change) and stale map data (road "")
        # the limit before a drop the curve sign showed to be an advisory: at once, it was in force there
        restore = self.advisory_curve and self.advisory is not None and cand == self.advisory[0]
        hold = 0. if (d == n == o == cand and road and self.osm_age >= RAISE_HOLD) or restore else RAISE_HOLD
      elif self.applied - cand > u.big_drop and v > u.fast and not (o == cand and car == cand):
        # the dash mostly shows the nav's own map limit (dash == nav is one source), but a car already slowed well under the old limit has
        # left the freeway (an off-ramp 65 -> 30 with no OSM); at freeway speed it may be a nav snap
        big_drop = True
        hold = BIG_DROP_CAR_HOLD if d == n == cand and v <= self.applied - u.big_drop else BIG_DROP_HOLD
      else:
        hold = DROP_HOLD
      if self.pending_time >= hold:
        if (big_drop and self.applied is not None and v > self.applied - u.big_drop and o is None and a is not None
            and a >= max(self.applied, u.freeway)):
          # OSM has no limit for this road and the next one is a freeway at the old limit (a freeway-to-freeway connector), and the car is
          # still at freeway speed: the car's map alone reads the freeway as 40-45 there, so the drop is not applied while the car shows it
          self.implausible, self.implausible_travel = cand, 0.
        else:
          self.applied, self.applied_from_map = cand, from_map
        self.pending, self.pending_time = None, 0.

    limit = self.applied * u.to_ms if self.applied else 0.
    distance = self.ahead_distance if self.ahead is not None and self.applied == self.ahead[0] else 0.
    in_force = self.ahead[1] * u.to_ms if distance > 0. and self.ahead is not None else limit
    return VoteResult(limit, self.applied_from_map, distance, in_force)
