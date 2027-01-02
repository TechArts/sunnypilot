"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Wait for green at a mapped light, logged in longitudinalPlanSP.waitForGreen. The start-on-red guard (DriverProfile wait_for_green.hold;
computed and logged as guardHold either way): at a stop with no car ahead at a mapped traffic light (map_signals, taken on the approach
and kept while stopped), with openpilot longitudinal active, a red from traffic_lightd latches until its green; while latched, or before
any green within CROSSING_HOLD_S of a car crossing ahead on the radar, the planner keeps the plan a stop with no positive accel
(LongitudinalPlannerSP.start_on_red_guard). A hold on while traffic_lightd is still collecting is kept until its first read of the stop.
Driver gas, RES+ or a car ahead in the queue release it until the car next moves (long off does not). A car ahead is the lead since before
the stop (a car crossing through the lane is not: one first seen after the stop, or with a crossing at or short of it as it became steady).
No timeout: after prompt_s one prompt chime, the hold stays.

The stop-sign hold (the same switch and plan hold, logged as signHold): stopped at a mapped stop sign (SIGN_NEAR_M short of its mapped line
to SIGN_PAST_M past it, no mapped light), with openpilot longitudinal active, the plan stays a stop while a car crossing toward or across
the car's path (toward_path) within SIGN_CROSS_M was seen within CROSSING_HOLD_S; then the usual go rules. Gas, RES+ or a car ahead release
it as they release the guard.

The cross-traffic alarm (logged as wouldAlarm): the car moves off or creeps (below ALARM_MAX_SPEED, wheel near straight, in drive) while a
car is crossing toward or across its path ahead, its track seen with the wheel near straight throughout. It sounds (crossTrafficAlert, with
openpilot longitudinal on or off) below ALERT_MAX_SPEED, once per move-off: again only after the car stops or passes ALARM_MAX_SPEED, and
not on a move-off at a mapped light's green. Behind a close lead the alarm takes only a crossing within CROSS_PAST_LEAD_M past it
(cross_reach). The alert takes fewer (alarm_crossing): near a mapped stop sign only one within SIGN_CROSS_M; behind a car ahead none beside
it, and past it only a near one away from a stop sign.
"""
from collections import defaultdict, deque
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.car.main_button_engage import RESUME_BUTTONS
from openpilot.sunnypilot.selfdrive.controls.lib.flashing_red import FlashingRed
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import (GO_SIDE_DECEL, LIGHT, LIGHTS, SIGNALS_PATH, MapAhead, MapSignals,
                                                                      stop_decel)
from openpilot.sunnypilot.selfdrive.controls.lib.op_long import op_long_active
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, WaitForGreenHold
from openpilot.sunnypilot.selfdrive.controls.lib.stop_sign_stop import NEAR_M as SIGN_NEAR_M, NEW_SIGN_M
from openpilot.sunnypilot.selfdrive.traffic_light.approach import HOLD_S as APPROACH_HOLD_S, NEW_LIGHT_M
from openpilot.sunnypilot.selfdrive.traffic_light.light_colour import STOPPED_SPEED

TrafficLightState = custom.TrafficLightSP.State
GearShifter = structs.CarState.GearShifter

# plannerd subscribes these for update() without letting them mark the plan invalid: a missing one turns wait-for-green off, not openpilot
WAIT_FOR_GREEN_SERVICES = ["gpsLocationSP", "radarTracks", "trafficLightSP"]

# a crossing car on the radar: 5-50 m ahead, within 20 m sideways, its sideways position over the last 0.5 s a straight line at 6-25 m/s
# covering >= 2.5 m (residual < 1 m, range spread <= 3 m: one object); 3 m/s also flags people and slow noise at most stops
# (wait-for-green-study.md)
CROSS_D = (5.0, 50.0)
CROSS_Y = 20.0
CROSS_VLAT = (6.0, 25.0)
CROSS_MIN_DY = 2.5
CROSS_WINDOW_S = 0.5
CROSS_MIN_PTS = 5
CROSS_MAX_RESIDUAL = 1.0
CROSS_MAX_D_SPREAD = 3.0
CROSS_MAX_STILL = 0.5  # share of frames a crossing track may keep its sideways position: a parked object's points step, a moving car glides
# m: behind a radar lead within CROSS_LEAD_M (a queue, or a car at the line) a crossing toward the path counts only up to CROSS_PAST_LEAD_M
# past the lead: the cross lanes just ahead of it. The true alarms behind a lead had the crossing car 11-13 m past it; a car on the far
# side of the intersection 41 m past a lead 5 m ahead is no hazard to a creep in the queue
CROSS_LEAD_M = 15.0
CROSS_PAST_LEAD_M = 20.0

MOVING_SPEED = 1.0  # m/s: the map lookup runs above this (the GPS bearing at a crawl is noise)
APPROACH_S = 5.0  # s: a light seen this long before the stop counts for the stop
AHEAD_LIGHT_M = 40.0  # m: a light on the path this close to its stop line counts as the stop's light
CREEP_M = 6.0  # m: a re-stop within this of a stop at a mapped light is at the same light (a creep on red), though the lookup lost it
GREEN_GO_M = 50.0  # m: a move-off at a mapped light's green is past the intersection this far on (a crawl in slow traffic never stops)
# the lookup loses a stop sign within map_signals.AHEAD_MIN_M of its mapped line, and the line is off the painted one by a few metres either
# way: the last sighting is counted down by the distance driven, and a stop from SIGN_NEAR_M short of the mapped line to SIGN_PAST_M past it
# is at the sign. A farther sign seen while the kept one is still ahead (the lookup moves on once it loses it) waits until that one is passed.
# After a stop at the sign, a creep of more than CREEP_M from it leaves the sign: a re-stop farther on is in the intersection.
SIGN_PAST_M = 10.0
# m: at a stop sign a crossing counts only this close (the cross street is right ahead); farther, the radar's tracks on cars parked across
# a T junction pass as crossing. At lights CROSS_D's 50 m: a wide intersection
SIGN_CROSS_M = 25.0
LEAD_AHEAD_M = 30.0  # m: a radar lead this close, steadily for LEAD_STEADY_S, is a car ahead (it is followed, no hold)
LEAD_STEADY_S = 2.0  # s: a car crossing through the lane is the lead for ~0.5 s (bf 28:41)
# red heads read only inside the lead's box (traffic_lightd noRed with redHeads) count as a red while the lead that boxed them is still
# within BOXED_LEAD_M, and for BOXED_LEAD_S after it moved on or left: a signal's head it uncovers reads red by then (light_colour.
# BOXED_RED_FRAMES), its own lamps leave with it
BOXED_LEAD_M = 12.0  # m
BOXED_LEAD_S = 1.0  # s
CROSSING_HOLD_S = 1.0
LIGHT_MSG_MAX_AGE = 1.0  # s
ALARM_MAX_SPEED = 4.5  # m/s (10 mph): above it, and in turns, what the radar sees sweeps sideways
ALARM_MIN_SPEED = 0.3  # m/s
# m/s (5.6 mph): the alarm sounds only while the car is still starting or creeping. The real alarms on video came at 0.3-1.6 m/s; the alarms
# at 2.9-4.4 m/s were after the move-off (a parked car at the kerb, a parking lot, a launch at a green; ShadowAnalyst §3)
ALERT_MAX_SPEED = 2.5
# moving with the wheel turned, the radar frame turns with the car: a parked car ahead sweeps sideways like a crossing one (0.18 rad/s
# of yaw out of a turn: 8.5 m/s at 47 m), and the sweep lasts while the wheel unwinds past straight. So the alarm takes a crossing only
# when the wheel was near straight over its whole CROSS_WINDOW_S track (turn_t).
ALARM_MAX_STEER_DEG = 20.0
ALARM_MIN_ACCEL = 0.1  # m/s^2: moving off or creeping forward, not braking toward a stop
ALARM_TIME_TO_PATH = 2.0  # s for a crossing car to reach the car's line
ALARM_PATH_Y = 3.0  # m: already in the car's line
# m: behind a car ahead (car_ahead) the move-off is a creep in the queue: the alert takes a crossing past the lead only in the cross lanes
# right ahead, this close. Farther, what the radar took as crossing was cars parked or stopped at the side and ghosts (drives 13c-141: those
# tracks 23.8-30.8 m out behind a lead 4-13 m ahead; the true crossings past a lead 17.5-20.2 m out). First at the line the whole
# intersection counts (CROSS_D): a car crossing 29 m out on a creep on red (relaunch_f6_0721)
ALARM_LEAD_CROSS_M = 22.0
# m from a car ahead's dRel (its rear): a crossing track in this band is beside it, a car in the next lane (140 21:36: 0.6 m past it), not
# one crossing between the car and it (a car's width short of it) or ahead of it (a car's length past it)
ALARM_BESIDE_LEAD = (-2.0, 4.0)
NEVER = 1e3  # s
# RESUME_BUTTONS' bits in selfdriveStateSP.buttonsPressed / buttonsReleaseToggle, latched at 100 Hz: a press shorter than a 20 Hz planner
# frame counts
RESUME_MASK = sum(1 << int(b) for b in RESUME_BUTTONS)

# a yellow (or red) in the approach window at a mapped light ahead (traffic_lightd, approach.py): a stop at the mapped line, when it needs at
# most map_signals.GO_SIDE_DECEL; closer than that the car is past the point it can stop and goes on (the dilemma zone). Shadow: logged only.
YELLOW_MIN_SPEED = 4.5  # m/s
# the red cue's map source (red_light_alert.map_red_late): a red in the approach window at a mapped light ahead, or an amber first read at
# least AMBER_RED_S from the line at the current speed, which turns red before the car gets there (a yellow lasts 3-5 s; the longest in the
# fixtures, amber at 65 m to red at the line, ~5 s). Not at a crossing light, whose amber is often a flashing caution (a mid-block crossing
# read amber 6.4 s out that the driver passed on its green). It counts once it has read so for RED_CONFIRM_S, longer than approach.HOLD_S
# (1 s), through which the approach state carries a lamp seen for a frame or two: one glimpse, held, is not a red to cue for (the true reds
# in the fixtures had read 1.75-3.9 s at their cue; a two-frame red the driver drove on through, 1.2 s). A red credited from an amber lapses
# AMBER_RED_S + RED_CONFIRM_S after it with no red read (a flashing yellow, which never turns red). A new light (the lookup's distance jumps up
# NEW_LIGHT_M) starts unread: the approach state carries the last light's red into it for up to approach.HOLD_S.
AMBER_RED_S = 5.0  # s
RED_CONFIRM_S = 1.5  # s
# a green at the mapped light ahead (green_ahead: the cruise gain's map gate and hold are off) counts only when the approach first read it
# GREEN_MIN_M or more short of the line, and holds while it keeps reading green. Closer, the window reads red heads green (fixtures, picture
# checked: red_112_0125 12 m, cue_112_1047 14 m, yellow_dd_0223 14 m, redcue_123_5716 24 m, overspeed_ff_4008 28 m; the nearest true
# green, pass_de_0128, 32 m, does not lift). Nor for NEW_LIGHT_GREEN_S after the lookup moves on to the next light: the approach state
# carries the last light's green into it for up to approach.HOLD_S, plus a traffic_lightd read (READ_HZ 5) to read the new one.
GREEN_MIN_M = 35.0  # m
NEW_LIGHT_GREEN_S = APPROACH_HOLD_S + 0.2  # s


@dataclass(frozen=True)
class Crossing:
  d_rel: float
  y_rel: float  # m, + left (radar frame)
  v_lat: float  # m/s, + to the left
  track_id: int  # radarTracks trackId (radarState's lead names its track the same way)


class CrossingDetector:
  def __init__(self):
    self.hist: dict[int, deque] = defaultdict(deque)

  def reset(self) -> None:
    self.hist.clear()

  def update(self, t: float, points) -> list[Crossing]:
    """points: radarTracks points (trackId, dRel, yRel). The crossing cars in this frame."""
    out = []
    seen = set()
    for p in points:
      seen.add(p.trackId)
      h = self.hist[p.trackId]
      h.append((t, p.dRel, p.yRel))
      while h and t - h[0][0] > CROSS_WINDOW_S:
        h.popleft()
      if len(h) < CROSS_MIN_PTS or not (CROSS_D[0] <= p.dRel <= CROSS_D[1]) or abs(p.yRel) > CROSS_Y:
        continue
      ts, ds, ys = (np.array(x) for x in zip(*h, strict=True))
      if np.ptp(ds) > CROSS_MAX_D_SPREAD or np.ptp(ys) < CROSS_MIN_DY or np.mean(np.diff(ys) == 0.0) > CROSS_MAX_STILL:
        continue
      a, b = np.polyfit(ts - ts[0], ys, 1)
      if CROSS_VLAT[0] <= abs(a) <= CROSS_VLAT[1] and np.max(np.abs(ys - (a * (ts - ts[0]) + b))) < CROSS_MAX_RESIDUAL:
        out.append(Crossing(float(p.dRel), float(p.yRel), float(a), int(p.trackId)))
    for k in [k for k in self.hist if k not in seen]:
      del self.hist[k]
    return out


def toward_path(c: Crossing) -> bool:
  """In the car's line already, or reaching it within ALARM_TIME_TO_PATH."""
  if abs(c.y_rel) <= ALARM_PATH_Y:
    return True
  return c.y_rel * c.v_lat < 0 and abs(c.y_rel) / abs(c.v_lat) <= ALARM_TIME_TO_PATH


def cross_reach(lead) -> float:
  """m: the farthest crossing toward the path that counts, given radarState.leadOne."""
  return lead.dRel + CROSS_PAST_LEAD_M if lead.present and lead.dRel <= CROSS_LEAD_M else CROSS_D[1]


def alarm_crossing(c: Crossing, lead, car_ahead: bool, at_sign: bool) -> bool:
  """A crossing toward the path within cross_reach that the alert takes. Near a mapped stop sign only one within SIGN_CROSS_M. Behind a car
  ahead none beside it (ALARM_BESIDE_LEAD); past it only one within ALARM_LEAD_CROSS_M, and none at a stop sign: the lead takes the sign
  first, and the car stops at the line itself. A car crossing close ahead is often taken as the lead itself: its track counts as with no car
  ahead."""
  if car_ahead and c.track_id != lead.radarTrackId:
    past = c.d_rel - lead.dRel
    if past > ALARM_BESIDE_LEAD[0]:
      return past >= ALARM_BESIDE_LEAD[1] and not at_sign and c.d_rel <= ALARM_LEAD_CROSS_M
  return not at_sign or c.d_rel <= SIGN_CROSS_M


def load_signals(path: str = SIGNALS_PATH) -> MapSignals:
  """The signals file, or an unloaded lookup (always invalid) when it can't be read: it is copied to the car by hand."""
  try:
    return MapSignals(path)
  except Exception:
    cloudlog.exception("wait_for_green: signals file unreadable, map lookup off")
    return MapSignals("")


class WaitForGreen:
  def __init__(self, signals: MapSignals | None = None, config: WaitForGreenHold = DEFAULT_PROFILE.wait_for_green):
    self.config = config
    self.map_ahead = MapAhead(signals if signals is not None else load_signals())
    self.crossing = CrossingDetector()
    self.last_light_t = -NEVER
    self.last_crossing_t = -NEVER
    self.last_toward_t = -NEVER
    self.last_near_toward_t = -NEVER  # the last crossing toward the path within SIGN_CROSS_M
    self.last_alert_toward_t = -NEVER  # the last crossing the alert takes (alarm_crossing)
    self.turn_t = -NEVER  # the last frame moving with the wheel turned (ALARM_MAX_STEER_DEG)
    self.lead_since = None
    self._lead_crossed = False  # a crossing at or short of the lead seen within CROSSING_HOLD_S while it was not yet steady
    self._near_cross_t, self._near_cross_d = -NEVER, NEVER  # s, m: the nearest crossing of the last CROSSING_HOLD_S or so
    self.crossing_age = NEVER
    self.stopped = False
    self.stop_t = 0.0  # s, the frame the car stopped
    self.creep_m: float | None = None  # m driven since the last stop at a mapped light, until past CREEP_M
    self.creep_t = 0.0  # s, the frame creep_m was last counted at
    self.mapped_light = False
    self.stop_sign = False  # this stop is at a mapped stop sign's line (and not at a mapped light)
    self._sign_left: float | None = None  # m to the line of the last mapped stop sign seen ahead, counted down by the distance driven
    self._sign_t = 0.0  # s, the frame _sign_left was last counted at
    self._sign_floor = -SIGN_PAST_M  # m: _sign_left below this leaves the sign
    self.light_state = TrafficLightState.none
    self.light_red_behind_lead = False
    self._boxed_lead_t = -NEVER  # s, the last frame with a radar lead within BOXED_LEAD_M
    self.would_alarm = False
    self.cross_alert = False  # this frame: the alarm sounds (below ALERT_MAX_SPEED, the first time since the car stopped or passed ALARM_MAX_SPEED)
    self._alerted = False
    # m driven since this move-off's green at a mapped light: no alert until the car stops, passes ALARM_MAX_SPEED or GREEN_GO_M (None: no
    # green move-off)
    self._green_go_m: float | None = None
    self._green_go_t = 0.0  # s, the frame _green_go_m was last counted at
    self.yellow_state = TrafficLightState.none
    self.yellow_would_brake = False
    self.yellow_accel = 0.0
    self.red_ahead = False  # the approach reads red at the mapped light ahead, or an amber that turns red first (AMBER_RED_S)
    self.red_since = 0.0  # s, the frame red_ahead turned on
    self.red_age = 0.0  # s red_ahead has been on
    self.red_from_amber = False  # red_ahead is an amber's credit, no red read since
    self._light_m: float | None = None  # m to the mapped light ahead at the last update, None without one
    self._new_light_t = -NEVER  # s, the frame the lookup last moved on to the next light
    self._green_far = False  # the green the approach reads was first read GREEN_MIN_M or more short of this light's line
    self.flashing_red = FlashingRed()  # the approach window at the mapped light ahead reads a flashing red: a stop sign (stop_cue.py)
    self.green_ahead = False  # this frame: a green that counts (GREEN_MIN_M, NEW_LIGHT_GREEN_S) at the mapped light ahead
    self.red_latch = False  # start-on-red guard: traffic_lightd read red at this stop, no green since
    self.green_seen = False
    self.released = False  # gas, RES+ or a car ahead at this stop (long off does not release it)
    self.guard_hold = False  # the guard's hold, logged with the guard off too
    self.sign_hold = False  # the stop-sign hold, logged with the hold off too
    self.hold = False  # it acts (config.hold)
    self.hold_since = 0.0
    self.hold_prompt = False  # this frame: the hold reached config.prompt_s (one chime per hold)
    self._prompted = False
    self._release_toggle: int | None = None

  def update(self, sm: messaging.SubMaster, stop_dist: float | None) -> None:
    CS = sm['carState']
    v = CS.vEgo
    t = sm.logMonoTime['modelV2'] * 1e-9

    if self.creep_m is not None:
      self.creep_m += v * max(t - self.creep_t, 0.0)
      self.creep_t = t
      if self.creep_m > CREEP_M:
        self.creep_m = None
    if self._sign_left is not None:
      self._sign_left -= v * max(t - self._sign_t, 0.0)
      self._sign_t = t
      if self._sign_left < self._sign_floor:
        self._sign_left, self.stop_sign = None, False
    if v > MOVING_SPEED:
      r = self.map_ahead.update(sm, stop_dist)
      light_ahead = r.ahead is not None and r.ahead.kind in LIGHTS and r.ahead.distance <= AHEAD_LIGHT_M
      if (r.near_stop in LIGHTS or light_ahead):
        self.last_light_t = t
      sign_m = self.map_ahead.stop_sign_ahead_m()
      if sign_m is not None and (self._sign_left is None or sign_m <= self._sign_left + NEW_SIGN_M):
        self._sign_left, self._sign_t, self._sign_floor = sign_m, t, -SIGN_PAST_M
      self.stopped = self.mapped_light = self.stop_sign = False
      self.red_latch = self.green_seen = self.released = False
    elif v < STOPPED_SPEED and not self.stopped:
      self.stopped, self.stop_t = True, t
      self.mapped_light = t - self.last_light_t <= APPROACH_S or self.creep_m is not None
      self.creep_m, self.creep_t = (0.0 if self.mapped_light else None), t
      left = self._sign_left
      self.stop_sign = not self.mapped_light and left is not None and left <= SIGN_NEAR_M
      if self.stop_sign and left is not None:
        self._sign_floor = max(-SIGN_PAST_M, left - CREEP_M)

    lead = sm['radarState'].leadOne
    if lead.present and lead.dRel <= BOXED_LEAD_M:
      self._boxed_lead_t = t
    if lead.present and lead.dRel < LEAD_AHEAD_M:
      if self.lead_since is None:
        self.lead_since, self._lead_crossed = t, False
    else:
      self.lead_since = None
    car_ahead = self.lead_since is not None and t - self.lead_since >= LEAD_STEADY_S
    at_sign = not self.mapped_light and self._sign_left is not None and self._sign_left <= SIGN_NEAR_M
    if sm.updated['radarTracks'] and v < ALARM_MAX_SPEED:
      crossings = self.crossing.update(sm.logMonoTime['radarTracks'] * 1e-9, sm['radarTracks'].points)
      if crossings:
        self.last_crossing_t = t
        d = min(c.d_rel for c in crossings)
        if t - self._near_cross_t > CROSSING_HOLD_S or d <= self._near_cross_d:
          self._near_cross_t, self._near_cross_d = t, d
      reach = cross_reach(lead)
      toward = [c for c in crossings if toward_path(c) and c.d_rel <= reach]
      if toward:
        self.last_toward_t = t
      if any(alarm_crossing(c, lead, car_ahead, at_sign) for c in toward):
        self.last_alert_toward_t = t
      if any(c.d_rel <= SIGN_CROSS_M for c in toward):
        self.last_near_toward_t = t
    elif v >= ALARM_MAX_SPEED:
      self.crossing.reset()
    self.crossing_age = min(t - self.last_crossing_t, NEVER)
    since = self.lead_since
    if since is not None and t - since <= LEAD_STEADY_S and t - self._near_cross_t <= CROSSING_HOLD_S and \
       self._near_cross_d <= lead.dRel + ALARM_BESIDE_LEAD[1]:
      self._lead_crossed = True
    # the queue: a lead since before the car stopped, with no crossing at or short of it while it became steady (that lead is a car crossing
    # through the lane: below 4 m/s radard takes a radar point near the path as the lead). Only it releases the guard: 151 7:50.7, cars
    # crossing just ahead were the lead 15-19 m out for 2.0 s at a red, released it, and openpilot launched on the red. Cross traffic beyond
    # the lead keeps the queue (141 11:42, fe 82:40). Not restarted on another radarTrackId: at a standstill the radar renumbers a queue's lead
    # (that lost 7 of the fixtures' 16 queue releases at mapped lights)
    queue_lead = since is not None and car_ahead and since <= self.stop_t and not self._lead_crossed

    light_fresh = sm.alive['trafficLightSP'] and sm.valid['trafficLightSP'] and \
      t - sm.logMonoTime['trafficLightSP'] * 1e-9 <= LIGHT_MSG_MAX_AGE
    self.light_state = sm['trafficLightSP'].state if light_fresh else TrafficLightState.none
    # noRed with red heads: the stop's red heads were all inside the lead's box (its lamps, or a signal behind it)
    self.light_red_behind_lead = self.light_state == TrafficLightState.noRed and sm['trafficLightSP'].redHeads > 0 and \
      t - self._boxed_lead_t <= BOXED_LEAD_S
    self._update_yellow(t, v, sm['trafficLightSP'].approachState if light_fresh else TrafficLightState.none)
    if not light_fresh:
      self.flashing_red.reset()
    elif sm.updated['trafficLightSP']:
      tl = sm['trafficLightSP']
      self.flashing_red.update(sm.logMonoTime['trafficLightSP'] * 1e-9, tl.approachDistance, tl.windowRed, tl.windowAmber, tl.windowGreen)
    # a live red is the guard's evidence; a live or map-confirmed green clears it even with no fresh live read (occluded by a lead at a queue)
    green_confirmed = self.light_state == TrafficLightState.green or self.green_ahead
    if v > ALARM_MIN_SPEED and abs(CS.steeringAngleDeg) >= ALARM_MAX_STEER_DEG:
      self.turn_t = t
    moving_off = bool(ALARM_MIN_SPEED < v < ALARM_MAX_SPEED and CS.aEgo > ALARM_MIN_ACCEL and not CS.brakePressed and
                      CS.gearShifter == GearShifter.drive)
    self.would_alarm = moving_off and self._crossing_now(t, self.last_toward_t)
    if v < STOPPED_SPEED or v >= ALARM_MAX_SPEED:
      self._alerted, self._green_go_m = False, None
    if self._green_go_m is not None:
      self._green_go_m += v * max(t - self._green_go_t, 0.0)
      self._green_go_t = t
      if self._green_go_m > GREEN_GO_M:
        self._green_go_m = None
    # a green while the stop is mapped (a red read after it ends it), kept past MOVING_SPEED where mapped_light ends (145 4:21: the alert on a
    # launch at a green, at 1.0 m/s; green_f5_3129: the read lost 0.1 s before)
    if self.mapped_light and green_confirmed:
      if self._green_go_m is None:
        self._green_go_m, self._green_go_t = 0.0, t
    elif self.mapped_light and self.light_state == TrafficLightState.red:
      self._green_go_m = None
    self.cross_alert = (moving_off and v < ALERT_MAX_SPEED and not self._alerted and self._green_go_m is None and
                        self._crossing_now(t, self.last_alert_toward_t))
    self._alerted = self._alerted or self.cross_alert
    ss_sp = sm['selfdriveStateSP']
    resume = bool(ss_sp.buttonsPressed & RESUME_MASK) or \
      (self._release_toggle is not None and bool((ss_sp.buttonsReleaseToggle ^ self._release_toggle) & RESUME_MASK))
    self._release_toggle = ss_sp.buttonsReleaseToggle
    self._update_guard(t, CS, op_long_active(sm['carControl']), queue_lead, resume, green_confirmed)

  def _crossing_now(self, t: float, toward_t: float) -> bool:
    """A crossing toward the path seen within CROSS_WINDOW_S (at toward_t), its track taken with the wheel near straight throughout."""
    return t - toward_t <= CROSS_WINDOW_S and toward_t - CROSS_WINDOW_S > self.turn_t

  def _update_guard(self, t: float, CS, long_active: bool, queue_lead: bool, resume: bool, green_confirmed: bool) -> None:
    if green_confirmed:
      self.red_latch, self.green_seen = False, True
    # long off does not release: the hold needs long active anyway, and engaging with SET at the red arms it again. Not re-armed when the
    # queue's lead leaves on the red: the release hands the stop to following the lead, and a lead lost to a radar dropout would hold for good
    if self.stopped and (CS.gasPressed or queue_lead or resume):
      self.released = True
    armed = self.stopped and self.mapped_light and long_active and not self.released  # a car ahead in the queue already released it
    if armed and self.light_state == TrafficLightState.red:
      self.red_latch = True
    crossing = not self.green_seen and self.crossing_age <= CROSSING_HOLD_S
    # cross traffic at the stop is the red's evidence until the light is read: a hold on is not dropped for the 2 s the read takes
    unread = self.guard_hold and self.light_state == TrafficLightState.collecting
    hold = bool(armed and (self.red_latch or crossing or unread))
    if hold and not self.guard_hold:
      self.hold_since, self._prompted = t, False
    self.guard_hold = hold
    toward = t - self.last_near_toward_t <= CROSSING_HOLD_S
    self.sign_hold = bool(self.stopped and self.stop_sign and long_active and not self.released and toward)
    self.hold = (hold or self.sign_hold) and self.config.hold
    self.hold_prompt = hold and self.config.hold and not self._prompted and t - self.hold_since >= self.config.prompt_s
    self._prompted = self._prompted or self.hold_prompt

  def _update_yellow(self, t: float, v: float, state) -> None:
    light = self.map_ahead.light_ahead()
    was = self.yellow_state
    self.yellow_state = state if light else TrafficLightState.none
    self.yellow_would_brake, self.yellow_accel = False, 0.0
    if self.yellow_state in (TrafficLightState.amber, TrafficLightState.red) and v > YELLOW_MIN_SPEED:
      need = stop_decel(v, self.map_ahead.ahead_distance)
      if need <= GO_SIDE_DECEL:
        self.yellow_would_brake, self.yellow_accel = True, -need
    d = self.map_ahead.ahead_distance
    if light and self._light_m is not None and d > self._light_m + NEW_LIGHT_M:  # the lookup moved on to the next light
      self.red_ahead = self.red_from_amber = False
      was = TrafficLightState.none
      self._new_light_t = t
    self._light_m = d if light else None
    green = self.yellow_state == TrafficLightState.green
    if green and was != TrafficLightState.green:  # a green's first read at this light
      self._green_far = d >= GREEN_MIN_M
    self._green_far = green and self._green_far
    self.green_ahead = self._green_far and t - self._new_light_t > NEW_LIGHT_GREEN_S
    red = self.red_ahead
    if self.yellow_state == TrafficLightState.red:
      red, self.red_from_amber = True, False
    elif self.yellow_state != TrafficLightState.amber:
      red = self.red_from_amber = False
    elif was not in (TrafficLightState.amber, TrafficLightState.red):  # an amber's first frame; after a red it stays that red
      red = self.red_from_amber = self.map_ahead.ahead_kind == LIGHT and d > v * AMBER_RED_S
    elif self.red_from_amber and t - self.red_since > AMBER_RED_S + RED_CONFIRM_S:
      red = self.red_from_amber = False
    if red and not self.red_ahead:
      self.red_since = t
    self.red_ahead = red
    self.red_age = t - self.red_since if red else 0.0

  def red_light_ahead_m(self) -> float | None:
    """m to the mapped light ahead's line once the approach has read it red (red_ahead) for RED_CONFIRM_S, from the last update; None
    otherwise, and at a flashing red (a stop sign: flashing_red_ahead_m)."""
    return self.map_ahead.ahead_distance if self.red_ahead and self.red_age >= RED_CONFIRM_S and not self.flashing_red.flashing else None

  def flashing_red_ahead_m(self) -> float | None:
    """m to the mapped light ahead's line while its approach window reads a flashing red (flashing_red.py), from the last update; None
    otherwise."""
    return self.map_ahead.ahead_distance if self.flashing_red.flashing and self.map_ahead.light_ahead() else None

  def fill(self, wfg) -> None:
    m = self.map_ahead
    wfg.mapValid = m.valid
    wfg.mapAheadKind = m.ahead_kind
    wfg.mapAheadDistance = float(m.ahead_distance)
    wfg.mapNearStopKind = m.near_stop_kind
    wfg.mappedLight = self.mapped_light
    wfg.lightState = self.light_state
    wfg.crossingAge = float(self.crossing_age)
    wfg.wouldAlarm = self.would_alarm
    wfg.yellowState = self.yellow_state
    wfg.yellowWouldBrake = self.yellow_would_brake
    wfg.yellowAccel = float(self.yellow_accel)
    wfg.guardHold = self.guard_hold
    wfg.signHold = self.sign_hold
    wfg.holdActive = self.hold
    wfg.redLatch = self.red_latch
    wfg.holdReleased = self.released
    wfg.active = True  # last: a fill that fails partway leaves it false
