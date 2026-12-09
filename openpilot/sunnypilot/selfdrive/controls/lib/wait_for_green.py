"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Wait for green at a mapped light, and the cross-traffic alarm: SHADOW ONLY, logged in longitudinalPlanSP.waitForGreen, no effect on
driving. At a stop with no car ahead at a mapped traffic light (map_signals, taken on the approach and kept while stopped), the hold
would keep the car stopped while the road camera sees a red head with no green under it (traffic_lightd) or a car crossed ahead on the
radar in the last CROSSING_HOLD_S. The alarm would sound when the car moves off or creeps (below ALARM_MAX_SPEED, wheel near straight,
in drive) while a car is crossing toward or across its path ahead.

The start-on-red guard (DriverProfile wait_for_green.hold; computed and logged as guardHold either way): at the same stop, with openpilot
longitudinal active, a red from traffic_lightd latches until its green; while latched, or before any green within CROSSING_HOLD_S of a
crossing car, the planner keeps the plan a stop with no positive accel (LongitudinalPlannerSP.start_on_red_guard). Driver gas, RES+, a car
ahead or openpilot long off release it until the car next moves. No timeout: after prompt_s one prompt chime, the hold stays.
"""
import math
from collections import defaultdict, deque
from dataclasses import dataclass

import numpy as np

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from opendbc.car.structs import car
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import CROSSING_LIGHT, LIGHT, SIGNALS_PATH, STOP_SIGN, Fix, MapSignals
from openpilot.sunnypilot.selfdrive.driver_profile import WaitForGreenHold

TrafficLightState = custom.TrafficLightSP.State
GearShifter = structs.CarState.GearShifter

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

MOVING_SPEED = 1.0  # m/s: the map lookup runs above this (the GPS bearing at a crawl is noise)
STOPPED_SPEED = 0.3  # m/s
APPROACH_S = 5.0  # s: a light seen this long before the stop counts for the stop
AHEAD_LIGHT_M = 40.0  # m: a light on the path this close to its stop line counts as the stop's light
LEAD_AHEAD_M = 30.0  # m: a radar lead this close, steadily for LEAD_STEADY_S, is a car ahead (it is followed, no hold)
LEAD_STEADY_S = 2.0  # s: a car crossing through the lane is the lead for ~0.5 s (bf 28:41)
CROSSING_HOLD_S = 1.0
LIGHT_MSG_MAX_AGE = 1.0  # s
ALARM_MAX_SPEED = 4.5  # m/s (10 mph): above it, and in turns, what the radar sees sweeps sideways
ALARM_MIN_SPEED = 0.3  # m/s
ALARM_MAX_STEER_DEG = 20.0
ALARM_MIN_ACCEL = 0.1  # m/s^2: moving off or creeping forward, not braking toward a stop
ALARM_TIME_TO_PATH = 2.0  # s for a crossing car to reach the car's line
ALARM_PATH_Y = 3.0  # m: already in the car's line
NEVER = 1e3  # s
RESUME_BUTTONS = (car.CarState.ButtonEvent.Type.accelCruise, car.CarState.ButtonEvent.Type.resumeCruise)
# their bits in selfdriveStateSP.buttonsPressed / buttonsReleaseToggle, latched at 100 Hz: a press shorter than a 20 Hz planner frame counts
RESUME_MASK = sum(1 << int(b) for b in RESUME_BUTTONS)

# a yellow (or red) in the approach window at a mapped light ahead (traffic_lightd, approach.py): a stop at the mapped line, when it needs at
# most YELLOW_MAX_DECEL; closer than that the car is past the point it can stop and goes on (the dilemma zone). Shadow: logged only.
YELLOW_MIN_SPEED = 4.5  # m/s
YELLOW_STOP_MARGIN_M = 3.0  # m short of the mapped stop line
YELLOW_MAX_DECEL = 3.0  # m/s^2


@dataclass(frozen=True)
class Crossing:
  d_rel: float
  y_rel: float  # m, + left (radar frame)
  v_lat: float  # m/s, + to the left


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
      if np.ptp(ds) > CROSS_MAX_D_SPREAD or np.ptp(ys) < CROSS_MIN_DY:
        continue
      a, b = np.polyfit(ts - ts[0], ys, 1)
      if CROSS_VLAT[0] <= abs(a) <= CROSS_VLAT[1] and np.max(np.abs(ys - (a * (ts - ts[0]) + b))) < CROSS_MAX_RESIDUAL:
        out.append(Crossing(float(p.dRel), float(p.yRel), float(a)))
    for k in [k for k in self.hist if k not in seen]:
      del self.hist[k]
    return out


def toward_path(c: Crossing) -> bool:
  """In the car's line already, or reaching it within ALARM_TIME_TO_PATH."""
  if abs(c.y_rel) <= ALARM_PATH_Y:
    return True
  return c.y_rel * c.v_lat < 0 and abs(c.y_rel) / abs(c.v_lat) <= ALARM_TIME_TO_PATH



def load_signals(path: str = SIGNALS_PATH) -> MapSignals:
  """The signals file, or an unloaded lookup (always invalid) when it can't be read: it is copied to the car by hand."""
  try:
    return MapSignals(path)
  except Exception:
    cloudlog.exception("wait_for_green: signals file unreadable, map lookup off")
    return MapSignals("")


class WaitForGreen:
  def __init__(self, signals: MapSignals | None = None, config: WaitForGreenHold = WaitForGreenHold()):
    self.config = config
    self.signals = signals if signals is not None else load_signals()
    self.crossing = CrossingDetector()
    self.last_light_t = -NEVER
    self.last_crossing_t = -NEVER
    self.last_toward_t = -NEVER
    self.lead_since = None
    self._t = 0.0
    self.stopped = False
    self.mapped_light = False
    self.map_valid = False
    self.ahead_kind, self.ahead_distance, self.near_stop_kind = -1, 0.0, -1
    self.ahead_clear = True
    self.light_state = TrafficLightState.none
    self.would_hold = False
    self.would_alarm = False
    self.yellow_state = TrafficLightState.none
    self.yellow_would_brake = False
    self.yellow_accel = 0.0
    self.map_hold = False  # set by the planner (accel_boost.map_hold), logged here
    self.red_latch = False  # start-on-red guard: traffic_lightd read red at this stop, no green since
    self.green_seen = False
    self.released = False  # gas, RES+ or a car ahead at this stop (long off does not release it)
    self.guard_hold = False  # the guard's hold, logged with the guard off too
    self.hold = False  # it acts (config.hold)
    self.hold_since = 0.0
    self.hold_prompt = False  # this frame: the hold reached config.prompt_s (one chime per hold)
    self._prompted = False
    self._release_toggle: int | None = None

  def update(self, sm: messaging.SubMaster, stop_dist: float | None) -> None:
    CS = sm['carState']
    v = CS.vEgo
    t = sm.logMonoTime['modelV2'] * 1e-9

    if v > MOVING_SPEED:
      gps = sm['gpsLocationSP']
      model = sm['modelV2']
      # a dead gps_fuser leaves its last fused fix in place (plannerd ignores the feed's health): no fix then, the lookup invalid
      fix = Fix(gps.latitude, gps.longitude, gps.bearingDeg, gps.horizontalAccuracy, gps.bearingAccuracyDeg,
                gps.fused and gps.hasFix and sm.alive['gpsLocationSP'])
      r = self.signals.lookup(fix, model.position.x, model.position.y, model.orientation.z, stop_dist)
      self.map_valid = r.valid
      self.near_stop_kind = -1 if r.near_stop is None else r.near_stop
      self.ahead_kind, self.ahead_distance = (-1, 0.0) if r.ahead is None else (r.ahead.kind, r.ahead.distance)
      self.ahead_clear = r.ahead is None or r.ahead.clear
      light_ahead = r.ahead is not None and r.ahead.kind in (LIGHT, CROSSING_LIGHT) and r.ahead.distance <= AHEAD_LIGHT_M
      if r.valid and (r.near_stop in (LIGHT, CROSSING_LIGHT) or light_ahead):
        self.last_light_t = t
      self.stopped = self.mapped_light = False
      self.red_latch = self.green_seen = self.released = False
    elif v < STOPPED_SPEED and not self.stopped:
      self.stopped = True
      self.mapped_light = t - self.last_light_t <= APPROACH_S

    if sm.updated['radarTracks'] and v < ALARM_MAX_SPEED:
      crossings = self.crossing.update(sm.logMonoTime['radarTracks'] * 1e-9, sm['radarTracks'].points)
      if crossings:
        self.last_crossing_t = t
      if any(toward_path(c) for c in crossings):
        self.last_toward_t = t
    elif v >= ALARM_MAX_SPEED:
      self.crossing.reset()

    light_fresh = sm.alive['trafficLightSP'] and sm.valid['trafficLightSP'] and \
      t - sm.logMonoTime['trafficLightSP'] * 1e-9 <= LIGHT_MSG_MAX_AGE
    self.light_state = sm['trafficLightSP'].state if light_fresh else TrafficLightState.none
    lead = sm['radarState'].leadOne
    if lead.present and lead.dRel < LEAD_AHEAD_M:
      self.lead_since = t if self.lead_since is None else self.lead_since
    else:
      self.lead_since = None
    car_ahead = self.lead_since is not None and t - self.lead_since >= LEAD_STEADY_S
    self.would_hold = bool(self.stopped and v < STOPPED_SPEED and self.mapped_light and not car_ahead and
                           (self.light_state == TrafficLightState.red or self.crossing_age(t) <= CROSSING_HOLD_S))
    self.would_alarm = bool(ALARM_MIN_SPEED < v < ALARM_MAX_SPEED and CS.aEgo > ALARM_MIN_ACCEL and not CS.brakePressed and
                            CS.gearShifter == GearShifter.drive and abs(CS.steeringAngleDeg) < ALARM_MAX_STEER_DEG and
                            t - self.last_toward_t <= CROSS_WINDOW_S)
    ss_sp = sm['selfdriveStateSP']
    resume = bool(ss_sp.buttonsPressed & RESUME_MASK) or \
      (self._release_toggle is not None and bool((ss_sp.buttonsReleaseToggle ^ self._release_toggle) & RESUME_MASK))
    self._release_toggle = ss_sp.buttonsReleaseToggle
    self._update_guard(t, CS, sm['carControl'].longActive, car_ahead, resume)
    self._update_yellow(v, sm['trafficLightSP'].approachState if light_fresh else TrafficLightState.none)
    self._t = t

  def _update_guard(self, t: float, CS, long_active: bool, car_ahead: bool, resume: bool) -> None:
    if self.light_state == TrafficLightState.green:
      self.red_latch, self.green_seen = False, True
    # long off does not release: the hold needs long active anyway, and engaging with SET at the red arms it again
    if self.stopped and (CS.gasPressed or car_ahead or resume):
      self.released = True
    if self.light_state == TrafficLightState.red and self.stopped and self.mapped_light and not car_ahead and long_active and \
       not self.released:
      self.red_latch = True
    crossing = not self.green_seen and self.crossing_age(t) <= CROSSING_HOLD_S
    hold = bool(self.stopped and self.mapped_light and not car_ahead and long_active and not self.released and
                (self.red_latch or crossing))
    if hold and not self.guard_hold:
      self.hold_since, self._prompted = t, False
    self.guard_hold = hold
    self.hold = hold and self.config.hold
    self.hold_prompt = self.hold and not self._prompted and t - self.hold_since >= self.config.prompt_s
    self._prompted = self._prompted or self.hold_prompt

  def _update_yellow(self, v: float, state) -> None:
    light = self.map_valid and self.ahead_kind in (LIGHT, CROSSING_LIGHT)
    self.yellow_state = state if light else TrafficLightState.none
    self.yellow_would_brake, self.yellow_accel = False, 0.0
    if self.yellow_state in (TrafficLightState.amber, TrafficLightState.red) and v > YELLOW_MIN_SPEED:
      need = v * v / (2.0 * max(self.ahead_distance - YELLOW_STOP_MARGIN_M, 1.0))
      if need <= YELLOW_MAX_DECEL:
        self.yellow_would_brake, self.yellow_accel = True, -need

  def crossing_age(self, t: float | None = None) -> float:
    t = self._t if t is None else t
    return min(t - self.last_crossing_t, NEVER)

  def signal_ahead_m(self) -> float | None:
    """m to the mapped light or stop sign ahead on the path, from the last lookup while moving; None without one or a valid lookup."""
    if not self.map_valid or self.ahead_kind not in (LIGHT, STOP_SIGN, CROSSING_LIGHT):
      return None
    return self.ahead_distance

  def light_ahead(self) -> bool:
    """signal_ahead_m's signal is a light."""
    return self.map_valid and self.ahead_kind in (LIGHT, CROSSING_LIGHT)

  def stop_sign_ahead_m(self) -> float | None:
    """m to the mapped stop sign ahead on the path (the late stop-sign cue, stop_cue.py); None without one, a valid lookup, or when the map
    doesn't say which approaches stop (osm_signals_build.stop_clear: the through road of a two-way stop)."""
    return self.ahead_distance if self.map_valid and self.ahead_kind == STOP_SIGN and self.ahead_clear else None

  def fill(self, wfg) -> None:
    wfg.mapValid = self.map_valid
    wfg.mapAheadKind = self.ahead_kind
    wfg.mapAheadDistance = float(self.ahead_distance)
    wfg.mapNearStopKind = self.near_stop_kind
    wfg.mappedLight = self.mapped_light
    wfg.lightState = self.light_state
    wfg.crossingAge = float(self.crossing_age()) if math.isfinite(self.crossing_age()) else NEVER
    wfg.wouldHold = self.would_hold
    wfg.wouldAlarm = self.would_alarm
    wfg.yellowState = self.yellow_state
    wfg.yellowWouldBrake = self.yellow_would_brake
    wfg.yellowAccel = float(self.yellow_accel)
    wfg.mapHold = self.map_hold
    wfg.guardHold = self.guard_hold
    wfg.holdActive = self.hold
    wfg.redLatch = self.red_latch
    wfg.holdReleased = self.released
    wfg.active = True  # last: a fill that fails partway leaves it false
