"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic lights and stop signs from OpenStreetMap: which mapped node lies on the car's road ahead, from a signals file built off the car
(tools/analysis/osm_signals_build.py in the GV70 notes) and the fused GPS. Device frame: x forward, y right; bearings clockwise from north.
"""
import math
import os
from dataclasses import dataclass

import numpy as np

SIGNALS_PATH = "/data/media/0/osm/signals/signals.npz"
EARTH_RADIUS = 6378137.0
CELL = 0.01  # deg, must match the build script
LIGHT, STOP_SIGN, CROSSING_LIGHT = 0, 1, 2
LIGHTS = (LIGHT, CROSSING_LIGHT)  # the kinds with a light to wait at

MAX_POS_ACC = 5.0  # m, fused position accuracy for a valid lookup
MAX_POS_ACC_AHEAD = 2.0  # m, for the along-path test
MAX_BEARING_ACC = 2.0  # deg
APPROACH_TOL = 30.0  # deg between the node's approach bearing and the path heading at the node
NEAR_STOP_M = 40.0  # m from the model's stop point
AHEAD_MIN_M, AHEAD_MAX_M = 5.0, 250.0
LANE_WIDTH = 3.7  # m
DEFAULT_LANES = 2
MAX_HALF_WIDTH = 20.0  # m
# m past the mapped road's half width a stop sign node may lie left of the path: on a two-way road the car drives right of the mapped
# centreline the node is on, by a lane or more with a parking lane (141 9:36-9:58: an all-way stop node 6-7 m left of the path on an
# untagged 2-lane street, invisible from 95 m to the line). Not to the right: there it is a side road's or a frontage road's (bf 47:32,
# 61 mph: a junction node 5.5 m right of the path, found from 182 m with a symmetric margin)
SIGN_LEFT_MARGIN_M = 3.0
# m from the node back to where the car stops: medians of the replay of the recorded drives (2026-12-03: lights +7.7 m over 15 m, n = 20;
# crossing lights +5.2 m over 5 m, n = 5; stop signs 0.0 m over 5 m, n = 15)
STOP_LINE_OFFSET = {LIGHT: 23.0, STOP_SIGN: 5.0, CROSSING_LIGHT: 10.0}
OFFSETS = np.array([STOP_LINE_OFFSET[k] for k in (LIGHT, STOP_SIGN, CROSSING_LIGHT)])
LINE_MARGIN_M = 3.0  # m short of a mapped line: where a stop for it ends
# s MapAhead keeps the last valid lookup through invalid ones, its distance counted down by the distance driven (141 2:21: the fused flag
# flipped every 0.1 s for the whole approach, the lookup invalid every other 0.1 s, so the stop-sign cue's 0.5 s hold never completed)
HOLD_S = 1.0
GO_SIDE_DECEL = 3.0  # m/s^2: the hardest stop a yellow still gets; needing more, the car is on the go side of the dilemma zone and goes on


def stop_decel(v: float, d: float, reaction_s: float = 0.0, margin: float = LINE_MARGIN_M) -> float:
  """m/s^2 a stop d m ahead, margin short of it, needs from v, braking after reaction_s (v^2 / 2d; the distance left floors at 1 m)."""
  return v * v / (2.0 * max(d - margin - v * reaction_s, 1.0))


def cell_key(lat, lon):
  return np.floor(np.asarray(lat) / CELL).astype(np.int64) * 100000 + np.floor(np.asarray(lon) / CELL).astype(np.int64)


def angle_diff(a, b):
  """Absolute difference of two bearings in degrees, 0..180."""
  return np.abs((np.asarray(a) - b + 180.0) % 360.0 - 180.0)


@dataclass(frozen=True)
class Fix:
  lat: float
  lon: float
  bearing: float  # deg
  pos_acc: float  # m
  bearing_acc: float  # deg
  fused: bool


@dataclass(frozen=True)
class SignalAhead:
  kind: int
  distance: float  # m along the path to the stop line
  clear: bool = True  # a stop sign whose stopping approaches the map gives (osm_signals_build.stop_clear); True for lights
  parking_lot: bool = False  # a parking lot's stop sign (osm_signals_build.parking_lot_stop)


@dataclass(frozen=True)
class Lookup:
  valid: bool
  near_stop: int | None = None  # kind of the mapped node near the model's stop point
  ahead: SignalAhead | None = None  # nearest mapped node on the path (only with the tighter position gate)


INVALID = Lookup(False)


class MapSignals:
  def __init__(self, path: str = SIGNALS_PATH):
    self.loaded = False
    if not os.path.isfile(path):
      return
    with np.load(path) as d:
      self.lat = d['lat'] * 1e-7
      self.lon = d['lon'] * 1e-7
      self.kind = d['kind']
      self.clear = d['stop_clear'] if 'stop_clear' in d.files else np.ones(len(self.kind), bool)  # files built before 2026-12-04
      self.parking_lot = d['parking_lot'] if 'parking_lot' in d.files else np.zeros(len(self.kind), bool)  # files built before 2026-12-18
      bearing = d['app_bearing'].astype(np.float64) * 2.0
      self.app_bearing = np.where(d['app_bearing'] == 255, np.nan, bearing)
      lanes = d['app_lanes'].astype(np.float64)
      self.app_lanes = np.where(lanes == 0, DEFAULT_LANES, lanes)
      self.cells = d['cell']
      self.cell_start = d['cell_start']
      self.areas = d['areas']
    self.loaded = True

  def covered(self, lat: float, lon: float) -> bool:
    a = self.areas
    return bool(np.any((a[:, 0] <= lat) & (lat <= a[:, 2]) & (a[:, 1] <= lon) & (lon <= a[:, 3])))

  def _candidates(self, lat: float, lon: float) -> np.ndarray:
    c0 = int(cell_key(lat, lon))
    keys = np.array([c0 + dl * 100000 + dn for dl in (-1, 0, 1) for dn in (-1, 0, 1)])
    pos = np.searchsorted(self.cells, keys)
    idx = [np.arange(self.cell_start[p], self.cell_start[p + 1]) for p, k in zip(pos, keys, strict=True)
           if p < len(self.cells) and self.cells[p] == k]
    return np.concatenate(idx) if idx else np.zeros(0, np.int64)

  def lookup(self, fix: Fix, model_x, model_y, model_yaw, stop_dist: float | None) -> Lookup:
    """model_x / model_y / model_yaw: the model's planned path (device frame, m and rad); stop_dist: the model's stop distance when it
    plans a stop (red_light_alert.model_stop_distance), else None."""
    if not self.loaded or not fix.fused or not 0.0 < fix.pos_acc <= MAX_POS_ACC or not 0.0 <= fix.bearing_acc <= MAX_BEARING_ACC:
      return INVALID
    mx, my, myaw = np.asarray(model_x, np.float64), np.asarray(model_y, np.float64), np.asarray(model_yaw, np.float64)
    if len(mx) < 2 or not (len(mx) == len(my) == len(myaw)):
      return INVALID
    th = math.radians(fix.bearing)
    cos_lat = math.cos(math.radians(fix.lat))

    def to_world(x: float, y: float) -> tuple[float, float]:
      north = x * math.cos(th) - y * math.sin(th)
      east = x * math.sin(th) + y * math.cos(th)
      return fix.lat + math.degrees(north / EARTH_RADIUS), fix.lon + math.degrees(east / (EARTH_RADIUS * cos_lat))

    ahead_lat, ahead_lon = to_world(AHEAD_MAX_M, 0.0)
    if not self.covered(fix.lat, fix.lon) or not self.covered(ahead_lat, ahead_lon):
      return INVALID
    stop_xy = None
    if stop_dist is not None:
      stop_xy = (float(np.interp(stop_dist, mx, mx)), float(np.interp(stop_dist, mx, my)))
      if not self.covered(*to_world(*stop_xy)):
        return INVALID

    idx = self._candidates(fix.lat, fix.lon)
    if len(idx) == 0:
      return Lookup(True)
    north = np.radians(self.lat[idx] - fix.lat) * EARTH_RADIUS
    east = np.radians(self.lon[idx] - fix.lon) * EARTH_RADIUS * cos_lat
    x = north * math.cos(th) + east * math.sin(th)
    y = -north * math.sin(th) + east * math.cos(th)
    bearings = self.app_bearing[idx]

    # each node against the path: within the path's span by its x; past the path's end along the end heading (only while that still points
    # mostly forward), by the perpendicular distance to it
    x_end, y_end, yaw_end = mx[-1], my[-1], myaw[-1]
    c, s = math.cos(yaw_end), math.sin(yaw_end)
    on_path = x <= x_end
    dx, dy = x - x_end, y - y_end
    along = np.where(on_path, x, x_end + dx * c + dy * s)
    lateral = np.where(on_path, y - np.interp(x, mx, my), -dx * s + dy * c)
    reachable = on_path | (c > 0.5)
    path_yaw = np.where(on_path, np.interp(x, mx, myaw), yaw_end)
    heading = (fix.bearing + np.degrees(path_yaw)) % 360.0
    app_diff = angle_diff(bearings, heading[:, None])
    app_ok = np.nan_to_num(app_diff, nan=180.0) <= APPROACH_TOL
    facing = app_ok.any(axis=1)

    near_stop = None
    if stop_xy is not None:
      d_stop = np.hypot(x - stop_xy[0], y - stop_xy[1])
      ok = facing & (d_stop <= NEAR_STOP_M)
      if ok.any():
        near_stop = int(self.kind[idx][ok][np.argmin(d_stop[ok])])

    ahead = None
    if fix.pos_acc <= MAX_POS_ACC_AHEAD:
      lanes = np.where(app_ok, self.app_lanes[idx], 0.0).max(axis=1)
      to_line = along - OFFSETS[self.kind[idx]]
      half_width = lanes / 2.0 * LANE_WIDTH + 2.0 * fix.pos_acc + along * math.tan(math.radians(2.0 * max(fix.bearing_acc, 0.1)))
      left = np.where(self.kind[idx] == STOP_SIGN, SIGN_LEFT_MARGIN_M, 0.0)
      ok = (facing & reachable & (to_line >= AHEAD_MIN_M) & (along <= AHEAD_MAX_M) & (half_width <= MAX_HALF_WIDTH) &
            (-half_width - left <= lateral) & (lateral <= half_width))
      if ok.any():
        j = int(np.argmin(np.where(ok, along, np.inf)))
        ahead = SignalAhead(int(self.kind[idx][j]), float(to_line[j]), bool(self.clear[idx][j]), bool(self.parking_lot[idx][j]))
    return Lookup(True, near_stop, ahead)


class MapAhead:
  """The map lookup: MapSignals.lookup on the fused GPS fix and the model's path, its result kept until the next update (WaitForGreen
  updates it only while moving, so the result is kept while the car is slow or stopped); an invalid lookup within HOLD_S of a valid one
  gives the valid one, its distance less the distance driven since. The start-on-red guard (wait_for_green.py), the cruise gain and map
  hold (cruise_gain.py) and the stop cue's map half (stop_cue.py) read the light or stop sign ahead from it."""

  def __init__(self, signals: MapSignals):
    self.signals = signals
    self.valid = False
    self.ahead_kind, self.ahead_distance, self.near_stop_kind = -1, 0.0, -1
    self.ahead_clear = True
    self.ahead_parking_lot = False
    self.held: Lookup | None = None  # the last valid lookup
    self.held_t = self.last_t = 0.0  # s: its time, the last update's
    self.driven = 0.0  # m since it

  def update(self, sm, stop_dist: float | None) -> Lookup:
    gps = sm['gpsLocationSP']
    model = sm['modelV2']
    # a dead gps_fuser leaves its last fused fix in place (plannerd ignores the feed's health): no fix then, the lookup invalid
    fix = Fix(gps.latitude, gps.longitude, gps.bearingDeg, gps.horizontalAccuracy, gps.bearingAccuracyDeg,
              gps.fused and gps.hasFix and sm.alive['gpsLocationSP'])
    r = self.signals.lookup(fix, model.position.x, model.position.y, model.orientation.z, stop_dist)
    t = sm.logMonoTime['modelV2'] * 1e-9
    if r.valid:
      self.held, self.held_t, self.driven = r, t, 0.0
    elif self.held is not None and t - self.held_t <= HOLD_S:
      self.driven += sm['carState'].vEgo * (t - self.last_t)
      a = self.held.ahead
      ahead = (None if a is None or a.distance - self.driven < AHEAD_MIN_M else
               SignalAhead(a.kind, a.distance - self.driven, a.clear, a.parking_lot))
      r = Lookup(True, self.held.near_stop if stop_dist is not None else None, ahead)
    self.last_t = t
    self.valid = r.valid
    self.near_stop_kind = -1 if r.near_stop is None else r.near_stop
    self.ahead_kind, self.ahead_distance = (-1, 0.0) if r.ahead is None else (r.ahead.kind, r.ahead.distance)
    self.ahead_clear = r.ahead is None or r.ahead.clear
    self.ahead_parking_lot = r.ahead is not None and r.ahead.parking_lot
    return r

  def signal_ahead_m(self) -> float | None:
    """m to the mapped light or stop sign ahead on the path, from the last lookup while moving; None without one or a valid lookup."""
    if not self.valid or self.ahead_kind not in (LIGHT, STOP_SIGN, CROSSING_LIGHT):
      return None
    return self.ahead_distance

  def light_ahead(self) -> bool:
    """signal_ahead_m's signal is a light."""
    return self.valid and self.ahead_kind in LIGHTS

  def stop_sign_ahead_m(self) -> float | None:
    """m to the mapped stop sign ahead on the path (the stop-sign hold and stop, the cross-traffic rule); None without one, a valid lookup,
    or when the map doesn't say which approaches stop (osm_signals_build.stop_clear: the through road of a two-way stop)."""
    return self.ahead_distance if self.valid and self.ahead_kind == STOP_SIGN and self.ahead_clear else None

  def cue_sign_ahead_m(self) -> float | None:
    """stop_sign_ahead_m without a parking lot's stop sign: the late stop-sign cue's (stop_cue.py; 13d 8:41, a parking aisle's sign cued)."""
    return None if self.ahead_parking_lot else self.stop_sign_ahead_m()
