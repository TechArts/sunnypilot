import math
import os
import tempfile

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import (CROSSING_LIGHT, EARTH_RADIUS, LIGHT, STOP_LINE_OFFSET, STOP_SIGN, Fix,
                                                                     MapAhead, MapSignals, cell_key)

LAT0, LON0 = 34.2300, -118.5400  # Northridge
AREA = (34.10, -118.70, 34.40, -118.40)
N = 33
X = np.linspace(0.0, 150.0, N)


def offset(north: float, east: float) -> tuple[float, float]:
  return (LAT0 + math.degrees(north / EARTH_RADIUS),
          LON0 + math.degrees(east / (EARTH_RADIUS * math.cos(math.radians(LAT0)))))


def write_signals(path: str, nodes: list[tuple[float, float, int, list[float], int]], areas=(AREA,), clear: list[bool] | None = None) -> None:
  """nodes: (north m, east m, kind, approach bearings, lanes) relative to LAT0, LON0; clear: stop_clear per node (None: a file from before
  2026-12-04, without it)."""
  lat, lon, kind, app_b, app_l = [], [], [], [], []
  for north, east, k, bearings, lanes in nodes:
    la, lo = offset(north, east)
    lat.append(round(la * 1e7))
    lon.append(round(lo * 1e7))
    kind.append(k)
    b = np.full(6, 255, np.uint8)
    b[:len(bearings)] = [round(x / 2) % 180 for x in bearings]
    app_b.append(b)
    app_l.append(np.full(6, lanes, np.uint8))
  lat_a, lon_a = np.asarray(lat, np.int32), np.asarray(lon, np.int32)
  cell = cell_key(lat_a * 1e-7, lon_a * 1e-7)
  order = np.argsort(cell, kind='stable')
  keys, starts = np.unique(cell[order], return_index=True)
  extra = {} if clear is None else {'stop_clear': np.asarray(clear, bool)[order]}
  np.savez(path, lat=lat_a[order], lon=lon_a[order], kind=np.asarray(kind, np.uint8)[order], app_bearing=np.asarray(app_b)[order],
           app_lanes=np.asarray(app_l)[order], cell=keys.astype(np.int64), cell_start=np.append(starts, len(order)).astype(np.int32),
           areas=np.asarray(areas, np.float64), built=np.float64(0), **extra)


def straight():
  return X, np.zeros(N), np.zeros(N)


def fix(bearing=0.0, pos_acc=1.0, bearing_acc=1.0, fused=True, north=0.0, east=0.0):
  la, lo = offset(north, east)
  return Fix(la, lo, bearing, pos_acc, bearing_acc, fused)


class TestMapSignals(OpenpilotTestCase):
  def setUp(self):
    self.dir = tempfile.TemporaryDirectory()
    self.path = os.path.join(self.dir.name, 'signals.npz')

  def tearDown(self):
    self.dir.cleanup()

  def signals(self, nodes, **kw) -> MapSignals:
    write_signals(self.path, nodes, **kw)
    return MapSignals(self.path)

  def test_light_ahead_on_the_road(self):
    s = self.signals([(100.0, 0.0, LIGHT, [0.0, 180.0], 4)])
    r = s.lookup(fix(), *straight(), None)
    assert r.valid and r.ahead is not None and r.ahead.kind == LIGHT
    assert abs(r.ahead.distance - (100.0 - STOP_LINE_OFFSET[LIGHT])) < 0.5

  def test_heading_east_uses_the_bearing(self):
    s = self.signals([(0.0, 120.0, STOP_SIGN, [90.0], 2), (120.0, 0.0, LIGHT, [0.0], 2)])
    r = s.lookup(fix(bearing=90.0), *straight(), None)
    assert r.ahead is not None and r.ahead.kind == STOP_SIGN

  def test_stop_clear_reaches_the_lookup(self):
    # an intersection stop node the map doesn't say the direction of; a file without the field reads as clear (as before)
    nodes = [(80.0, 0.0, STOP_SIGN, [0.0, 90.0, 180.0, 270.0], 2)]
    assert not self.signals(nodes, clear=[False]).lookup(fix(), *straight(), None).ahead.clear
    assert self.signals(nodes).lookup(fix(), *straight(), None).ahead.clear

  def test_cross_street_and_opposite_direction_nodes_are_not_ahead(self):
    # a stop sign for the cross street (approaches 90 / 270) and one for the other direction only (approach 180)
    s = self.signals([(80.0, 0.0, STOP_SIGN, [90.0, 270.0], 2), (60.0, 0.0, STOP_SIGN, [180.0], 2)])
    r = s.lookup(fix(), *straight(), None)
    assert r.valid and r.ahead is None

  def test_node_beside_the_road_is_not_on_the_path(self):
    s = self.signals([(80.0, 25.0, LIGHT, [0.0], 2)])  # a parallel street 25 m to the right
    assert s.lookup(fix(), *straight(), None).ahead is None
    s = self.signals([(80.0, 5.0, LIGHT, [0.0], 2)])  # the outer lane's side of the road
    assert s.lookup(fix(), *straight(), None).ahead is not None

  def test_path_heading_at_the_node_for_a_curved_approach(self):
    # the path bends right through 60 deg; a light after the bend whose road runs at 60 deg
    yaw = np.radians(np.linspace(0.0, 60.0, N))
    step = np.diff(X, prepend=0.0)
    xs, ys = np.cumsum(step * np.cos(yaw)), np.cumsum(step * np.sin(yaw))
    xn, yn = xs[-5], ys[-5]
    s = self.signals([(xn, yn, LIGHT, [round(math.degrees(yaw[-5]))], 2)])
    r = s.lookup(fix(), xs, ys, yaw, None)
    assert r.ahead is not None
    assert abs(r.ahead.distance - (xn - STOP_LINE_OFFSET[LIGHT])) < 1.0

  def test_nearest_node_on_the_path_wins(self):
    s = self.signals([(150.0, 0.0, LIGHT, [0.0], 2), (70.0, 0.0, CROSSING_LIGHT, [0.0], 2)])
    r = s.lookup(fix(), *straight(), None)
    assert r.ahead is not None and r.ahead.kind == CROSSING_LIGHT

  def test_behind_and_too_far_are_not_ahead(self):
    s = self.signals([(-30.0, 0.0, LIGHT, [0.0], 2), (300.0, 0.0, LIGHT, [0.0], 2)])
    assert s.lookup(fix(), *straight(), None).ahead is None

  def test_near_the_stop_point_with_a_looser_position(self):
    s = self.signals([(75.0, 0.0, LIGHT, [0.0], 2)])  # intersection centre 15 m past the stop
    r = s.lookup(fix(pos_acc=4.0), X * 60.0 / 150.0, np.zeros(N), np.zeros(N), 60.0)
    assert r.valid and r.near_stop == LIGHT
    assert r.ahead is None  # the along-path test needs the tighter position gate
    s = self.signals([(140.0, 0.0, LIGHT, [0.0], 2)])
    assert s.lookup(fix(), X * 60.0 / 150.0, np.zeros(N), np.zeros(N), 60.0).near_stop is None

  def test_invalid_fix(self):
    s = self.signals([(100.0, 0.0, LIGHT, [0.0], 2)])
    for f in (fix(fused=False), fix(pos_acc=0.0), fix(pos_acc=6.0), fix(bearing_acc=3.0)):
      r = s.lookup(f, *straight(), 60.0)
      assert not r.valid and r.ahead is None and r.near_stop is None

  def test_outside_the_mapped_areas_is_invalid_not_no_signal(self):
    edge = (34.10, -118.70, LAT0 + math.degrees(100.0 / EARTH_RADIUS), -118.40)  # ends 100 m north of the car
    s = self.signals([(50.0, 0.0, LIGHT, [0.0], 2)], areas=(edge,))
    assert not s.lookup(fix(), *straight(), None).valid
    assert s.lookup(fix(bearing=180.0), *straight(), None).valid  # heading away from the edge

  def test_valid_with_no_nodes_nearby(self):
    s = self.signals([(5000.0, 0.0, LIGHT, [0.0], 2)])
    r = s.lookup(fix(), *straight(), 60.0)
    assert r.valid and r.ahead is None and r.near_stop is None

  def test_bearing_wraps_at_north(self):
    b = math.radians(358.0)
    s = self.signals([(100.0 * math.cos(b), 100.0 * math.sin(b), LIGHT, [2.0], 2)])
    assert s.lookup(fix(bearing=358.0), *straight(), None).ahead is not None

  def test_nodes_in_the_diagonal_cell(self):
    # the car 9 m inside a cell's south-west corner, heading south-west: the light is in the cell to the south-west
    north_c = math.radians(34.2401 - LAT0) * EARTH_RADIUS
    east_c = math.radians(-118.5399 - LON0) * EARTH_RADIUS * math.cos(math.radians(LAT0))
    b = math.radians(225.0)
    s = self.signals([(north_c + 100.0 * math.cos(b), east_c + 100.0 * math.sin(b), LIGHT, [225.0], 2)])
    assert s.lookup(fix(bearing=225.0, north=north_c, east=east_c), *straight(), None).ahead is not None

  def test_past_the_path_end_along_its_end_heading(self):
    # a short path (a stop plan) whose end heads 20 deg right; the light 70 m further along that heading
    xs = np.linspace(0.0, 30.0, N)
    yaw = np.zeros(N)
    yaw[-1] = math.radians(20.0)
    e = math.radians(20.0)
    s = self.signals([(30.0 + 70.0 * math.cos(e), 70.0 * math.sin(e), LIGHT, [20.0], 2)])
    r = s.lookup(fix(), xs, np.zeros(N), yaw, None)
    assert r.ahead is not None and abs(r.ahead.distance - (100.0 - STOP_LINE_OFFSET[LIGHT])) < 1.0

  def test_light_past_its_stop_line_is_not_ahead(self):
    s = self.signals([(10.0, 0.0, LIGHT, [0.0], 2), (120.0, 0.0, LIGHT, [0.0], 2)])
    r = s.lookup(fix(), *straight(), None)
    assert r.ahead is not None and abs(r.ahead.distance - (120.0 - STOP_LINE_OFFSET[LIGHT])) < 0.5

  def test_missing_file(self):
    s = MapSignals(os.path.join(self.dir.name, 'none.npz'))
    assert not s.loaded and not s.lookup(fix(), *straight(), None).valid


class TestMapAhead(OpenpilotTestCase):
  def test_signal_ahead_m(self):
    m = MapAhead(MapSignals('/nonexistent/signals.npz'))
    for kind in (LIGHT, STOP_SIGN, CROSSING_LIGHT):
      m.valid, m.ahead_kind, m.ahead_distance = True, kind, 80.0
      assert m.signal_ahead_m() == 80.0
    m.ahead_kind = -1
    assert m.signal_ahead_m() is None
    m.valid, m.ahead_kind = False, LIGHT
    assert m.signal_ahead_m() is None
