"""GV70 closed loop at mapped lights and stop signs: the real LongitudinalPlanner (with its sunnypilot planner: map hold and cruise gain in
cruise_gain.py, the map stop-sign cue in stop_cue.py, the start-on-red guard and map lookup in wait_for_green.py) on a straight road, the car's position
integrated from the plan (ideal actuator: the car does what aTarget asks, unless the driver brakes). Synthetic inputs: stop lines at fixed
positions behind a MapSignals stand-in that answers each lookup from the integrated position (the real lookup's ahead window), a model plan
per frame (holding an accel, or stopping at a point), a radar lead, radarTracks for crossing cars, trafficLightSP at 5 Hz.
Every expected distance and time is derived from the fork's constants, not fitted to the runs.
"""
import math
import unittest
from collections import defaultdict
from dataclasses import dataclass
from types import SimpleNamespace

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib import cruise_gain as cg
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalPlanSource
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.harness import fill_model_leads, gv70_planner, planner_sm
from openpilot.sunnypilot.selfdrive.controls.lib import stop_cue as sc
from openpilot.sunnypilot.selfdrive.controls.lib import wait_for_green as wfg
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import (AHEAD_MAX_M, AHEAD_MIN_M, GO_SIDE_DECEL, INVALID, LIGHT, LINE_MARGIN_M,
                                                                      MAX_POS_ACC_AHEAD, NEAR_STOP_M, STOP_LINE_OFFSET, STOP_SIGN, Lookup,
                                                                      SignalAhead)
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

State = wfg.TrafficLightState
T = np.asarray(ModelConstants.T_IDXS)
DT = DT_MDL
T0 = 100.0  # s: the clock's start (a message logged at 0 is stale)
LIGHT_EVERY = 4  # model frames per trafficLightSP message (5 Hz)
STOPPED_MODEL_ACCEL = -0.3  # m/s^2 the model asks while it holds a stop
MPH = CV.MPH_TO_MS
RED = DEFAULT_PROFILE.red_light
CUE = DEFAULT_PROFILE.stop_cue


class LineMap:
  """MapSignals on a straight road: stop lines (kind, x m along the road); the lookup answers from the car's position (set each frame):
  the nearest line ahead inside the real lookup's window (AHEAD_MIN_M to the line, AHEAD_MAX_M to the node), and the node near the model's
  stop point (NEAR_STOP_M). A fix the real lookup rejects for `ahead` gets no ahead here either."""
  def __init__(self, *lines):
    self.lines = sorted(lines, key=lambda kx: kx[1])
    self.x = 0.0

  def lookup(self, fix, model_x, model_y, model_yaw, stop_dist):
    if not fix.fused:
      return INVALID
    near = None
    if stop_dist is not None:
      d = [(abs(x + STOP_LINE_OFFSET[k] - (self.x + stop_dist)), k) for k, x in self.lines]
      d = [dk for dk in d if dk[0] <= NEAR_STOP_M]
      near = min(d)[1] if d else None
    ahead = None
    if fix.pos_acc <= MAX_POS_ACC_AHEAD:
      for k, x in self.lines:
        to_line = x - self.x
        if to_line >= AHEAD_MIN_M and to_line + STOP_LINE_OFFSET[k] <= AHEAD_MAX_M:
          ahead = SignalAhead(k, to_line)
          break
    return Lookup(True, near, ahead)

  def to_next(self, x):
    """m to the next line not yet crossed (None past the last)."""
    return next((lx - x for _, lx in self.lines if lx - x > 0.0), None)


@dataclass
class Lead:
  x: float  # m, its rear
  v: float
  accel: object  # t (s since start) -> m/s^2


@dataclass
class Cross:
  """A car crossing the road at x, its sideways position (radar frame, + left) y0 + v_lat * (t - t0), seen by the radar within |y| <= 40 m."""
  track: int
  x: float
  t0: float
  y0: float
  v_lat: float

  def y(self, t):
    return self.y0 + self.v_lat * (t - self.t0)


def model_msg(v, accel=0.0, stop_m=None, lead=None):
  """modelV2 planning a constant accel (the speed held at >= 0), or a constant-decel stop stop_m ahead (a held stop once there)."""
  model = messaging.new_message('modelV2').modelV2
  if stop_m is not None and (v < 0.05 or stop_m < 0.05):
    vel, pos, a = np.zeros_like(T), np.zeros_like(T), STOPPED_MODEL_ACCEL
  elif stop_m is not None:
    b = v * v / (2.0 * stop_m)
    vel, pos, a = np.maximum(v - b * T, 0.0), np.where(T < v / b, v * T - b * T ** 2 / 2.0, stop_m), -b
  else:
    t_stop = -v / accel if accel < 0.0 else math.inf
    vel, pos, a = np.maximum(v + accel * T, 0.0), np.where(T < t_stop, v * T + accel * T ** 2 / 2.0, v * t_stop / 2.0), accel
  zeros = [0.0] * len(T)
  model.position.x, model.position.y, model.position.t = pos.tolist(), zeros, T.tolist()
  model.velocity.x, model.acceleration.x = vel.tolist(), [float(a)] * len(T)
  model.orientation.z, model.orientationRate.z = zeros, zeros
  model.action.desiredAcceleration = float(a)
  model.action.shouldStop = bool(stop_m is not None and v < 0.3 and stop_m < 1.0)
  if lead is None:
    fill_model_leads(model)
  else:
    fill_model_leads(model, 1.0, *lead)
  return model


def radar_lead(d_rel=0.0, v_lead=0.0, a_lead=0.0, present=False):
  ld = log.RadarState.LeadData.new_message()
  ld.present = present
  ld.dRel, ld.vLead, ld.vLeadK, ld.aLeadK, ld.vRel = float(d_rel), float(v_lead), float(v_lead), float(a_lead), 0.0
  ld.modelProb = 1.0 if present else 0.0
  ld.aLeadTau = 1.5
  ld.radar = present
  return ld


def simulate(duration, v0, v_set, plan, lines=(), lead=None, crosses=(), light=None, driver_brake=None, x0=0.0):
  """plan(t, x, v) -> (accel, stop_x | None): the model's plan this frame. light(t, x, v, stopped_s) -> (state, approachState) | None.
  driver_brake(t) -> m/s^2 the driver brakes at (openpilot off), None. Returns per-frame arrays and the planner."""
  planner = gv70_planner(init_v=v0)
  m = LineMap(*lines)
  planner.wait_for_green = wfg.WaitForGreen(signals=m) if lines else None
  planner.red_light_alert_helper._params = SimpleNamespace(get_bool=lambda k, block=False: k == "RedLightAlert")
  planner.red_light_alert_helper.enabled = True
  x, v, a = x0, v0, 0.0
  stopped_since = None
  mono = defaultdict(int)
  light_msg = messaging.new_message('trafficLightSP').trafficLightSP
  rows = defaultdict(list)
  for i in range(round(duration / DT)):
    t = i * DT
    now = T0 + t
    mono['modelV2'] = mono['radarTracks'] = int(now * 1e9)
    m.x = x

    brake = driver_brake(t) if driver_brake is not None else None
    cs = messaging.new_message('carState').carState
    cs.vEgo, cs.aEgo, cs.standstill = float(v), float(a), bool(v < 0.01)
    cs.vCruise = cs.vCruiseCluster = float(v_set * CV.MS_TO_KPH)
    cs.brakePressed = brake is not None
    cs.gearShifter = 'drive'
    cc = messaging.new_message('carControl').carControl
    cc.enabled = cc.longActive = brake is None
    controls = messaging.new_message('controlsState').controlsState
    controls.longControlState = LongCtrlState.off if brake is not None else LongCtrlState.pid
    sd = messaging.new_message('selfdriveState').selfdriveState
    sd.enabled = brake is None

    radar = messaging.new_message('radarState').radarState
    lead_now = None
    if lead is not None and lead.x - x < 150.0:
      lead_now = (lead.x - x, lead.v, lead.accel(t))
      radar.leadOne = radar_lead(*lead_now, present=True)
    else:
      radar.leadOne = radar_lead()
    radar.leadTwo = radar_lead()

    tracks = messaging.new_message('radarTracks').radarTracks
    seen = [c for c in crosses if abs(c.y(t)) <= 40.0]
    for p, c in zip(tracks.init('points', len(seen)), seen, strict=True):
      p.trackId, p.dRel, p.yRel = c.track, float(c.x - x), float(c.y(t))

    if light is not None and i % LIGHT_EVERY == 0:
      lit = light(t, x, v, 0.0 if stopped_since is None else t - stopped_since)
      if lit is not None:
        light_msg = messaging.new_message('trafficLightSP').trafficLightSP
        light_msg.state, light_msg.approachState = lit
        mono['trafficLightSP'] = int(now * 1e9)

    gps = messaging.new_message('gpsLocationSP').gpsLocationSP
    gps.horizontalAccuracy, gps.bearingAccuracyDeg, gps.fused, gps.hasFix = 1.0, 1.0, True, True

    accel, stop_x = plan(t, x, v)
    model = model_msg(v, accel, None if stop_x is None else max(stop_x - x, 0.0), lead_now)
    planner.update(planner_sm(mono, carState=cs, carControl=cc, controlsState=controls, selfdriveState=sd, radarState=radar, modelV2=model,
                              radarTracks=tracks, trafficLightSP=light_msg, gpsLocationSP=gps))

    w = planner.wait_for_green
    rows['t'].append(t)
    rows['x'].append(x)
    rows['v'].append(v)
    rows['to_line'].append(m.to_next(x))
    rows['model_a'].append(model.action.desiredAcceleration)
    rows['a_target'].append(float(planner.output_a_target))
    rows['lead_source'].append(planner.mpc.source in (LongitudinalPlanSource.lead0, LongitudinalPlanSource.lead1))
    rows['hold'].append(planner.cruise_gain.hold)
    rows['guard_hold'].append(bool(w and w.guard_hold))
    rows['mapped_light'].append(bool(w and w.mapped_light))
    rows['alarm'].append(bool(w and w.would_alarm))
    rows['yellow'].append(bool(w and w.yellow_would_brake))
    rows['yellow_accel'].append(float(w.yellow_accel) if w else 0.0)
    rows['ahead_m'].append(float(w.map_ahead.ahead_distance) if w else 0.0)
    rows['stop_cue'].append(planner.stop_cue_helper.stop_sign_alert)

    a_new = planner.output_a_target if brake is None else brake
    v_new = max(v + a_new * DT, 0.0)
    x += (v + v_new) / 2.0 * DT
    a, v = (v_new - v) / DT, v_new
    stopped_since = (t if stopped_since is None else stopped_since) if v < 0.01 else None
    if lead is not None:
      lv = max(lead.v + lead.accel(t) * DT, 0.0)
      lead.x += (lead.v + lv) / 2.0 * DT
      lead.v = lv
  out = {k: np.asarray(vs) for k, vs in rows.items()}
  out['to_line'] = np.array([np.nan if d is None else d for d in rows['to_line']])  # nan past the last line
  return out


def hold_distance(v):
  """m to the line from which map_hold caps the accel at v (cruise_gain: a stop at the line, LINE_MARGIN_M short, needs MAP_HOLD_DECEL)."""
  return v * v / (2.0 * cg.MAP_HOLD_DECEL) + LINE_MARGIN_M


def go_distance(v):
  """m to the line from which a light's hold is over at v (cruise_gain.go_side: a stop would need more than GO_SIDE_DECEL)."""
  return v * v / (2.0 * GO_SIDE_DECEL) + LINE_MARGIN_M


def first(mask):
  idx = np.flatnonzero(mask)
  return int(idx[0]) if len(idx) else None


def cruise(accel):
  return lambda t, x, v: (accel, None)


def stop_then_go(stop_x, t_go, go_accel, v_max=math.inf):
  """Stop at stop_x; from t_go accelerate at go_accel up to v_max."""
  return lambda t, x, v: (min(go_accel, 2.0 * (v_max - v)), None) if t >= t_go else (0.0, stop_x)


class TestMapHoldAtGreen(unittest.TestCase):
  """(1) 40 mph toward a mapped light that stays green, set 45 mph, the model asking +0.1: the cruise gain shuts once the light is within
  MAP_GATE_M, the hold caps the accel at 0 from hold_distance(v) (about 126 m) to go_distance(v) (about 57 m), nothing brakes, the model's
  accel comes back on the go side (a yellow there is driven through), and the gain MAP_KEEP_S after the lookup drops the line. Fails with
  MAP_HOLD_DECEL 2.0 (the hold from 84 m, after the speed-up), or with the hold to the line."""
  LINE, MODEL_A = 160.0, 0.1

  def test_hold_from_the_comfortable_stop_distance_then_gain(self):
    r = simulate(15.0, 40 * MPH, 45 * MPH, cruise(self.MODEL_A), lines=[(LIGHT, self.LINE)])
    d, a = r['to_line'], r['a_target']
    approach = d > 0.0
    self.assertGreater(a[approach & (d > cg.MAP_GATE_M + 3.0)].max(), self.MODEL_A + 0.05)  # gain on before the gate
    gated = approach & (d < cg.MAP_GATE_M)
    self.assertLessEqual(a[gated].max(), self.MODEL_A + 1e-6)  # the gate: the model's accel, no gain

    on = first(r['hold'])
    self.assertIsNotNone(on)
    self.assertLessEqual(d[on], hold_distance(r['v'][on]))
    self.assertGreater(d[on], hold_distance(r['v'][on]) - r['v'][on] * DT - 1e-6)
    self.assertTrue(120.0 <= d[on] <= 130.0, d[on])
    go = first(approach & (np.arange(len(d)) > on) & ~r['hold'])
    self.assertIsNotNone(go)
    self.assertLessEqual(d[go], go_distance(r['v'][go]))
    self.assertGreater(d[go], go_distance(r['v'][go]) - r['v'][go] * DT - 1e-6)
    held = approach & (np.arange(len(d)) >= on) & (np.arange(len(d)) < go)
    self.assertTrue(r['hold'][held].all())
    self.assertTrue(np.all(a[held] == 0.0))  # no more speed ...
    self.assertGreaterEqual(a.min(), min(self.MODEL_A, 0.0))  # ... and never a brake
    go_side = approach & (np.arange(len(d)) >= go)
    self.assertFalse(r['hold'][go_side].any())
    np.testing.assert_allclose(a[go_side], self.MODEL_A, atol=1e-6)  # the model's accel again, still no gain

    past = first(~approach)  # the first frame past the line
    self.assertFalse(r['hold'][past + 1:].any())
    lookup_drop = first(approach & (d < AHEAD_MIN_M))  # the lookup stops giving the line here; cruise_gain keeps it MAP_KEEP_S
    gain = first((np.arange(len(d)) > past) & (a > self.MODEL_A + 0.01))
    self.assertAlmostEqual(r['t'][gain] - r['t'][lookup_drop], cg.MAP_KEEP_S, delta=2 * DT + 1e-6)
    self.assertGreater(a[gain + round(2.0 / DT)], self.MODEL_A + 0.15)  # gain building


class TestMapHoldLeadBraking(unittest.TestCase):
  """(2) The same light, a car 25 m ahead at 40 mph braking at -2 m/s^2 to 20 mph: the hold is on and the lead's (MPC) plan is the car's,
  frame for frame the same as with no map. Fails if the hold overrides the plan (output 0 while held)."""
  def run_lead(self, lines):
    v0, v_end, t_brake = 40 * MPH, 20 * MPH, 1.0
    t_end = t_brake + (v0 - v_end) / 2.0
    lead = Lead(25.0, v0, lambda t: -2.0 if t_brake <= t < t_end else 0.0)
    return simulate(t_end + 1.0, v0, 45 * MPH, cruise(0.1), lines=lines, lead=lead), t_end

  def test_lead_plan_untouched(self):
    held, t_end = self.run_lead([(LIGHT, 110.0)])
    free, _ = self.run_lead([])
    self.assertTrue(held['hold'][:round(t_end / DT)].mean() > 0.9)
    self.assertTrue(free['lead_source'].all() and (free['a_target'] < 0.0).all())
    self.assertLess(free['a_target'].min(), -1.5)
    np.testing.assert_allclose(held['a_target'], free['a_target'], atol=1e-9)


class TestWaitForGreenAtRed(unittest.TestCase):
  """(3) Stopped first at a mapped red (25 mph, a stop 1 m short of the line; traffic_lightd: collecting 2 s, then red, green at T_GREEN):
  the start-on-red guard holds from the first red message, lets go within 0.5 s of the green, never while moving. Behind a car stopped at
  the line: no hold (the light still mapped). Fails without `not car_ahead`."""
  LINE, T_GREEN = 45.0, 14.0

  def light(self, t, x, v, stopped_s):
    if t >= self.T_GREEN:
      return State.green, State.none
    if stopped_s <= 0.0:
      return State.none, State.none
    return (State.collecting if stopped_s < 2.0 else State.red), State.none

  def run_red(self, lead=None, stop_x=None):
    plan = stop_then_go(self.LINE - 1.0 if stop_x is None else stop_x, self.T_GREEN + 0.3 if lead is None else self.T_GREEN + 1.0, 1.2)
    return simulate(self.T_GREEN + 4.0, 25 * MPH, 35 * MPH, plan, lines=[(LIGHT, self.LINE)], lead=lead, light=self.light)

  def test_holds_on_red_releases_on_green(self):
    r = self.run_red()
    t = r['t']
    stop = first(r['v'] < 0.01)
    self.assertIsNotNone(stop)
    self.assertLess(t[stop], self.T_GREEN - 3.0)
    self.assertTrue(r['mapped_light'][stop])
    red = first(t >= t[stop] + 2.0)  # the first red message: 2 s collecting
    red = red + (-red) % LIGHT_EVERY
    self.assertFalse(r['guard_hold'][:red].any())
    on = first(r['guard_hold'])
    self.assertEqual(on, red)
    green = first(t >= self.T_GREEN)
    self.assertTrue(r['guard_hold'][on:green].all())
    off = first((t >= self.T_GREEN) & ~r['guard_hold'])
    self.assertLessEqual(t[off] - self.T_GREEN, 0.5)
    self.assertFalse(r['guard_hold'][off:].any())
    self.assertGreater(r['v'][-1], 2.0)  # it went

  def test_no_hold_behind_a_car(self):
    lead = Lead(self.LINE - 1.0, 0.0, lambda t: 1.5 if t >= self.T_GREEN else 0.0)
    r = self.run_red(lead=lead, stop_x=self.LINE - 8.0)
    stop = first(r['v'] < 0.01)
    self.assertIsNotNone(stop)
    self.assertTrue(r['mapped_light'][stop])
    self.assertFalse(r['guard_hold'].any())


class TestCrossAlarmAtStopSign(unittest.TestCase):
  """(4) Stopped at a mapped stop sign: a car crossing at 12 m/s 12 m past the line while the car is stopped raises no alarm; one crossing
  as the car moves off (0.8 m/s^2) raises it the frame it comes within CROSS_Y (ALARM_TIME_TO_PATH away), keeps it while it reaches and
  crosses the path, and drops it CROSS_WINDOW_S after it is ALARM_PATH_Y past. Fails with toward_path always true (the alarm held past it)."""
  LINE, T_GO, T_CROSS1, V_LAT = 25.0, 12.0, 7.0, 12.0

  def test_alarm_while_a_crossing_car_reaches_the_path(self):
    y0 = -40.0
    t_in = self.T_GO + 1.5 + DT / 2  # the moving-off car's crosser reaches y = -CROSS_Y here (mid-frame: no float tie at the edge)
    crosses = [Cross(1, self.LINE + 12.0, self.T_CROSS1, y0, self.V_LAT),  # passes while stopped
               Cross(2, self.LINE + 12.0, t_in - (y0 + wfg.CROSS_Y) / -self.V_LAT, y0, self.V_LAT)]
    r = simulate(self.T_GO + 6.0, 20 * MPH, 25 * MPH, stop_then_go(self.LINE - 1.0, self.T_GO, 0.8), lines=[(STOP_SIGN, self.LINE)],
                 crosses=crosses)
    t, v, alarm = r['t'], r['v'], r['alarm']
    stop = first(v < 0.01)
    self.assertLess(t[stop], self.T_CROSS1)
    self.assertFalse(alarm[t < self.T_GO].any())  # stopped: crosser 1 is no alarm

    c2 = crosses[1]
    y = c2.y(t)
    on, reach, passed = first(y >= -wfg.CROSS_Y), first(y >= 0.0), first(y > wfg.ALARM_PATH_Y)
    self.assertTrue((wfg.ALARM_MIN_SPEED < v[on]) and (v[passed] < wfg.ALARM_MAX_SPEED))  # the alarm's speed band holds throughout
    self.assertEqual(first(alarm), on)
    self.assertTrue(alarm[on:passed].all())
    self.assertTrue(alarm[reach])
    off = first((np.arange(len(t)) > passed) & ~alarm)
    self.assertAlmostEqual(t[off] - t[passed], wfg.CROSS_WINDOW_S, delta=DT + 1e-6)
    self.assertFalse(alarm[off:].any())


class TestStopSignCue(unittest.TestCase):
  """(5) 30 mph at a mapped stop sign, the model not slowing: the cue fires once, hold_s after a stop at the line (after the red-light
  reaction time) needs late_decel_mps2 (about 59 m), inside 10-80 m; never with the driver on the brake; two signs 100 m apart cue each.
  Fails without the brake check (the driver run cues), and without the next-sign re-arm (one cue for the pair)."""
  V = 30 * MPH

  def cue_distance(self):
    """m to the line where map_sign_too_fast first holds at V (need > late_decel), less hold_s of driving."""
    d_need = LINE_MARGIN_M + self.V * RED.reaction_s + self.V ** 2 / (2.0 * RED.late_decel_mps2)
    return d_need - self.V * (round(CUE.stop_sign_hold_s / DT) - 1) * DT

  def fires(self, r):
    return np.flatnonzero(r['stop_cue'])

  def assert_cue_at(self, r, i):
    d = r['ahead_m'][i]
    self.assertTrue(sc.MAP_SIGN_MIN_M <= d <= RED.stop_dist_max_m, d)
    self.assertAlmostEqual(d, self.cue_distance(), delta=self.V * DT + 1e-6)

  def test_one_cue_at_the_derived_distance(self):
    r = simulate(12.0, self.V, self.V, cruise(0.0), lines=[(STOP_SIGN, 120.0)])
    fires = self.fires(r)
    self.assertEqual(len(fires), 1)
    self.assert_cue_at(r, fires[0])
    self.assertGreater(r['v'][-1], self.V - 0.1)  # the model never slowed (hold: no more speed, no brake)

  def test_no_cue_with_the_driver_braking(self):
    r = simulate(12.0, self.V, self.V, cruise(0.0), lines=[(STOP_SIGN, 120.0)], driver_brake=lambda t: -0.3)
    self.assertEqual(len(self.fires(r)), 0)

  def test_back_to_back_signs_each_cue(self):
    r = simulate(19.0, self.V, self.V, cruise(0.0), lines=[(STOP_SIGN, 120.0), (STOP_SIGN, 220.0)])
    fires = self.fires(r)
    self.assertEqual(len(fires), 2)
    for i, line in zip(fires, (120.0, 220.0), strict=True):
      self.assertAlmostEqual(r['x'][i] + r['ahead_m'][i], line, delta=1e-6)
      self.assert_cue_at(r, i)


class TestQueueLaunch(unittest.TestCase):
  """(6) Stopped in a queue 40 m behind a mapped light; on green the car ahead and then the model pull away at 1.5 m/s^2 up to 40 mph:
  no hold (the light the car was slow for is disarmed) through the line, though a stop there would need well over MAP_HOLD_DECEL; a mapped
  light 200 m further re-arms it at hold_distance(v). Fails with the hold not gated by `armed`."""
  LINE, T_GREEN = 70.0, 11.0

  def test_no_hold_launching_then_rearmed(self):
    lead = Lead(self.LINE - 33.0, 0.0, lambda t: 1.5 if t >= self.T_GREEN and lead.v < 40 * MPH else 0.0)
    r = simulate(30.0, 10.0, 40 * MPH, stop_then_go(self.LINE - 40.0, self.T_GREEN + 1.0, 1.5, 40 * MPH),
                 lines=[(LIGHT, self.LINE), (LIGHT, self.LINE + 200.0)], lead=lead)
    t, x, v, a, d = r['t'], r['x'], r['v'], r['a_target'], r['to_line']
    stop = first(v < 0.01)
    self.assertAlmostEqual(self.LINE - x[stop], 40.0, delta=3.0)
    launch = (t >= self.T_GREEN + 1.0) & (x < self.LINE)
    self.assertFalse(r['hold'][launch].any())
    fast = launch & (v > cg.GAIN_MIN_SPEED)
    self.assertTrue(np.any(fast & np.array([cg.map_hold(vi, di) for vi, di in zip(v, d, strict=True)])))  # an armed hold would cap here
    self.assertGreater(a[fast].min(), 0.3)  # nothing capped the launch

    second = x > self.LINE + 5.0
    on = first(second & r['hold'])
    self.assertIsNotNone(on)
    self.assertLessEqual(d[on], hold_distance(v[on]))
    self.assertGreater(d[on], hold_distance(v[on]) - v[on] * DT - 1e-6)


class TestYellowWindow(unittest.TestCase):
  """(7) 40 mph at a mapped light, amber in the approach window from AMBER_M out: at 80 m the stop needs about 2.1 m/s^2 (under
  GO_SIDE_DECEL), so yellowWouldBrake, until the need passes GO_SIDE_DECEL (the dilemma zone, about 56 m); from 40 m it needs about 4.3:
  never. Shadow only: aTarget is the same with and without the amber. Fails with GO_SIDE_DECEL 5.0 (the 40 m amber brakes)."""
  LINE, V = 150.0, 40 * MPH

  def run_amber(self, amber_m):
    light = None if amber_m is None else (lambda t, x, v, s: (State.none, State.amber if self.LINE - x <= amber_m else State.none))
    return simulate(9.0, self.V, self.V, cruise(0.0), lines=[(LIGHT, self.LINE)], light=light)

  def test_yellow_window(self):
    r80, r40, none = self.run_amber(80.0), self.run_amber(40.0), self.run_amber(None)
    d, v = r80['to_line'], r80['v']
    on = first(r80['yellow'])
    self.assertIsNotNone(on)
    self.assertTrue(80.0 - self.V * LIGHT_EVERY * DT <= d[on] <= 80.0, d[on])
    need = v[on] ** 2 / (2.0 * (d[on] - LINE_MARGIN_M))
    self.assertAlmostEqual(r80['yellow_accel'][on], -need, places=6)
    self.assertAlmostEqual(need, 2.1, delta=0.1)
    d_dz = self.V ** 2 / (2.0 * GO_SIDE_DECEL) + LINE_MARGIN_M
    off = first((np.arange(len(d)) > on) & ~r80['yellow'])
    self.assertTrue(r80['yellow'][on:off].all())
    self.assertAlmostEqual(d[off], d_dz, delta=self.V * DT + 1e-6)
    self.assertFalse(r80['yellow'][off:].any())

    self.assertTrue(np.any(r40['to_line'][r40['ahead_m'] > 0] <= 40.0))
    self.assertFalse(r40['yellow'].any())
    np.testing.assert_array_equal(r80['a_target'], none['a_target'])
    np.testing.assert_array_equal(r40['a_target'], none['a_target'])


if __name__ == "__main__":
  unittest.main()
