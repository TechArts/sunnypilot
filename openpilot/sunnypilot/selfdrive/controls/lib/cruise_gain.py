import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import STOP_DISTANCE, get_T_FOLLOW
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import GO_SIDE_DECEL, LINE_MARGIN_M, stop_decel

# GV70 fork: cruise gain, used by the planner in place of upstream's accel boost (a standing bias plus a fraction of the model's accel
# whenever its 10 s plan runs ahead of the speed; selfdrive/controls/lib/accel_boost.py, kept as upstream has it). On a clear road the
# planner's e2e candidate is the driving model's own accel, which sits at +0.03 to +0.1
# m/s^2 below the set speed for 30-40 s (2026-12-04, route de on 3f, set 47: 29 -> 32 mph at 1:12-1:45, 36 -> 40 at 4:38-5:20), so the
# car crawls toward the set speed; upstream's boost pushed on regardless of a slower car or a light ahead (da 18:10). Hard gates (below 10
# mph, a curve, a mapped light or stop sign within MAP_GATE_M, a light only while its approach does not read green) leave the model's
# accel at once; otherwise the e2e candidate blends toward a steady gain to the set speed, min(GAIN_K * (v_cruise - v_ego), the speed's
# GAIN_MAX) scaled by personality, with a weight that rises over ~1 s and falls at most WEIGHT_FALL_RATE as a radar lead 1 or 2 comes
# within reach (lead_factor), or the model's accel or its 6 s speed plan start to slow. The cruise and lead candidates still bound it.
GAIN_K = 0.3  # 1/s: m/s^2 per m/s under the set speed
GAIN_MAX_BP = [5., 15., 25.]  # m/s
GAIN_MAX_V = [1.0, 0.8, 0.6]  # m/s^2 at full scale (aggressive)
GAIN_SCALE_RELAXED, GAIN_SCALE_STANDARD = 0.6, 0.8
SLOWDOWN_T = 6.0  # s of the model's plan checked for a slowdown
SLOWDOWN_FADE = [-1.5, -0.5]  # m/s the plan's lowest 6 s speed runs under its own start: the gain fades out over this (dips under 0.5 keep it)
MODEL_FADE = [-0.3, 0.0]  # m/s^2 the model asks: the gain fades out as the model starts to slow
LEAD_OPEN_S = [0.75, 1.25]  # s past the MPC follow gap (T_FOLLOW): a lead opens the gain over this time gap (2.0 -> 2.5 s aggressive)
LEAD_REACH_S = [6.0, 10.0]  # s a closing lead takes to reach the follow distance: the gain fades out over this
LEAD_PULLING_AWAY = [1.0, 0.3]  # m/s faster than the car: a lead counts as pulling away above the first, until under the second
WEIGHT_FALL_RATE = 2.0  # 1/s: the gain weight falls at most this fast, so a gate closing fades the accel instead of a one-frame drop
MODEL_SNAP = -0.5  # m/s^2: the model asking this or less drops the weight at once (it alone stops for what radar and the map miss)
MAP_GATE_M = 150.0  # a mapped light or stop sign this close ahead gates the gain off
MAP_KEEP_S = 1.0  # s a mapped distance is kept (less the distance driven) through lookups that drop out
GAIN_MIN_SPEED = 4.5  # m/s (10 mph): below it the model alone launches, creeps and stops
# map hold: approaching a mapped light or stop sign, once a stop at its line would take more than MAP_HOLD_DECEL, the cruise and model
# candidates get no positive accel (the car holds its speed; nothing brakes). A light that turns yellow then stays stoppable without the
# late hard stop of routes dd 2:31 and da 11:30 (2026-12-03, BRAKE! cues: openpilot +0.3 m/s^2 at 124 m, then -3 m/s^2). For a light the
# hold ends for good once the stop would take more than GO_SIDE_DECEL: a yellow there is driven through anyway (the go side of the
# dilemma zone), so the model's accel comes back for the last metres (MapHoldExperiment 2026-12-09, 636 logged approaches: the same stop
# decels and counterfactual-yellow exposure as the hold to the line, the cap on for 39 % less time). A stop sign keeps it to the line.
# A green read: while the approach reads the mapped light ahead green (WaitForGreen.green_ahead: a green first read GREEN_MIN_M or more
# short of the line, not in the next light's first NEW_LIGHT_GREEN_S), that light neither gates the gain nor holds (logged as
# waitForGreen.greenLift when the hold would be on); anything else (none, amber, red, a green first read closer, a stale message,
# wait_for_green off) puts both back from that frame. The go side is tracked through the green, so an amber read once a stop needs more
# than GO_SIDE_DECEL is driven through. Stop signs ignore the light.
MAP_HOLD_DECEL = 1.3  # m/s^2: from 127 m at 40 mph (dd 2:25, capping +0.33); 2.0 started at 84 m, after the speed-up; on de 95 s held in 23 min
MAP_NEW_LIGHT_M = 10.0  # m: the mapped distance growing by this much is the next light, which re-arms the hold
# even stop (shadow: logged as waitForGreen.evenStopAccel, the plan does not use it): approaching a mapped light, once the model has been
# braking (accel at most EVEN_ON_ACCEL) for EVEN_SUSTAIN_S, its 10 s speed down to EVEN_ON_V10 of the car's on a frame of that, and no radar
# lead explains it, the stop asked as one steady decel to the mapped line (stop_decel). The model's own stop ramps up late: 113 3:46.9 (47
# mph, green -> yellow at ~130 m) asked -0.65 m/s^2 at 115 m and the driver braked at 70 m to -3.2; 116 3:30.9 asked -3.4 in the last 10 m.
# The model's accel is the onset: its 10 s speed jumps frame to frame (116 3:36: 0.46, 0.87, 0.43, 0.86, 0.94 of the car's).
# A lead explains the slowdown when it is short of the line, or when the model's 10 s position reaches within EVEN_LEAD_SLACK_M of where
# following that lead (MPC gap) puts the car at 10 s: 118 7:29 slowed for a queue past a green light (follow point 81 m, model 79 m), while
# on 116 3:36 the traffic past the yellow left the follow point 40-110 m beyond the model's. A lead explaining it, or a stop needing more than
# GO_SIDE_DECEL when it would start (the go side), keeps it off for that light (radar leads drop out for frames). It ends when the model's
# accel turns positive, a lead explains it, below GAIN_MIN_SPEED (the model finishes the stop), LINE_MARGIN_M + 1 m short of the line, or
# when the lookup hands over to the next light (the mapped distance jumps by MAP_NEW_LIGHT_M).
EVEN_ON_ACCEL = -0.3  # m/s^2
EVEN_ON_V10 = 0.8
EVEN_SUSTAIN_S = 0.5
EVEN_LEAD_SLACK_M = 20.0


def map_hold(v_ego: float, map_m: float | None) -> bool:
  return map_m is not None and map_m > 0.0 and v_ego > GAIN_MIN_SPEED and stop_decel(v_ego, map_m) > MAP_HOLD_DECEL


def go_side(v_ego: float, map_m: float) -> bool:
  """Too close to stop for a yellow at GO_SIDE_DECEL: the car goes through."""
  return stop_decel(v_ego, map_m) > GO_SIDE_DECEL


def lead_explains(lead, map_m: float, model_x10: float, t_follow: float) -> bool:
  """The model's slowdown is for this radar lead, not the light: the lead is short of the line, or following it reaches about as far."""
  if not lead.present:
    return False
  follow_x10 = lead.dRel + 10.0 * lead.vLead - (t_follow * lead.vLead + STOP_DISTANCE)
  return lead.dRel < map_m or follow_x10 <= model_x10 + EVEN_LEAD_SLACK_M


class EvenStop:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.accel = 0.0  # m/s^2 the steady stop asks this frame, 0 when off
    self.since = 0.0  # s the model has been braking
    self.stops = False  # its 10 s speed fell to EVEN_ON_V10 in that time
    self.off_m: float | None = None  # m to the line of the light it stays off for (a lead explained it, or the go side), tracked to it
    self.line_m = 0.0  # m to the line it stops for, while on (the lookup hands over to the next light without a gap: a jump ends it)

  def reset(self):
    self.accel, self.since, self.stops = 0.0, 0.0, False

  def _off(self, map_m: float) -> float:
    self.off_m = map_m
    self.reset()
    return self.accel

  def update(self, v_ego: float, md, rs, map_m: float | None, map_light: bool, t_follow: float) -> float:
    n = len(ModelConstants.T_IDXS)
    if map_m is None or map_m <= 0.0 or not map_light or v_ego < GAIN_MIN_SPEED or len(md.velocity.x) != n or len(md.position.x) != n:
      if self.off_m is not None:  # dead reckoning to that line through slow frames and lookup outages
        self.off_m = self.off_m - v_ego * self.dt if self.off_m - v_ego * self.dt > 0.0 else None
      self.reset()
      return self.accel
    if self.off_m is not None and map_m <= self.off_m + MAP_NEW_LIGHT_M:
      return self._off(map_m)
    self.off_m = None
    a_model = md.action.desiredAcceleration
    braking = a_model <= EVEN_ON_ACCEL and map_m < MAP_GATE_M
    if (self.accel < 0.0 or braking) and any(lead_explains(ld, map_m, md.position.x[-1], t_follow) for ld in (rs.leadOne, rs.leadTwo)):
      return self._off(map_m)
    if self.accel < 0.0:
      if a_model > 0.0 or map_m > self.line_m + MAP_NEW_LIGHT_M or map_m <= LINE_MARGIN_M + 1.0:
        self.reset()
      else:
        self.accel, self.line_m = -stop_decel(v_ego, map_m), map_m
      return self.accel
    if not braking:
      self.reset()
      return self.accel
    self.since += self.dt
    self.stops = self.stops or md.velocity.x[-1] <= EVEN_ON_V10 * v_ego
    if self.stops and self.since >= EVEN_SUSTAIN_S - 1e-6:
      need = stop_decel(v_ego, map_m)
      if need > GO_SIDE_DECEL:
        return self._off(map_m)
      self.accel, self.line_m = -need, map_m
    return self.accel


def lead_factor(lead, v_ego: float, t_follow: float) -> float:
  """1 for no lead. Otherwise the gain opens with the time gap past the MPC's standstill distance from T_FOLLOW + LEAD_OPEN_S[0]
  to full at T_FOLLOW + LEAD_OPEN_S[1], and a closing lead also fades it as the time it takes to reach the MPC follow distance drops from
  LEAD_REACH_S[1] to LEAD_REACH_S[0]. The MPC candidate still bounds the gain behind any lead (longitudinal_planner.py min()). The
  4c gate (shut inside 4 s, fade to 6 s) held the car at a 3.1 s gap behind leads at its own speed: up to 175 m at 65 mph."""
  if not lead.present:
    return 1.0
  gap = float(np.interp((lead.dRel - STOP_DISTANCE) / max(v_ego, 1.0), [t_follow + LEAD_OPEN_S[0], t_follow + LEAD_OPEN_S[1]], [0.0, 1.0]))
  closing = v_ego - lead.vLead
  if closing <= 0.0:
    return gap
  reach = (lead.dRel - (t_follow * v_ego + STOP_DISTANCE)) / closing
  return min(gap, float(np.interp(reach, LEAD_REACH_S, [0.0, 1.0])))


def gain_gate(v_ego: float, model, curve_offset: float, map_signal_m: float | None) -> bool:
  """The hard gates: shut, the model's accel stands at once."""
  if v_ego < GAIN_MIN_SPEED or curve_offset != 0.0 or len(model.velocity.x) != len(ModelConstants.T_IDXS):
    return False
  return map_signal_m is None or map_signal_m >= MAP_GATE_M


def gain_fade(model) -> float:
  """1 while the model plans no slowdown, fading to 0 as its accel and its 6 s speed plan start to slow. The slowdown is measured from the
  plan's own start, which lags the car's speed by 0.7-1.3 m/s while speeding up (dd 6:22: 8.1 at 8.8 m/s)."""
  v_plan = np.interp(np.linspace(0.0, SLOWDOWN_T, 7), ModelConstants.T_IDXS, model.velocity.x)
  return float(np.interp(model.action.desiredAcceleration, MODEL_FADE, [0.0, 1.0]) *
               np.interp(v_plan.min() - v_plan[0], SLOWDOWN_FADE, [0.0, 1.0]))


def gain_scale(personality) -> float:
  if personality == log.LongitudinalPersonality.relaxed:
    return GAIN_SCALE_RELAXED
  if personality == log.LongitudinalPersonality.standard:
    return GAIN_SCALE_STANDARD
  return 1.0


def cruise_gain(v_ego: float, v_cruise: float, personality) -> float:
  return float(gain_scale(personality) * min(GAIN_K * max(v_cruise - v_ego, 0.0), np.interp(v_ego, GAIN_MAX_BP, GAIN_MAX_V)))


class CruiseGain:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.weight = FirstOrderFilter(0.0, 1.0, dt)  # 0 = the model's accel, 1 = the gain; drops at once when a gate shuts, rises over ~1 s
    self.map_m: float | None = None  # the last mapped distance, kept MAP_KEEP_S
    self.map_light = False  # that signal is a light (not a stop sign)
    self.go_m: float | None = None  # m to the line of the light the car is on the go side of (its hold over), tracked to the line
    self.map_age = 0.0
    self.hold = False  # map_hold this frame (the planner caps the cruise and model candidates)
    self.green_lift = False  # the hold would be on, but the approach reads the mapped light ahead green
    # off for a light the car was below GAIN_MIN_SPEED for (a queue there pulling away on its green: the hold would stall the launch
    # mid-intersection); on again once that light's line is passed (its distance tracked by dead reckoning through lookups that drop
    # out, however long) or a light MAP_NEW_LIGHT_M further on shows up
    self.armed = True
    self.dead_m = 0.0  # m to the line of the light the hold is off for
    self.pulling = [False, False]  # radar leadOne, leadTwo pulling away (LEAD_PULLING_AWAY hysteresis)
    self.even_stop = EvenStop(dt)  # shadow, logged only

  def reset(self):
    self.weight.x = 0.0
    self.map_m = None
    self.even_stop.reset()

  def _held_map(self, map_signal_m: float | None, v_ego: float) -> float | None:
    if map_signal_m is not None:
      self.map_m, self.map_age = map_signal_m, 0.0
    elif self.map_m is not None:
      self.map_age += self.dt
      self.map_m = None if self.map_age > MAP_KEEP_S else self.map_m - v_ego * self.dt
    return self.map_m

  def update(self, sm, output_a_target_e2e, curve_offset, v_cruise, map_signal_m=None, map_light=False, map_green=False):
    cs, md, rs = sm['carState'], sm['modelV2'], sm['radarState']
    t_follow = get_T_FOLLOW(sm['selfdriveState'].personality)
    map_m = self._held_map(map_signal_m, cs.vEgo)
    if map_signal_m is not None:
      self.map_light = map_light
    self._arm(map_signal_m, map_m, cs.vEgo)
    hold = self.armed and map_hold(cs.vEgo, map_m)
    if hold and self.map_light and ((self.go_m is not None and map_m <= self.go_m + MAP_NEW_LIGHT_M) or go_side(cs.vEgo, map_m)):
      self.go_m = map_m
    else:
      self.go_m = None
    green = map_green and self.map_light
    hold = hold and self.go_m is None
    self.hold, self.green_lift = hold and not green, hold and green
    self.even_stop.update(cs.vEgo, md, rs, map_m, self.map_light, t_follow)
    if not gain_gate(cs.vEgo, md, curve_offset, None if green else map_m):
      self.weight.x = 0.0
      return output_a_target_e2e
    fade = gain_fade(md) * min(self._lead(0, rs.leadOne, cs.vEgo, t_follow), self._lead(1, rs.leadTwo, cs.vEgo, t_follow))
    fall = 1.0 if md.action.desiredAcceleration <= MODEL_SNAP else WEIGHT_FALL_RATE * self.dt
    self.weight.x = max(min(self.weight.x, fade), self.weight.x - fall)
    self.weight.update(fade)
    gain = cruise_gain(cs.vEgo, v_cruise, sm['selfdriveState'].personality)
    if gain <= 0.0:  # at the set speed, or forceDecel: never lift what the model asks
      return output_a_target_e2e
    return float(output_a_target_e2e + self.weight.x * (gain - output_a_target_e2e))

  def _lead(self, i: int, lead, v_ego: float, t_follow: float) -> float:
    self.pulling[i] = bool(lead.present) and lead.vLead >= v_ego + LEAD_PULLING_AWAY[1 if self.pulling[i] else 0]
    return 1.0 if self.pulling[i] else lead_factor(lead, v_ego, t_follow)

  def _arm(self, map_signal_m: float | None, map_m: float | None, v_ego: float) -> None:
    if self.armed:
      if v_ego < GAIN_MIN_SPEED and map_m is not None:
        self.armed, self.dead_m = False, map_m
    elif map_signal_m is not None and map_signal_m > self.dead_m + MAP_NEW_LIGHT_M:
      self.armed = True
    else:
      self.dead_m = map_signal_m if map_signal_m is not None else self.dead_m - v_ego * self.dt
      self.armed = self.dead_m < 0.0
