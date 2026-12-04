import numpy as np
from openpilot.cereal import log
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants

# GV70 fork: cruise gain, in place of upstream's accel boost (a standing bias plus a fraction of the model's accel whenever its 10 s plan
# runs ahead of the speed). On a clear road the planner's e2e candidate is the driving model's own accel, which sits at +0.03 to +0.1
# m/s^2 below the set speed for 30-40 s (2026-12-04, route de on 3f, set 47: 29 -> 32 mph at 1:12-1:45, 36 -> 40 at 4:38-5:20), so the
# car crawls toward the set speed; upstream's boost pushed on regardless of a slower car or a light ahead (da 18:10). Hard gates (below 10
# mph, a curve, a radar lead 1 or 2 near and not pulling away, a mapped light or stop sign within MAP_GATE_M) leave the model's accel at
# once; otherwise the e2e candidate blends toward a steady gain to the set speed, min(GAIN_K * (v_cruise - v_ego), the speed's GAIN_MAX)
# scaled by personality, with a weight that rises over ~1 s and fades out smoothly as the model's accel or its 6 s speed plan start to slow.
# The cruise and lead candidates still bound it.
GAIN_K = 0.3  # 1/s: m/s^2 per m/s under the set speed
GAIN_MAX_BP = [5., 15., 25.]  # m/s
GAIN_MAX_V = [1.0, 0.8, 0.6]  # m/s^2 at full scale (aggressive)
GAIN_SCALE_RELAXED, GAIN_SCALE_STANDARD = 0.6, 0.8
SLOWDOWN_T = 6.0  # s of the model's plan checked for a slowdown
SLOWDOWN_FADE = [-1.5, -0.5]  # m/s the plan's lowest 6 s speed runs under its own start: the gain fades out over this (dips under 0.5 keep it)
MODEL_FADE = [-0.3, 0.0]  # m/s^2 the model asks: the gain fades out as the model starts to slow
LEAD_GATE_S = 6.0  # s: a radar lead within this time gap that is not pulling away gates the gain off
LEAD_GATE_MIN_M = 30.0
LEAD_FADE_SHARE = 2. / 3.  # a lead at our speed fades the gain out between this share of the gate distance and the gate distance
LEAD_PULLING_AWAY = 1.0  # m/s faster than the car
LEAD_CLOSING = 0.5  # m/s slower than the car: inside the gate distance the gain shuts at once
MAP_GATE_M = 150.0  # a mapped light or stop sign this close ahead gates the gain off
MAP_KEEP_S = 1.0  # s a mapped distance is kept (less the distance driven) through lookups that drop out
GAIN_MIN_SPEED = 4.5  # m/s (10 mph): below it the model alone launches, creeps and stops
# map hold: approaching a mapped light or stop sign, once a stop at its line would take more than MAP_HOLD_DECEL, the cruise and model
# candidates get no positive accel (the car holds its speed; nothing brakes). A light that turns yellow then stays stoppable without the
# late hard stop of routes dd 2:31 and da 11:30 (2026-12-03, BRAKE! cues: openpilot +0.3 m/s^2 at 124 m, then -3 m/s^2).
MAP_HOLD_DECEL = 1.3  # m/s^2: from 127 m at 40 mph (dd 2:25, capping +0.33); 2.0 started at 84 m, after the speed-up; on de 95 s held in 23 min
MAP_HOLD_MARGIN_M = 3.0  # m short of the mapped line
MAP_NEW_LIGHT_M = 10.0  # m: the mapped distance growing by this much is the next light, which re-arms the hold


def map_hold(v_ego: float, map_m: float | None) -> bool:
  return map_m is not None and map_m > 0.0 and v_ego > GAIN_MIN_SPEED and \
    v_ego ** 2 / (2.0 * max(map_m - MAP_HOLD_MARGIN_M, 1.0)) > MAP_HOLD_DECEL


def lead_factor(lead, v_ego: float) -> float:
  """1 for no lead, a far one or one pulling away; 0 for a closing lead inside the gate distance; a lead at about our speed fades it with
  the gap (de 5:21.75: one at 78 m and 13.8 m/s crossing the 6 s gap at 13.3 m/s dropped the old hard gate by 0.63 m/s^2 in a frame)."""
  d_gate = max(LEAD_GATE_S * v_ego, LEAD_GATE_MIN_M)
  if not lead.present or lead.dRel >= d_gate or lead.vLead >= v_ego + LEAD_PULLING_AWAY:
    return 1.0
  if lead.vLead < v_ego - LEAD_CLOSING:
    return 0.0
  return float(np.interp(lead.dRel, [LEAD_FADE_SHARE * d_gate, d_gate], [0.0, 1.0]))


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


class AccelBoost:
  def __init__(self, dt=DT_MDL):
    self.dt = dt
    self.weight = FirstOrderFilter(0.0, 1.0, dt)  # 0 = the model's accel, 1 = the gain; drops at once when a gate shuts, rises over ~1 s
    self.map_m: float | None = None  # the last mapped distance, kept MAP_KEEP_S
    self.map_age = 0.0
    self.hold = False  # map_hold this frame (the planner caps the cruise and model candidates)
    # off for a light the car was below GAIN_MIN_SPEED for (a queue there pulling away on its green: the hold would stall the launch
    # mid-intersection); on again once that light's line is passed (its distance tracked by dead reckoning through lookups that drop
    # out, however long) or a light MAP_NEW_LIGHT_M further on shows up
    self.armed = True
    self.dead_m = 0.0  # m to the line of the light the hold is off for

  def reset(self):
    self.weight.x = 0.0
    self.map_m = None

  def _held_map(self, map_signal_m: float | None, v_ego: float) -> float | None:
    if map_signal_m is not None:
      self.map_m, self.map_age = map_signal_m, 0.0
    elif self.map_m is not None:
      self.map_age += self.dt
      self.map_m = None if self.map_age > MAP_KEEP_S else self.map_m - v_ego * self.dt
    return self.map_m

  def update(self, sm, output_a_target_e2e, curve_offset, v_cruise, map_signal_m=None):
    cs, md, rs = sm['carState'], sm['modelV2'], sm['radarState']
    map_m = self._held_map(map_signal_m, cs.vEgo)
    self._arm(map_signal_m, map_m, cs.vEgo)
    self.hold = self.armed and map_hold(cs.vEgo, map_m)
    lead = min(lead_factor(rs.leadOne, cs.vEgo), lead_factor(rs.leadTwo, cs.vEgo))
    if lead == 0.0 or not gain_gate(cs.vEgo, md, curve_offset, map_m):
      self.weight.x = 0.0
      return output_a_target_e2e
    fade = gain_fade(md) * lead
    self.weight.x = min(self.weight.x, fade)
    self.weight.update(fade)
    gain = cruise_gain(cs.vEgo, v_cruise, sm['selfdriveState'].personality)
    if gain <= 0.0:  # at the set speed, or forceDecel: never lift what the model asks
      return output_a_target_e2e
    return float(output_a_target_e2e + self.weight.x * (gain - output_a_target_e2e))

  def _arm(self, map_signal_m: float | None, map_m: float | None, v_ego: float) -> None:
    if self.armed:
      if v_ego < GAIN_MIN_SPEED and map_m is not None:
        self.armed, self.dead_m = False, map_m
    elif map_signal_m is not None and map_signal_m > self.dead_m + MAP_NEW_LIGHT_M:
      self.armed = True
    else:
      self.dead_m = map_signal_m if map_signal_m is not None else self.dead_m - v_ego * self.dt
      self.armed = self.dead_m < 0.0
