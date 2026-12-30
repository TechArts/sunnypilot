"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Sequence

from openpilot.cereal import messaging, custom

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import LINE_MARGIN_M, NEAR_STOP_M, stop_decel
from openpilot.sunnypilot.selfdrive.controls.lib.op_long import op_long_active
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, RedLight
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

# The tunable thresholds are DriverProfile.red_light (driver_profile.py).
STOP_SPEED_THRESHOLD = 1.0              # m/s, the model's planned speed at its horizon counts as stopped below this
STOP_SPEED_RATIO = 0.25                 # ... and it must also be well below the current speed
REARM_SPEED = 0.5                       # m/s, the car being below this re-arms the cue


class OneShotCue:
  """Fires once when the condition has held for hold_time, then stays silent until `present` was off for rearm_time or the car stopped."""

  def __init__(self, hold_time: float, rearm_time: float):
    self.hold_frames = round(hold_time / DT_MDL)
    self.rearm_frames = round(rearm_time / DT_MDL)
    self.reset()

  def reset(self) -> None:
    self.fired = False
    self.hold_timer = 0
    self.clear_timer = 0

  def step(self, condition: bool, present: bool, v_ego: float) -> bool:
    """Advance one model frame. Returns True on the frame the cue fires."""
    if not self.fired:
      self.hold_timer = self.hold_timer + 1 if condition else 0
      if self.hold_timer >= self.hold_frames:
        self.fired = True
        return True
    else:
      self.clear_timer = 0 if present else self.clear_timer + 1
      if v_ego < REARM_SPEED or self.clear_timer >= self.rearm_frames:
        self.reset()

    return False


def model_stop_distance(model_x: Sequence[float], model_v: Sequence[float], v_ego: float, lead_present: bool, lead_d_rel: float,
                        cfg: RedLight = DEFAULT_PROFILE.red_light) -> float | None:
  """The model's path ends (10 s horizon) at near-zero speed close ahead, and no lead vehicle explains that stop: the stop distance, else None."""
  if len(model_x) == 0 or len(model_x) != len(model_v):
    return None

  stop_dist = model_x[-1]
  stops = model_v[-1] < min(STOP_SPEED_THRESHOLD, STOP_SPEED_RATIO * v_ego)
  if not stops or stop_dist > cfg.stop_dist_max_m:
    return None

  return None if lead_present and lead_d_rel < stop_dist + cfg.lead_stop_margin_m else stop_dist


# The driver coasting (driver 2026-12-16: chimes only for danger, not far out while already slowing): openpilot not controlling the speed, the
# gas off and the car slowing. Then a stop cue waits for a stop that needs more than hard_decel_mps2 braking now (on 12c-13b the driver started
# braking for a mapped stop sign at a median 19 mph and 24 m, 1.4 m/s^2 then; a stop braking now crossed 2.5 m/s^2 before the driver's own
# brake in 2 of 21 stops). On the gas, or the car not slowing, the cues are as before. The first COAST_AFTER_GAS_S after the gas comes off is
# the foot moving to the brake, not a coast (fe 21:30.7: on the gas to 36 mph until 80 m from a stop sign, then braking at -4 m/s^2).
COAST_AFTER_GAS_S = 1.0


def driver_coasting(a_ego: float, since_gas: float, long_active: bool) -> bool:
  """since_gas: s since the last frame with the gas pressed (0 while pressed)."""
  return not long_active and since_gas > COAST_AFTER_GAS_S and a_ego < 0.0


# "Already stopping" (most logged cues came while the driver was easing in): the driver coasting (driver_coasting: only a hard stop cues), a
# brake press in the last brake_recent_s with no gas since, or openpilot controlling the speed (openpilot longitudinal only: stock SCC does not
# stop for lights) silence the cue, unless stopping at the model's stop point, after reaction_s at the current speed when not slowing (a_ego >=
# 0), needs more than late_decel_mps2 = v^2 / (2 * stop distance left after the reaction) (then the cue fires as before).
def red_ahead_not_slowing(v_ego: float, a_ego: float, brake_pressed: bool, stop_dist: float | None, since_brake: float = 1e3,
                          since_gas: float = 1e3, long_active: bool = False, cfg: RedLight = DEFAULT_PROFILE.red_light) -> bool:
  """No blinker gate: a red light in a turn lane still needs the driver to slow down. since_brake / since_gas: s since
  the last frame with the brake / gas pressed (0 while pressed); long_active: openpilot controls the speed (its planner brakes for the stop)."""
  if stop_dist is None or not _not_slowing(v_ego, a_ego, brake_pressed, cfg):
    return False
  # the model's stop point is where the car stops: no line margin
  if driver_coasting(a_ego, since_gas, long_active):
    return _hard(v_ego, stop_dist, 0.0, cfg)
  if _late(v_ego, a_ego, stop_dist, 0.0, cfg):
    return True
  return not (long_active or since_brake < min(since_gas, cfg.brake_recent_s))


# The map source, for a red the model has no stop point for yet (sun glare, range): traffic_lightd reads red at the mapped light ahead
# (wait_for_green.WaitForGreen.red_ahead), and a stop at its mapped line is already late as above. Only the late half: the line is the map's,
# and the camera's red alone is no reason to cue a driver who is easing in or whom openpilot drives.
def map_red_late(v_ego: float, a_ego: float, brake_pressed: bool, light_m: float | None, cfg: RedLight = DEFAULT_PROFILE.red_light,
                 coasting: bool = False) -> bool:
  """light_m: m to the mapped light's line while it reads red, None otherwise. coasting: driver_coasting."""
  if light_m is None or light_m > cfg.stop_dist_max_m or not _not_slowing(v_ego, a_ego, brake_pressed, cfg):
    return False
  return _hard(v_ego, light_m, LINE_MARGIN_M, cfg) if coasting else _late(v_ego, a_ego, light_m, LINE_MARGIN_M, cfg)


def _not_slowing(v_ego: float, a_ego: float, brake_pressed: bool, cfg: RedLight) -> bool:
  return v_ego > cfg.min_speed_mph * CV.MPH_TO_MS and a_ego > cfg.not_slowing_accel_mps2 and not brake_pressed


def _late(v_ego: float, a_ego: float, stop_dist: float, margin: float, cfg: RedLight) -> bool:
  return stop_decel(v_ego, stop_dist, cfg.reaction_s if a_ego >= 0.0 else 0.0, margin=margin) > cfg.late_decel_mps2


def _hard(v_ego: float, stop_dist: float, margin: float, cfg: RedLight) -> bool:
  return stop_decel(v_ego, stop_dist, 0.0, margin=margin) > cfg.hard_decel_mps2


class RedLightAlertHelper:
  def __init__(self, openpilot_longitudinal: bool = False, cfg: RedLight = DEFAULT_PROFILE.red_light):
    self.openpilot_longitudinal = openpilot_longitudinal
    self.cfg = cfg
    self._params = Params()
    self.frame = -1
    self.enabled = self._params.get_bool("RedLightAlert")

    self.cue = OneShotCue(cfg.hold_s, cfg.rearm_clear_s)
    self.red_light_alert = False
    self.since_brake = 1e3  # s
    self.since_gas = 1e3  # s
    self.stop_dist: float | None = None  # m, the model's stop no lead explains (also the wait-for-green map lookup's stop point)
    self.coasting = False  # driver_coasting this frame

  @property
  def stop_ahead(self) -> bool:
    """The model plans a stop no lead explains (also the BRAKE! cue's stop source, stop_cue.py)."""
    return self.stop_dist is not None

  def _read_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.enabled = self._params.get_bool("RedLightAlert")

  def step(self, condition: bool, v_ego: float, present: bool | None = None) -> bool:
    """Advance the debounce / one-shot cue one model frame. Returns True on the frame the cue fires. present: a stop is still
    ahead (default: the condition); after a cue only its absence for rearm_clear_s re-arms, so a gate that silences the condition while
    the same light is ahead cannot re-arm it."""
    if not self.enabled:
      self.cue.reset()
      return False
    return self.cue.step(condition, condition if present is None else present, v_ego)

  def read_condition(self, sm: messaging.SubMaster) -> bool:
    CS = sm['carState']
    model = sm['modelV2']
    lead = sm['radarState'].leadOne
    self.since_brake = 0.0 if CS.brakePressed else self.since_brake + DT_MDL
    self.since_gas = 0.0 if CS.gasPressed else self.since_gas + DT_MDL

    self.stop_dist = model_stop_distance(model.position.x, model.velocity.x, CS.vEgo, lead.present, lead.dRel, self.cfg)
    long_active = self.openpilot_longitudinal and op_long_active(sm['carControl'])
    self.coasting = driver_coasting(CS.aEgo, self.since_gas, long_active)
    return red_ahead_not_slowing(CS.vEgo, CS.aEgo, CS.brakePressed, self.stop_dist, self.since_brake, self.since_gas, long_active, self.cfg)

  def stop_at_sign(self, stop_sign_m: float | None) -> bool:
    """The model's stop is at the mapped stop sign ahead (stop_sign_m m to its line): a stop sign, not a red light."""
    return stop_sign_m is not None and self.stop_dist is not None and abs(self.stop_dist - stop_sign_m) <= NEAR_STOP_M

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP, stop_sign_m: float | None = None, red_light_m: float | None = None) -> None:
    """stop_sign_m: m to the mapped stop sign ahead whose approach stops (MapAhead.stop_sign_ahead_m), None without one; a model stop at it
    gets the stop sign cue (stop_cue.py), not this one. red_light_m: m to the mapped light ahead while traffic_lightd reads it red
    (WaitForGreen.red_light_ahead_m), None otherwise: the map source (map_red_late), only without a model stop. One cue for both sources."""
    self._read_params()

    CS = sm['carState']
    model = self.read_condition(sm) and not self.stop_at_sign(stop_sign_m)  # every frame: its brake / gas timers
    condition = model or (not self.stop_ahead and map_red_late(CS.vEgo, CS.aEgo, CS.brakePressed, red_light_m, self.cfg, self.coasting))
    self.red_light_alert = self.step(condition, CS.vEgo, self.stop_ahead or red_light_m is not None)
    if self.red_light_alert:
      events_sp.add(custom.OnroadEventSP.EventName.redLightAlert)

    self.frame += 1
