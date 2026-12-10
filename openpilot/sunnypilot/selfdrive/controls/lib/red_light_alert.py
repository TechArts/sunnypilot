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
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import stop_decel
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, RedLight
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

# The tunable thresholds are DriverProfile.red_light (driver_profile.py).
STOP_SPEED_THRESHOLD = 1.0              # m/s, the model's planned speed at its horizon counts as stopped below this
STOP_SPEED_RATIO = 0.25                 # ... and it must also be well below the current speed
STOPPED_SPEED = 0.5                     # m/s, the car being below this re-arms the cue


def fired_e2e_alert(sm: messaging.SubMaster) -> custom.CarControlSP.ClusterAlert:
  """The e2e alert the newest longitudinalPlanSP raised, as the cluster shows it: red (red light) wins over green (green light, lead depart).
  One-shot: the planner raises each alert for a single message (the car controller latches it), so a stale message is none."""
  if not sm.updated['longitudinalPlanSP']:
    return custom.CarControlSP.ClusterAlert.none
  e2e_alerts = sm['longitudinalPlanSP'].e2eAlerts
  if e2e_alerts.redLightAlert:
    return custom.CarControlSP.ClusterAlert.red
  if e2e_alerts.greenLightAlert or e2e_alerts.leadDepartAlert:
    return custom.CarControlSP.ClusterAlert.green
  return custom.CarControlSP.ClusterAlert.none


class OneShotCue:
  """Fires once when the condition has held for hold_time, then stays silent until `present` was off for rearm_time or the car stopped."""

  def __init__(self, hold_time: float, rearm_time: float):
    self.hold_frames = round(hold_time / DT_MDL)
    self.rearm_frames = round(rearm_time / DT_MDL)
    self.fired = False
    self.hold_timer = 0
    self.clear_timer = 0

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
        self.hold_timer = 0
        self.clear_timer = 0
        return True
    else:
      self.clear_timer = 0 if present else self.clear_timer + 1
      if v_ego < STOPPED_SPEED or self.clear_timer >= self.rearm_frames:
        self.reset()

    return False


def model_stop_distance(model_x: Sequence[float], model_v: Sequence[float], v_ego: float, lead_status: bool, lead_d_rel: float,
                        cfg: RedLight = DEFAULT_PROFILE.red_light) -> float | None:
  """The model's path ends (10 s horizon) at near-zero speed close ahead, and no lead vehicle explains that stop: the stop distance, else None."""
  if len(model_x) == 0 or len(model_x) != len(model_v):
    return None

  stop_dist = model_x[-1]
  stops = model_v[-1] < min(STOP_SPEED_THRESHOLD, STOP_SPEED_RATIO * v_ego)
  if not stops or stop_dist > cfg.stop_dist_max_m:
    return None

  return None if lead_status and lead_d_rel < stop_dist + cfg.lead_stop_margin_m else stop_dist


# "Already stopping" (most logged cues came while the driver was easing in): a brake press in the last brake_recent_s with no gas since, the
# gas released in the last gas_lift_s with the car coasting, or openpilot controlling the speed (openpilot longitudinal only: stock SCC does not
# stop for lights) silence the cue, unless stopping at the model's stop point, after reaction_s at the current speed when not slowing (a_ego >=
# 0), needs more than late_decel_mps2 = v^2 / (2 * stop distance left after the reaction) (then the cue fires as before).
def red_ahead_not_slowing(v_ego: float, a_ego: float, brake_pressed: bool, stop_dist: float | None, since_brake: float = 1e3,
                          since_gas: float = 1e3, long_active: bool = False, cfg: RedLight = DEFAULT_PROFILE.red_light) -> bool:
  """No blinker gate: a red light in a turn lane still needs the driver to slow down. since_brake / since_gas: s since
  the last frame with the brake / gas pressed (0 while pressed); long_active: openpilot controls the speed (its planner brakes for the stop)."""
  if stop_dist is None or v_ego <= cfg.min_speed_mph * CV.MPH_TO_MS or a_ego <= cfg.not_slowing_accel_mps2 or brake_pressed:
    return False
  # the model's stop point is where the car stops: no line margin
  if stop_decel(v_ego, stop_dist, cfg.reaction_s if a_ego >= 0.0 else 0.0, margin=0.0) > cfg.late_decel_mps2:
    return True
  easing_in = since_brake < min(since_gas, cfg.brake_recent_s) or (0.0 < since_gas < cfg.gas_lift_s and a_ego < 0.0)
  return not (long_active or easing_in)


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
    self.stop_ahead = False  # the model plans a stop no lead explains (also the BRAKE! cue's stop source, stop_cue.py)
    self.stop_dist: float | None = None  # m, that stop's distance (also the wait-for-green map lookup's stop point)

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

    stop_dist = model_stop_distance(model.position.x, model.velocity.x, CS.vEgo, lead.present, lead.dRel, self.cfg)
    self.stop_dist = stop_dist
    self.stop_ahead = stop_dist is not None
    long_active = self.openpilot_longitudinal and sm['carControl'].longActive
    return red_ahead_not_slowing(CS.vEgo, CS.aEgo, CS.brakePressed, stop_dist, self.since_brake, self.since_gas, long_active, self.cfg)

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP) -> None:
    self._read_params()

    condition = self.read_condition(sm)
    self.red_light_alert = self.step(condition, sm['carState'].vEgo, self.stop_ahead)
    if self.red_light_alert:
      events_sp.add(custom.OnroadEventSP.EventName.redLightAlert)

    self.frame += 1
