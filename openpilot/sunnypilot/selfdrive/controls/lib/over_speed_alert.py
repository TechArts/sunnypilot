"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import messaging, custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import freeway_min
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, OverSpeed, SpeedLimit
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

# Audible over-speed alert: one chime when the car is faster than the resolved speed limit plus a margin.
# Independent of cruise state; alert only. The timings are DriverProfile.over_speed (driver_profile.py); the names below are its defaults.
OVER_SPEED_HOLD_TIME = DEFAULT_PROFILE.over_speed.hold_s  # s, the car must stay over limit + margin this long before the chime
LIMIT_CHANGE_EPS = 0.05  # m/s, a different limit
OVER_SPEED_REARM_CLEAR_TIME = DEFAULT_PROFILE.over_speed.rearm_clear_s  # s, it must stay at or below limit + margin this long to re-arm


def over_speed_margin_ms(margin: int, is_metric: bool) -> float:
  """Param value as the driver sees it (mph, or km/h when the display is metric; 0 = off) in m/s."""
  return margin * (CV.KPH_TO_MS if is_metric else CV.MPH_TO_MS)


def over_speed(v_ego: float, speed_limit: float, margin_ms: float) -> bool:
  """Over limit + margin. No valid limit: never."""
  return speed_limit > 0. and v_ego > speed_limit + margin_ms


class OverSpeedAlert:
  """Fires once when over speed has held for hold_time, then stays silent until a clear stretch of rearm_time. A limit change restarts
  the hold. Only a limit below the one the chime was for re-arms it at once (a new, lower road); a raise, or a flap back to that limit
  (30 -> 35 -> 30), keeps the latch so it does not chime again within the re-arm time."""

  def __init__(self, hold_time: float = OVER_SPEED_HOLD_TIME, rearm_time: float = OVER_SPEED_REARM_CLEAR_TIME, dt: float = DT_MDL):
    self.hold_frames = round(hold_time / dt)
    self.rearm_frames = round(rearm_time / dt)
    self.reset()

  def reset(self) -> None:
    self.fired = False
    self.hold_timer = 0
    self.clear_timer = 0
    self.limit = 0.
    self.fired_limit = 0.  # the limit the last chime was for

  def step(self, v_ego: float, speed_limit: float, margin: int, is_metric: bool) -> bool:
    """Advance one frame (margin 0 = off). Returns True on the frame the alert fires."""
    if margin <= 0:
      self.reset()
      return False

    if speed_limit <= 0. or abs(speed_limit - self.limit) > LIMIT_CHANGE_EPS:
      self.hold_timer = 0
      self.limit = max(speed_limit, 0.)
      if self.fired and 0. < speed_limit < self.fired_limit - LIMIT_CHANGE_EPS:
        self.fired = False
        self.clear_timer = 0

    over = over_speed(v_ego, speed_limit, over_speed_margin_ms(margin, is_metric))
    if not self.fired:
      self.hold_timer = self.hold_timer + 1 if over else 0
      if self.hold_timer >= self.hold_frames:
        self.fired = True
        self.fired_limit = speed_limit
        self.hold_timer = 0
        self.clear_timer = 0
        return True
    else:
      self.clear_timer = 0 if over else self.clear_timer + 1
      if self.clear_timer >= self.rearm_frames:
        self.reset()
    return False


class OverSpeedAlertHelper:
  def __init__(self, cfg: OverSpeed = DEFAULT_PROFILE.over_speed, speed_limit_cfg: SpeedLimit = DEFAULT_PROFILE.speed_limit):
    self._params = Params()
    self.frame = -1
    self.alert = OverSpeedAlert(cfg.hold_s, cfg.rearm_clear_s)
    self.freeway_margin = cfg.freeway_margin_mph
    self.follow_gap = cfg.follow_gap_mph
    self.speed_limit_cfg = speed_limit_cfg
    self.margin = 0
    self.is_metric = False
    self.over_speed_alert = False
    self.follow_offset_in_force: int | None = None  # the follow's offset over the limit in force (update)
    self._read_params()

  def _read_params(self) -> None:
    self.margin = int(self._params.get("SpeedLimitOverSpeedAlert", return_default=True))
    self.is_metric = self._params.get_bool("IsMetric")

  def margin_for(self, speed_limit: float, follow_offset: int | None = None) -> int:
    """The param's margin, or the profile's freeway margin over a freeway limit. The param at 0 keeps the chime off everywhere.
    follow_offset: speed-limit follow's offset in force (display units), None when not following. The chime then sits at least the
    profile's follow gap over the set speed the follow chose."""
    if self.margin <= 0:
      return self.margin
    margin = self.margin
    if self.freeway_margin > 0:
      limit_u = round(speed_limit * (CV.MS_TO_KPH if self.is_metric else CV.MS_TO_MPH))
      if limit_u >= freeway_min(self.speed_limit_cfg, self.is_metric):
        margin = self.freeway_margin
    if follow_offset is not None:
      margin = max(margin, follow_offset + self.follow_gap)
    return margin

  def update(self, sm: messaging.SubMaster, speed_limit: float, events_sp: EventsSP, follow_limit: float | None = None) -> None:
    """speed_limit: the limit in force now (SpeedLimitResolver.speed_limit_in_force, not a lower one ahead it is already slowing for).
    follow_limit: the limit speed-limit follow sets its offset for (SpeedLimitResolver.speed_limit_last); None: the one in force."""
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self._read_params()
    self.frame += 1

    cs_sp = sm['carStateSP']
    follow_offset = round(cs_sp.speedLimitFollowOffset) if cs_sp.speedLimitFollow else None
    # a lower limit ahead the vote took early: the follow's offset is the one for it (a low limit's cap: +5 instead of +11), not the one over
    # the limit in force the car is still slowing from. Keep the offset from while both limits were the same.
    if follow_offset is None:
      self.follow_offset_in_force = None
    elif follow_limit is None or abs(follow_limit - speed_limit) <= LIMIT_CHANGE_EPS:
      self.follow_offset_in_force = follow_offset
    elif self.follow_offset_in_force is not None:
      follow_offset = self.follow_offset_in_force
    self.over_speed_alert = self.alert.step(sm['carState'].vEgo, speed_limit, self.margin_for(speed_limit, follow_offset), self.is_metric)
    if self.over_speed_alert:
      events_sp.add(custom.OnroadEventSP.EventName.overSpeedAlert)
