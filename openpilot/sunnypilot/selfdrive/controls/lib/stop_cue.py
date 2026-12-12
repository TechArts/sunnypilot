"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from typing import TypeGuard

from openpilot.cereal import messaging, custom

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import stop_decel
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import OneShotCue
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile, RedLight, StopCue
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


# The tunable thresholds are DriverProfile.stop_cue (driver_profile.py).
# Stop sign cue, two sources:
# - camera: the Hyundai camera flags a stop sign (carStateSP.cameraStopSign), openpilot drives and the car is not slowing down for it;
# - map (openpilot on or off): a mapped stop sign ahead (the wait-for-green map lookup) that a stop at its line, after the red-light reaction
#   time, needs more than the red-light late decel for, and the car isn't already slowing about that hard. 2026-12-04: 10 of the 11 camera
#   flags on routes d8-de were with openpilot off (silent); de 0:34 went from 31 mph at 68 m (gas) to the line at ~18 mph under openpilot.
# Brake now: the model asks for a hard stop that the driver has to start (a late red light).
MAP_SIGN_MIN_M = 10.0  # m: closer, the lookup is about to drop the sign and the car is at the line
MAP_SIGN_SLOWING_SHARE = 0.6  # the car decelerating at this share of the stop's need counts as slowing for it
MANUAL_CAMERA_SIGN_NEED = 1.2  # m/s^2: openpilot off, a camera stop sign cues only with a mapped sign ahead whose stop needs more than this


def stop_sign_not_slowing(long_active: bool, sign: bool, v_ego: float, a_ego: float, brake_pressed: bool, cfg: StopCue = DEFAULT_PROFILE.stop_cue,
                          red_light: RedLight = DEFAULT_PROFILE.red_light, sign_m: float | None = None) -> bool:
  """The camera flags a stop sign and nothing shows the car is slowing down (same semantics as red_ahead_not_slowing). openpilot off: only
  when a mapped stop sign ahead confirms it and a stop at its line already needs more than MANUAL_CAMERA_SIGN_NEED (the camera alone also
  flags ramp-side and parking-lot signs; replay f0-10e 2026-12-08)."""
  if not (sign and v_ego > cfg.stop_sign_min_speed_mps and a_ego > red_light.not_slowing_accel_mps2 and not brake_pressed):
    return False
  return long_active or (map_sign_in_range(sign_m, red_light) and map_sign_need(v_ego, sign_m, red_light) > MANUAL_CAMERA_SIGN_NEED)


def map_sign_in_range(sign_m: float | None, red_light: RedLight) -> TypeGuard[float]:
  return sign_m is not None and MAP_SIGN_MIN_M <= sign_m <= red_light.stop_dist_max_m


def map_sign_need(v_ego: float, sign_m: float, red_light: RedLight = DEFAULT_PROFILE.red_light) -> float:
  """m/s^2 a stop at the mapped line needs, braking after the reaction time."""
  return stop_decel(v_ego, sign_m, red_light.reaction_s)


def map_sign_too_fast(sign_m: float | None, v_ego: float, a_ego: float, brake_pressed: bool, cfg: StopCue = DEFAULT_PROFILE.stop_cue,
                      red_light: RedLight = DEFAULT_PROFILE.red_light) -> bool:
  """A mapped stop sign ahead that the car comes at too fast (openpilot on or off), the driver not braking."""
  if not map_sign_in_range(sign_m, red_light) or v_ego <= cfg.stop_sign_min_speed_mps or brake_pressed:
    return False
  need = map_sign_need(v_ego, sign_m, red_light)
  return need > red_light.late_decel_mps2 and a_ego > -MAP_SIGN_SLOWING_SHARE * need


def brake_now_needed(long_active: bool, v_ego: float, model_accel: float, brake_pressed: bool, model_should_stop: bool, stop_planned: bool,
                     cfg: StopCue = DEFAULT_PROFILE.stop_cue) -> bool:
  """The model requests a hard decel at speed for a stop it plans itself (e2e shouldStop, or a path ending at standstill with no lead explaining it).
  Hard braking without that stop source is the MPC following a lead, which is not for this cue."""
  return (long_active and v_ego > cfg.brake_now_min_speed_mph * CV.MPH_TO_MS and model_accel < cfg.brake_now_accel_mps2 and
          not brake_pressed and (model_should_stop or stop_planned))


class StopCueHelper:
  """Stop sign cue and brake-now cue. Alerts only: no acceleration is changed. Runs after RedLightAlertHelper in the same frame and takes its
  RedLightAlert param and its model stop (stop_ahead: the model's path ends at a stop no lead explains, with the same red_light settings)."""

  def __init__(self, openpilot_longitudinal: bool, profile: DriverProfile = DEFAULT_PROFILE):
    self.cfg = profile.stop_cue
    self.red_light = profile.red_light
    self.openpilot_longitudinal = openpilot_longitudinal

    self.stop_sign = OneShotCue(self.cfg.stop_sign_hold_s, self.cfg.stop_sign_rearm_clear_s)
    self.map_sign = OneShotCue(self.cfg.stop_sign_hold_s, self.cfg.stop_sign_rearm_clear_s)
    self.brake_now = OneShotCue(self.cfg.brake_now_hold_s, self.cfg.brake_now_rearm_clear_s)
    self.stop_sign_alert = False
    self.brake_now_alert = False
    self.last_sign_m: float | None = None  # the mapped stop sign's last distance: a jump up is the next sign
    self.camera_marked = False  # the camera cue is quiet because the map cue fired for this sign

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP, stop_ahead: bool, red_light_alert_on: bool,
             sign_m: float | None = None) -> None:
    """sign_m: m to the mapped stop sign ahead (the wait-for-green map lookup), None without one."""
    CS = sm['carState']
    long_active = self.openpilot_longitudinal and sm['carControl'].enabled
    if not (self.cfg.enabled and red_light_alert_on):
      self.stop_sign.reset()
      self.map_sign.reset()
      self.camera_marked = False
      self.last_sign_m = None
      self.brake_now.reset()
      self.stop_sign_alert = self.brake_now_alert = False
      return

    sign = sm['carStateSP'].cameraStopSign
    slowing_cond = stop_sign_not_slowing(long_active, sign, CS.vEgo, CS.aEgo, CS.brakePressed, self.cfg, self.red_light, sign_m)
    if sign_m is not None:
      # the next sign: the last one reached its line and the lookup moved on (back-to-back stops keep it busy, so `present` never clears);
      # a one-frame jump while still approaching (a missed gate on a curve) is the same sign
      if self.last_sign_m is not None and self.last_sign_m < MAP_SIGN_MIN_M and sign_m > self.last_sign_m + MAP_SIGN_MIN_M:
        self.map_sign.reset()
        if self.camera_marked:
          self.stop_sign.reset()
        self.camera_marked = False
      self.last_sign_m = sign_m
    camera = self.stop_sign.step(slowing_cond, sign, CS.vEgo)
    mapped = self.map_sign.step(map_sign_too_fast(sign_m, CS.vEgo, CS.aEgo, CS.brakePressed, self.cfg, self.red_light),
                                sign_m is not None, CS.vEgo)
    if camera:
      self.map_sign.fired = True  # one cue per sign: the other source stays quiet until it re-arms
      self.camera_marked = False
    if mapped and not self.stop_sign.fired:
      self.stop_sign.fired = self.camera_marked = True
    self.stop_sign_alert = camera or mapped

    model = sm['modelV2']
    brake_cond = brake_now_needed(long_active, CS.vEgo, model.action.desiredAcceleration, CS.brakePressed, model.action.shouldStop, stop_ahead,
                                  self.cfg)
    self.brake_now_alert = self.brake_now.step(brake_cond, brake_cond, CS.vEgo)

    if self.stop_sign_alert:
      events_sp.add(custom.OnroadEventSP.EventName.stopSignAlert)
    if self.brake_now_alert:
      events_sp.add(custom.OnroadEventSP.EventName.brakeNowAlert)
