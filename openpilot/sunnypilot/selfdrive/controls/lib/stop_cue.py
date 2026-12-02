"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import messaging, custom

from openpilot.common.constants import CV
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import OneShotCue
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile, RedLight, StopCue
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP


# The tunable thresholds are DriverProfile.stop_cue (driver_profile.py).
# Stop sign cue: the Hyundai camera flags a stop sign (carStateSP.cameraStopSign) and the car is not slowing down for it.
# Brake now: the model asks for a hard stop that the driver has to start (a late red light).
def stop_sign_not_slowing(long_active: bool, sign: bool, v_ego: float, a_ego: float, brake_pressed: bool, cfg: StopCue = DEFAULT_PROFILE.stop_cue,
                          red_light: RedLight = DEFAULT_PROFILE.red_light) -> bool:
  """The camera flags a stop sign, openpilot drives, and nothing shows the car is slowing down (same semantics as red_ahead_not_slowing)."""
  return (long_active and sign and v_ego > cfg.stop_sign_min_speed_mps and a_ego > red_light.not_slowing_accel_mps2 and
          not brake_pressed)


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
    self.brake_now = OneShotCue(self.cfg.brake_now_hold_s, self.cfg.brake_now_rearm_clear_s)
    self.stop_sign_alert = False
    self.brake_now_alert = False

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP, stop_ahead: bool, red_light_alert_on: bool) -> None:
    CS = sm['carState']
    long_active = self.openpilot_longitudinal and sm['carControl'].enabled
    if not (self.cfg.enabled and red_light_alert_on):
      self.stop_sign.reset()
      self.brake_now.reset()
      self.stop_sign_alert = self.brake_now_alert = False
      return

    sign = sm['carStateSP'].cameraStopSign
    slowing_cond = stop_sign_not_slowing(long_active, sign, CS.vEgo, CS.aEgo, CS.brakePressed, self.cfg, self.red_light)
    self.stop_sign_alert = self.stop_sign.step(slowing_cond, sign, CS.vEgo)

    model = sm['modelV2']
    brake_cond = brake_now_needed(long_active, CS.vEgo, model.action.desiredAcceleration, CS.brakePressed, model.action.shouldStop, stop_ahead,
                                  self.cfg)
    self.brake_now_alert = self.brake_now.step(brake_cond, brake_cond, CS.vEgo)

    if self.stop_sign_alert:
      events_sp.add(custom.OnroadEventSP.EventName.stopSignAlert)
    if self.brake_now_alert:
      events_sp.add(custom.OnroadEventSP.EventName.brakeNowAlert)
