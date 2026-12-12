"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive import driver_profile
from openpilot.sunnypilot.selfdrive.car.genesis_mode import GenesisModeButton
from openpilot.sunnypilot.selfdrive.car.pause_resume import PauseResumeKey, panda_fault
from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollow


class CarExt:
  """card's sunnypilot steps: the pause key, the Genesis-mode wheel button and the speed-limit follow."""
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
    self.params = params
    self.pause_resume = PauseResumeKey(CP, CP_SP)
    profile = driver_profile.load(params)  # the one process that logs the profile's problems and sets the offroad alert
    self.genesis_mode = GenesisModeButton(CP, params, profile.wheel_button)
    self.speed_limit_follow = SpeedLimitFollow(CP, CP_SP, params, profile)

  def buttons(self, CS, CS_SP, sm) -> None:
    # the pause key resumes openpilot cruise from standby (before anything reads the button events)
    self.pause_resume.update(CS, sm['carControl'].enabled, panda_fault(sm['pandaStates']))
    # a long press of the programmable wheel button switches openpilot -> Genesis mode (dashcam mode, the car's own assists) while
    # openpilot neither cruises nor steers (MADS active counts: latActive is false at a stop), and back only in Park
    cc, cc_sp = sm['carControl'], sm['carControlSP']
    if self.genesis_mode.update(CS_SP.customButton, CS, cc.enabled or cc.latActive or cc_sp.mads.active):
      cloudlog.warning(f"genesis mode button: OpenpilotEnabledToggle -> {self.params.get_bool('OpenpilotEnabledToggle')}, onroad cycle")

  def set_speed(self, CS, CS_SP, enabled: bool, enabled_prev: bool, CS_prev, initial_cruise_speed: float, resolver, v_cruise_helper,
                is_metric: bool) -> None:
    # update_v_cruise / initialize_v_cruise, then a long MAIN from cruise off follows the speed limit (sets the speed over the helper's)
    self.speed_limit_follow.card_step(CS, CS_SP, enabled, enabled_prev, CS_prev, initial_cruise_speed, resolver, v_cruise_helper, is_metric)
    self.speed_limit_follow.publish(CS_SP)
