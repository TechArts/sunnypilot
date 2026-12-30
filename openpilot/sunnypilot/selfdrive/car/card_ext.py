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


class CarExt:
  """card's sunnypilot steps: the pause key and the Genesis-mode wheel button."""
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
    self.params = params
    self.pause_resume = PauseResumeKey(CP, CP_SP)
    profile = driver_profile.load(params)  # the one process that logs the profile's problems and sets the offroad alert
    self.genesis_mode = GenesisModeButton(CP, params, profile.wheel_button)

  def buttons(self, CS, CS_SP, sm) -> None:
    # the pause key resumes openpilot cruise from standby (before anything reads the button events)
    self.pause_resume.update(CS, sm['carControl'].enabled, panda_fault(sm['pandaStates']))
    # a long press of the programmable wheel button switches openpilot -> Genesis mode (dashcam mode, the car's own assists) while
    # openpilot neither cruises nor steers (MADS active counts: latActive is false at a stop), and back only in Park
    cc, cc_sp = sm['carControl'], sm['carControlSP']
    if self.genesis_mode.update(CS_SP.customButton, CS, cc.enabled or cc.latActive or cc_sp.mads.active):
      cloudlog.warning(f"genesis mode button: OpenpilotEnabledToggle -> {self.params.get_bool('OpenpilotEnabledToggle')}, onroad cycle")
