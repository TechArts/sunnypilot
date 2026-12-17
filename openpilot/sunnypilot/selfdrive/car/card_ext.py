"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.sunnypilot.selfdrive.car.pause_resume import PauseResumeKey, panda_fault


class CarExt:
  """card's sunnypilot steps: the pause key."""
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params):
    self.params = params
    self.pause_resume = PauseResumeKey(CP, CP_SP)

  def buttons(self, CS, CS_SP, sm) -> None:
    # the pause key resumes openpilot cruise from standby (before anything reads the button events)
    self.pause_resume.update(CS, sm['carControl'].enabled, panda_fault(sm['pandaStates']))
