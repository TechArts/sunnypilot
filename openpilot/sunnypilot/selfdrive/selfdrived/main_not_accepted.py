"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from openpilot.common.realtime import DT_CTRL
from openpilot.sunnypilot.selfdrive.car.main_button_engage import main_button_engage

ButtonType = structs.CarState.ButtonEvent.Type

# the camera's main rose 0.04-0.18 s into every accepted MAIN from off (CruiseButtonAnalyst, drives f0-10e: 42 presses)
MAIN_ACCEPT_FRAMES = int(1.0 / DT_CTRL)


class MainNotAccepted:
  """mainNotAccepted (main-button engage, Genesis): a MAIN press, short or long, while cruise main is off that the camera drops leaves cruise
  off with no feedback (at a stop with the brake held, or while the engine's speed limiter is on: f6 32:02.6-32:15.2, 107 11:32.1,
  10c 18:50.0). Raised once, MAIN_ACCEPT_FRAMES after the press, when cruise main is still off. A press with main on (it turns cruise off)
  arms nothing, cruise main coming on disarms, and a newer press restarts the wait."""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.active = main_button_engage(CP, CP_SP)
    self.frames: int | None = None  # frames since an unanswered MAIN press from main off

  def update(self, CS: structs.CarState, fresh: bool = True) -> bool:
    """One selfdrived step. fresh: CS is a new carState (selfdrived repeats the last one when none arrived; its presses count once)."""
    if not self.active:
      return False
    if CS.cruiseState.available:
      self.frames = None
      return False
    if fresh and any(be.type == ButtonType.mainCruise and be.pressed for be in CS.buttonEvents):
      self.frames = 0
      return False
    if self.frames is None:
      return False
    self.frames += 1
    if self.frames < MAIN_ACCEPT_FRAMES:
      return False
    self.frames = None
    return True
