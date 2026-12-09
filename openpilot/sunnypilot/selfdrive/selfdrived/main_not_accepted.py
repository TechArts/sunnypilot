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
MAIN_ALERT_MAX_FRAMES = int(3.0 / DT_CTRL)  # the alert is held at most this long


class MainNotAccepted:
  """mainNotAccepted (main-button engage, Genesis): a MAIN press, short or long, while cruise main is off that the camera drops leaves cruise
  off with no feedback (at a stop with the brake held, or while the engine's speed limiter is on: f6 32:02.6-32:15.2, 107 11:32.1,
  10c 18:50.0). Held from MAIN_ACCEPT_FRAMES after the press while cruise main stays off, for at most MAIN_ALERT_MAX_FRAMES: cruise main
  coming on or a newer press ends it at once (107 11:34.3: the next MAIN was accepted, its follow alert must not wait behind this one). A
  press with main on (it turns cruise off) arms nothing; a newer press restarts the wait."""

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.active = main_button_engage(CP, CP_SP)
    self.frames: int | None = None  # frames since an unanswered MAIN press from main off

  def update(self, CS: structs.CarState, fresh: bool = True) -> bool:
    """One selfdrived step: True while the alert is held. fresh: CS is a new carState (selfdrived repeats the last one when none arrived;
    its presses count once)."""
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
    if self.frames >= MAIN_ACCEPT_FRAMES + MAIN_ALERT_MAX_FRAMES:
      self.frames = None
      return False
    return self.frames >= MAIN_ACCEPT_FRAMES
