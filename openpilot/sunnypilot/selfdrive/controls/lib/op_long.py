"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car.structs import car


def op_long_active(car_control: car.CarControl) -> bool:
  """openpilot drives the speed this frame: carControl.longActive (engaged, no gas override). The e2e alerts, the red-light cue and the
  start-on-red guard read it here, so what counts as openpilot's stop is decided in one place. StopCueHelper and the SP planner's
  long_enabled read carControl.enabled instead (true under gas override too)."""
  return car_control.longActive
