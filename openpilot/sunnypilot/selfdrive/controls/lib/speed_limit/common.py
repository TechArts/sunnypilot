"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.sunnypilot import IntEnumBase
from openpilot.sunnypilot.selfdrive.driver_profile import SpeedLimit

FREEWAY_MIN_KPH = 90  # km/h display: the profile's freeway_min_mph applies with an imperial display only


def freeway_min(cfg: SpeedLimit, is_metric: bool) -> int:
  """The lowest limit (display units) of the freeway class: the follow's freeway offset and the over-speed chime's freeway margin."""
  return FREEWAY_MIN_KPH if is_metric else cfg.freeway_min_mph


class Policy(IntEnumBase):
  car_state_only = 0
  map_data_only = 1
  car_state_priority = 2
  map_data_priority = 3
  combined = 4
  vote = 5  # Hyundai CCNC (GV70): nav, camera sign and OSM vote with guards (speed_limit/vote.py)


class OffsetType(IntEnumBase):
  off = 0
  fixed = 1
  percentage = 2


class Mode(IntEnumBase):
  off = 0
  information = 1
  warning = 2
  assist = 3
