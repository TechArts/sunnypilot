"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Stop-sign stop (GV70 fork): at a mapped stop sign the driving model slows to a crawl near the line, then asks to speed up without having
stopped. Within NEAR_M of a mapped stop sign on a stopping approach (map_signals.MapAhead.stop_sign_ahead_m), while the car crawls
(STOPPED_SPEED to MAX_SPEED) and has not stopped there yet, the planner's cruise and model candidates get at most -DECEL: the stop the
model started is finished. A stop within NEAR_M counts for the sign; the next sign (its mapped distance growing by NEW_SIGN_M) re-arms it.
"""
from openpilot.sunnypilot.selfdrive.traffic_light.light_colour import STOPPED_SPEED

NEAR_M = 20.0  # m to the mapped line: the map's line can sit several metres past the painted one
MAX_SPEED = 4.5  # m/s: faster than a crawl the model is still slowing on its own
DECEL = 0.8  # m/s^2: from a 2 m/s crawl, a stop within 2.5 m
NEW_SIGN_M = 10.0


class StopSignStop:
  def __init__(self):
    self.done_m: float | None = None  # m to the line of the sign the car has stopped for
    self.active = False

  def update(self, v_ego: float, sign_m: float | None) -> bool:
    """sign_m: m to the mapped stop sign's line ahead, None without one. True while the plan must keep stopping."""
    if sign_m is None:
      self.done_m, self.active = None, False
      return False
    if self.done_m is not None and sign_m > self.done_m + NEW_SIGN_M:
      self.done_m = None
    if v_ego < STOPPED_SPEED and sign_m <= NEAR_M:
      self.done_m = sign_m
    self.active = self.done_m is None and sign_m <= NEAR_M and STOPPED_SPEED <= v_ego < MAX_SPEED
    return self.active
