"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

A flashing red at the mapped light ahead (a signal in flash mode: an all-way stop), from traffic_lightd's approach window (trafficLightSP
windowRed / windowAmber / windowGreen, one message per READ_HZ read). The driver's call (2027-01-02): a flashing red is a stop sign, cued
by the stop-sign cue's rules and not the red light's (stop_cue.py; longitudinal_planner.py passes its distance as the cue's sign).

Picture checked, 17a 12:57-13:02: both heads lit ~0.5 s, dark ~0.6 s; the window counted 3-4 red lamps lit and 1 dark (a far head stays).
A frame is lit with at least LIT_MIN red lamps and no more than one under the most of the last LEVEL_S, dark with at most a third of that
most; anything between (a head missed for a frame, the usual read of a steady red) starts the count over, as do a phase out of PHASE_S
(a steady red, a red that comes or goes once), a green or an amber in the window (a red turning green, a yellow, a flashing yellow), the
approach ending, a new light (the distance jumps up approach.NEW_LIGHT_M), or the light more than MAX_M out (far reads drop lamps at
random). Flashing: lit again after PHASES phases in a row (lit, dark: one flash); it holds until KEEP_S after the last phase change.
The mined approach reads of 139 routes (routes e0-18b) hold 6 other such reads, all at lights that read green later (research/
fix-flashing-red-stop-2027-01-02.md): a flashing red lit by one or two lamps is not caught.
"""
from collections import deque

from openpilot.sunnypilot.selfdrive.traffic_light.approach import NEW_LIGHT_M

LEVEL_S = 2.5  # s of reads the lamp level is the most of
LIT_MIN = 3  # red lamps
PHASE_S = (0.3, 1.3)  # s: a lit or a dark phase of a flashing red (50-60 flashes a minute, about half lit), read at traffic_lightd's 5 Hz
PHASES = 2
MAX_M = 100.0  # m to the mapped line
KEEP_S = 1.5  # s


class FlashingRed:
  def __init__(self):
    self.reset()

  def reset(self) -> None:
    self.flashing = False
    self._d: float | None = None
    self._reds: deque[tuple[float, int]] = deque()
    self._lit: bool | None = None
    self._since = 0.0  # s, the read the current phase began (the first read seen, for the first phase)
    self._first = True  # the current phase is the first seen: it may have begun before the window opened
    self._phases = 0  # phases in a row within PHASE_S, the current one not counted
    self._changed_t = 0.0  # s, the last phase change

  def update(self, t: float, distance: float, red: int, amber: int, green: int) -> bool:
    """One approach read at t: distance m to the mapped line (-1: no approach), the window's lamp counts. Returns flashing."""
    if distance < 0.0 or (self._d is not None and distance > self._d + NEW_LIGHT_M) or green or (amber and amber >= red):
      self.reset()
      if distance < 0.0:
        return False
    self._d = distance
    self._reds.append((t, red))
    while self._reds[0][0] < t - LEVEL_S:
      self._reds.popleft()
    most = max(r for _, r in self._reds)
    dark = 3 * red <= most
    if not (dark or (red >= LIT_MIN and red >= most - 1)):
      self._phases = 0
    elif self._lit is None:
      self._lit, self._since = not dark, t
    elif dark == self._lit:
      in_phase = (self._first or t - self._since >= PHASE_S[0]) and t - self._since <= PHASE_S[1]
      self._phases = self._phases + 1 if in_phase else 0
      self._lit, self._since, self._first, self._changed_t = not dark, t, False, t
    elif t - self._since > PHASE_S[1]:
      self._phases = 0
    if distance > MAX_M:
      self._phases = 0
    if self._lit and self._phases >= PHASES:
      self.flashing = True
    elif self.flashing and t - self._changed_t > KEEP_S:
      self.flashing = False
    return self.flashing
