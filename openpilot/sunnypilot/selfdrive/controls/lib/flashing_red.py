"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

A flashing red at the mapped light ahead (a signal in flash mode: an all-way stop), from traffic_lightd's approach window (trafficLightSP
windowRed / windowAmber / windowGreen, one message per READ_HZ read). The driver's call (2027-01-02): a flashing red is a stop sign, cued
by the stop-sign cue's rules and not the red light's (stop_cue.py; longitudinal_planner.py passes its distance as the cue's sign).

Picture checked, 17a 12:57-13:02: both heads lit ~0.5 s, dark ~0.6 s; the window counted 3-4 red lamps lit and 1 dark (a far head stays).
A read is lit with at least LIT_MIN red lamps and no more than one under the most of the last LEVEL_S, dark with at most a third of
that most. Anything between (a head missed for a read, the usual read of a steady red) voids the phase in progress and starts the count
over, and no flash is taken until LEVEL_S of reads without one: a flash mode's window holds two levels only, a normal light's count also
reads the ones between. The count also starts over on a phase out of PHASE_S (a steady red, a red that comes or goes once), a green or an
amber in the window (a red turning green, a yellow, a flashing yellow), the approach ending, a new light (the distance jumps up
approach.NEW_LIGHT_M), or the light more than MAX_M out (far reads drop lamps at random). Flashing: lit again after PHASES phases in a row
(lit, dark: one flash). It latches for this approach, until one of the resets above: a read that drops out after it (a lead hiding a
head, a missed lamp) must not hand the light back to the red cue, which would cue a second time for the same light (review 7g).
Mined approach reads of 139 routes (e0-18b, research/fix-flashing-red-stop-2027-01-02.md): only 17a latches. A first draft (no clean-read
rule, phases to 1.3 s) also latched at 7 normal lights that read green later (fixtures flashred_13e_1026 ... flashred_159_3530): 13e's
dark phase read 1.0 s, the others had reads between lit and dark. A flashing red lit by one or two lamps is not caught.
"""
from collections import deque

from openpilot.sunnypilot.selfdrive.traffic_light.approach import NEW_LIGHT_M

LEVEL_S = 2.5  # s of reads the lamp level is the most of
LIT_MIN = 3  # red lamps
# s: a lit or a dark phase of a flashing red (50-60 flashes a minute, lit 1/2 to 2/3 of it: 0.33-0.8 s), as read at traffic_lightd's 5 Hz;
# 17a read 0.4 and 0.6 s, a normal light's dark dip 1.0 s (13e 10:25.3)
PHASE_S = (0.3, 0.9)
PHASES = 2
MAX_M = 100.0  # m to the mapped line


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
    self._unclear_t = -1e3  # s, the last read neither lit nor dark

  def update(self, t: float, distance: float, red: int, amber: int, green: int) -> bool:
    """One approach read at t: distance m to the mapped line (-1: no approach), the window's lamp counts. Returns flashing."""
    if distance < 0.0 or (self._d is not None and distance > self._d + NEW_LIGHT_M) or green or (amber and amber >= red):
      self.reset()
      if distance < 0.0:
        return False
    self._d = distance
    if self.flashing:
      return True
    self._reds.append((t, red))
    while self._reds[0][0] < t - LEVEL_S:
      self._reds.popleft()
    most = max(r for _, r in self._reds)
    dark = 3 * red <= most
    if not (dark or (red >= LIT_MIN and red >= most - 1)):
      self._phases, self._lit, self._first = 0, None, False  # the phase in progress is void: the next one counts only in full
      self._unclear_t = t
    elif self._lit is None:
      self._lit, self._since = not dark, t
    elif dark == self._lit:
      in_phase = (self._first or t - self._since >= PHASE_S[0]) and t - self._since <= PHASE_S[1]
      self._phases = self._phases + 1 if in_phase else 0
      self._lit, self._since, self._first = not dark, t, False
    elif t - self._since > PHASE_S[1]:
      self._phases = 0
    if distance > MAX_M:
      self._phases = 0
    if self._lit and self._phases >= PHASES and t - self._unclear_t > LEVEL_S:
      self.flashing = True
    return self.flashing
