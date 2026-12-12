"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL


def ignition_off(panda_states) -> bool:
  return len(panda_states) > 0 and not any(ps.ignitionLine or ps.ignitionCan for ps in panda_states)


class ShutdownFaultFilter:
  """At ignition off in Park the car's ECUs go to sleep (TCS.ACCEnable goes non-zero, messages stop), which reads as
  accFaulted / canError / canBusMissing. They come up to 0.1 s before the pandaStates that report the ignition off, so in Park these
  faults are held back for PARK_HOLD_FRAMES and dropped once every panda reports ignition off. Nothing is engaged in Park; a real fault
  shows after the hold and blocks engaging as before."""
  FAULTS = (log.OnroadEvent.EventName.accFaulted, log.OnroadEvent.EventName.canError, log.OnroadEvent.EventName.canBusMissing)
  PARK_HOLD_FRAMES = int(0.3 / DT_CTRL)

  def __init__(self):
    self.frames = 0  # consecutive frames in Park with one of FAULTS

  def update(self, events, gear_shifter, panda_states) -> None:
    present = [e for e in self.FAULTS if e in events.names]
    if gear_shifter != car.CarState.GearShifter.park or not present:
      self.frames = 0
      return
    self.frames += 1
    if self.frames <= self.PARK_HOLD_FRAMES or ignition_off(panda_states):
      for e in present:
        while e in events.names:  # add_from_msg can carry an event twice (car events and selfdrived's own canError)
          events.remove(e)
