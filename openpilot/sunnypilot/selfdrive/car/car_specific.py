"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import log, custom
from opendbc.car import structs

from opendbc.car.chrysler.values import RAM_DT
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.main_not_accepted import MainNotAccepted

EventName = log.OnroadEvent.EventName
EventNameSP = custom.OnroadEventSP.EventName
GearShifter = structs.CarState.GearShifter

# controlsd's lateral standstill: below max(CP.minSteerSpeed, this) openpilot does not steer, unless CP.steerAtStandstill
STEER_STANDSTILL_SPEED = 0.3  # m/s


class CarSpecificEventsSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP):
    self.CP = CP
    self.CP_SP = CP_SP

    self.low_speed_alert = False
    self.main_not_accepted = MainNotAccepted(CP, CP_SP)
    self.silent_steer_fault = False

  def update(self, CS: structs.CarState, events: Events, fresh: bool = True):
    events_sp = EventsSP()

    # upstream keeps a temporary steer fault silent only while CS.standstill, which the wheel speeds clear at the first creep: a fault that
    # starts, or comes back, while creeping has nothing to take over. Held until the fault clears, as upstream holds its standstill case.
    # Below CP.minSteerSpeed the fault is silent too, without the hold: past that speed openpilot steers and the fault is the loud one
    if not CS.steerFaultTemporary:
      self.silent_steer_fault = False
    elif events.has(EventName.steerTempUnavailable):
      creep = not self.CP.steerAtStandstill and (self.silent_steer_fault or abs(CS.vEgo) <= STEER_STANDSTILL_SPEED)
      self.silent_steer_fault = creep
      if creep or abs(CS.vEgo) <= self.CP.minSteerSpeed:
        events.remove(EventName.steerTempUnavailable)
        events.add(EventName.steerTempUnavailableSilent)

    if self.CP.brand == 'chrysler':
      if self.CP.carFingerprint in RAM_DT:
        # remove belowSteerSpeed event from CarSpecificEvents as RAM_DT uses a different logic
        if events.has(EventName.belowSteerSpeed):
          events.remove(EventName.belowSteerSpeed)

        # TODO-SP: use if/elif to have the gear shifter condition takes precedence over the speed condition
        # TODO-SP: add 1 m/s hysteresis
        if CS.vEgo >= self.CP.minEnableSpeed:
          self.low_speed_alert = False
        if self.CP.minEnableSpeed >= 14.5 and CS.gearShifter != GearShifter.drive:
          self.low_speed_alert = True
      if self.low_speed_alert:
        events.add(EventName.belowSteerSpeed)

    elif self.CP.brand == 'toyota':
      if self.CP.openpilotLongitudinalControl:
        if CS.cruiseState.standstill and not CS.brakePressed and self.CP_SP.enableGasInterceptor:
          if events.has(EventName.resumeRequired):
            events.remove(EventName.resumeRequired)

    if self.main_not_accepted.update(CS, fresh):
      events_sp.add(EventNameSP.mainNotAccepted)

    return events_sp
