"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, AlertCallbackType, AlertSize, AlertStatus, AudibleAlert, EngagementAlert, \
  EventName, Events, Priority, VisualAlert


def pedal_pressed_disengage_alert(CP: car.CarParams, CS: car.CarState, sm: messaging.SubMaster, metric: bool, soft_disable_time: int, personality) -> Alert:
  # braking is the driver's choice: it still disengages, without the chime. The accelerator (DisengageOnAccelerator) and regen keep theirs
  return EngagementAlert(AudibleAlert.none if CS.brakePressed else AudibleAlert.disengage)


QUIET_ALERTS: dict[int, tuple[str, Alert | AlertCallbackType]] = {
  EventName.steerTempUnavailableSilent: (ET.WARNING, Alert(
    "Steering Assist Temporarily Unavailable",
    "",
    AlertStatus.userPrompt, AlertSize.small,
    Priority.LOW, VisualAlert.none, AudibleAlert.none, 1.8)),
  EventName.pedalPressed: (ET.USER_DISABLE, pedal_pressed_disengage_alert),
}


class QuietEvents(Events):
  """DriverProfile.alerts' quiet silent-steer-fault and brake-disengage alerts over upstream's EVENTS, Hyundai only."""
  def __init__(self, CP: car.CarParams, alerts):
    super().__init__()
    self.mapping = dict(EVENTS)
    for e, on in ((EventName.steerTempUnavailableSilent, alerts.quiet_silent_steer_fault), (EventName.pedalPressed, alerts.quiet_brake_disengage)):
      if on and CP.brand == "hyundai":
        et, alert = QUIET_ALERTS[e]
        self.mapping[e] = {**EVENTS[e], et: alert}

  def get_events_mapping(self) -> dict[int, dict[str, Alert | AlertCallbackType]]:
    return self.mapping
