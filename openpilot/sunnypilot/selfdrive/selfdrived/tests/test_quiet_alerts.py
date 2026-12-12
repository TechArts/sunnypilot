from types import SimpleNamespace

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import ET, Alert
from openpilot.sunnypilot.selfdrive.selfdrived.quiet_alerts import QuietEvents

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert
HYUNDAI = car.CarParams.new_message(brand="hyundai")


def quiet(steer_fault, brake):
  return QuietEvents(HYUNDAI, SimpleNamespace(quiet_silent_steer_fault=steer_fault, quiet_brake_disengage=brake))


def steer_fault(events):
  return events.get_events_mapping()[EventName.steerTempUnavailableSilent][ET.WARNING]


def disengage(events, brake):
  alert = events.get_events_mapping()[EventName.pedalPressed][ET.USER_DISABLE]
  return alert if isinstance(alert, Alert) else alert(None, SimpleNamespace(brakePressed=brake), None, True, 0, None)


class TestQuietAlerts(OpenpilotTestCase):
  def test_silent_steer_fault_is_text_only(self):
    alert = steer_fault(quiet(True, False))
    assert alert.audible_alert == AudibleAlert.none
    assert alert.visual_alert == VisualAlert.none
    assert alert.alert_text_1 == "Steering Assist Temporarily Unavailable"

  def test_brake_disengage_has_no_chime_but_still_disengages(self):
    events = quiet(False, True)
    assert disengage(events, brake=True).audible_alert == AudibleAlert.none
    assert ET.NO_ENTRY in events.get_events_mapping()[EventName.pedalPressed]

  def test_accelerator_or_regen_disengage_keeps_the_chime(self):
    assert disengage(quiet(True, True), brake=False).audible_alert == AudibleAlert.disengage

  def test_quieting_off_is_upstream(self):
    events = quiet(False, False)
    assert steer_fault(events).audible_alert == AudibleAlert.prompt
    assert steer_fault(events).visual_alert == VisualAlert.steerRequired
    assert disengage(events, brake=True).audible_alert == AudibleAlert.disengage
