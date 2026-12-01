from types import SimpleNamespace

from openpilot.cereal import log
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import EVENTS, ET, Alert, Events

EventName = log.OnroadEvent.EventName
AudibleAlert = car.CarControl.HUDControl.AudibleAlert
VisualAlert = car.CarControl.HUDControl.VisualAlert


def steer_fault(events):
  return events.get_events_mapping()[EventName.steerTempUnavailableSilent][ET.WARNING]


def disengage(events, brake):
  alert = events.get_events_mapping()[EventName.pedalPressed][ET.USER_DISABLE]
  return alert if isinstance(alert, Alert) else alert(None, SimpleNamespace(brakePressed=brake), None, True, 0, None)


class TestQuietAlerts(OpenpilotTestCase):
  def test_silent_steer_fault_is_text_only(self):
    alert = steer_fault(Events(quiet_silent_steer_fault=True, quiet_brake_disengage=False))
    assert alert.audible_alert == AudibleAlert.none
    assert alert.visual_alert == VisualAlert.none
    assert alert.alert_text_1 == "Steering Assist Temporarily Unavailable"

  def test_brake_disengage_has_no_chime_but_still_disengages(self):
    events = Events(quiet_silent_steer_fault=False, quiet_brake_disengage=True)
    assert disengage(events, brake=True).audible_alert == AudibleAlert.none
    assert ET.NO_ENTRY in events.get_events_mapping()[EventName.pedalPressed]

  def test_accelerator_or_regen_disengage_keeps_the_chime(self):
    assert disengage(Events(), brake=False).audible_alert == AudibleAlert.disengage

  def test_quieting_off_is_upstream(self):
    events = Events(False, False)
    assert steer_fault(events).audible_alert == AudibleAlert.prompt
    assert steer_fault(events).visual_alert == VisualAlert.steerRequired
    assert disengage(events, brake=True).audible_alert == AudibleAlert.disengage

  def test_quieting_leaves_upstream_events_untouched(self):
    Events()
    assert EVENTS[EventName.steerTempUnavailableSilent][ET.WARNING].audible_alert == AudibleAlert.prompt
    assert EVENTS[EventName.pedalPressed][ET.USER_DISABLE].audible_alert == AudibleAlert.disengage
