"""Ignition off in Park (GV70 route 117 37:47.4): the car goes to sleep, carState turns invalid and selfdrived stops adding the car
events, so the wrongGear / seatbeltNotLatched events that paused MADS vanish. MADS must stay paused, or locationd's next
inputsOK=False soft-disables it and shows "TAKE CONTROL IMMEDIATELY"."""
from opendbc.car import structs
from openpilot.cereal import log, custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import ET
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_car_state, make_mads, make_panda_state

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName
PARK = structs.CarState.GearShifter.park


def park(can_valid=True):
  cs = make_car_state(standstill=True, can_valid=can_valid)
  cs.gearShifter = PARK
  return cs


def step(mads, sd, cs, *events):
  for e in events:  # what selfdrived added this cycle
    sd.events.add(e)
  sd.state_machine.current_alert_types = []
  mads.update(cs)
  sd.CS_prev = cs
  sd.events.clear()
  sd.events_sp.clear()


def paused_in_park(mocker):
  mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
  mads.state_machine.state = State.enabled
  mads.enabled = mads.active = True
  step(mads, sd, park(), EventName.wrongGear, EventName.seatbeltNotLatched)
  assert mads.state_machine.state == State.paused
  return mads, sd


class TestShutdownInPark(OpenpilotTestCase):
  def test_invalid_car_state_keeps_pause(self, mocker):
    mads, sd = paused_in_park(mocker)
    sd.sm['pandaStates'] = [make_panda_state(mocker, ignition=False)]
    step(mads, sd, park(can_valid=False))  # no car events: canValid is false
    assert mads.state_machine.state == State.paused
    step(mads, sd, park(can_valid=False), EventName.locationdTemporaryError)
    assert mads.state_machine.state == State.paused
    assert ET.SOFT_DISABLE not in sd.state_machine.current_alert_types

  def test_invalid_car_state_with_ignition_on_keeps_pause(self, mocker):
    mads, sd = paused_in_park(mocker)
    sd.sm['pandaStates'] = [make_panda_state(mocker, ignition=True)]
    step(mads, sd, park(can_valid=False))
    assert mads.state_machine.state == State.paused

  def test_ignition_off_keeps_pause(self, mocker):
    mads, sd = paused_in_park(mocker)
    sd.sm['pandaStates'] = [make_panda_state(mocker, ignition=False)]
    step(mads, sd, make_car_state(standstill=True))  # the pause reasons gone with carState still valid: an isolated arm
    assert mads.state_machine.state == State.paused

  def test_resumes_after_a_can_glitch(self, mocker):
    mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.PAUSE)
    mads.state_machine.state = State.enabled
    mads.enabled = mads.active = True
    step(mads, sd, make_car_state(brake_pressed=True, standstill=True))
    assert mads.state_machine.state == State.paused
    step(mads, sd, make_car_state(standstill=True, can_valid=False))
    assert mads.state_machine.state == State.paused
    step(mads, sd, make_car_state(standstill=True))
    assert mads.state_machine.state == State.enabled

  def test_valid_car_state_without_pause_reasons_resumes(self, mocker):
    mads, sd = paused_in_park(mocker)
    sd.sm['pandaStates'] = []  # replay / sim without pandaStates
    step(mads, sd, make_car_state(standstill=True))
    assert mads.state_machine.state == State.enabled
