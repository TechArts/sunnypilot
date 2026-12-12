"""Ignition off in Park (GV70 route 117 37:47.4): the car goes to sleep, carState turns invalid and selfdrived stops adding the car
events, so the wrongGear / seatbeltNotLatched events that paused MADS vanish. MADS must stay paused, or locationd's next
inputsOK=False soft-disables it and shows "TAKE CONTROL IMMEDIATELY"."""
from openpilot.cereal import log, custom
from openpilot.sunnypilot.mads.helpers import MadsSteeringModeOnBrake
from openpilot.sunnypilot.mads.tests.test_mads_steering_mode import make_car_state, make_mads, make_panda_state
from openpilot.common.test import OpenpilotTestCase

State = custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState
EventName = log.OnroadEvent.EventName


def step(mads, sd, cs, *events):
  for e in events:  # what selfdrived added this cycle
    sd.events.add(e)
  mads.update(cs)
  sd.CS_prev = cs
  sd.events.clear()
  sd.events_sp.clear()


def paused_in_park(mocker):
  mads, sd = make_mads(mocker, MadsSteeringModeOnBrake.REMAIN_ACTIVE)
  mads.state_machine.state = State.enabled
  mads.enabled = mads.active = True
  step(mads, sd, make_car_state(standstill=True), EventName.wrongGear, EventName.seatbeltNotLatched)
  assert mads.state_machine.state == State.paused
  return mads, sd


class TestShutdownInPark(OpenpilotTestCase):

  def test_invalid_car_state_keeps_pause(self, mocker):
    self.mads, self.sd = paused_in_park(mocker)
    self.sd.sm['pandaStates'] = [make_panda_state(mocker, ignition=False)]
    asleep = make_car_state(standstill=True, can_valid=False)
    step(self.mads, self.sd, asleep)  # no car events: canValid is false
    assert self.mads.state_machine.state == State.paused
    step(self.mads, self.sd, asleep, EventName.locationdTemporaryError)
    assert self.mads.state_machine.state == State.paused

  def test_invalid_car_state_with_ignition_on_keeps_pause(self, mocker):
    self.mads, self.sd = paused_in_park(mocker)
    step(self.mads, self.sd, make_car_state(standstill=True, can_valid=False))
    assert self.mads.state_machine.state == State.paused

  def test_ignition_off_keeps_pause(self, mocker):
    self.mads, self.sd = paused_in_park(mocker)
    self.sd.sm['pandaStates'] = [make_panda_state(mocker, ignition=False)]
    step(self.mads, self.sd, make_car_state(standstill=True))
    assert self.mads.state_machine.state == State.paused

  def test_valid_car_state_without_pause_reasons_resumes(self, mocker):
    self.mads, self.sd = paused_in_park(mocker)
    step(self.mads, self.sd, make_car_state(standstill=True))
    assert self.mads.state_machine.state == State.enabled
