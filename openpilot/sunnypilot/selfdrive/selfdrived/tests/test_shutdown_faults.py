from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.selfdrived.shutdown_faults import ShutdownFaultFilter

Gear = car.CarState.GearShifter
EventName = log.OnroadEvent.EventName
HOLD = ShutdownFaultFilter.PARK_HOLD_FRAMES


def panda_states(*ignitions):
  msg = messaging.new_message('pandaStates', len(ignitions))
  for ps, (line, can) in zip(msg.pandaStates, ignitions, strict=True):
    ps.ignitionLine, ps.ignitionCan = line, can
  return msg.pandaStates


ON, OFF = panda_states((True, False)), panda_states((False, False))


class TestShutdownFaultFilter(OpenpilotTestCase):
  """accFaulted / canError / canBusMissing at ignition off in Park are the car's ECUs going to sleep, not a fault."""

  def setUp(self):
    self.f = ShutdownFaultFilter()

  def frame(self, gear, pandas, *names):
    events = Events()
    for n in (EventName.doorOpen, *names):
      events.add(n)
    self.f.update(events, gear, pandas)
    return set(events.names)

  def test_faults_just_before_the_ignition_off_report_are_dropped(self):
    # recorded f7 / 10c: accFaulted, canBusMissing, then canError, the first frames before pandaStates shows the ignition off
    assert self.frame(Gear.park, ON, EventName.accFaulted, EventName.canBusMissing) == {EventName.doorOpen}
    assert self.frame(Gear.park, ON, EventName.accFaulted) == {EventName.doorOpen}
    for _ in range(50):
      assert self.frame(Gear.park, OFF, EventName.canError) == {EventName.doorOpen}

  def test_every_copy_of_a_fault_is_dropped(self):
    events = Events()
    events.add(EventName.canError)
    events.add(EventName.canError)
    self.f.update(events, Gear.park, OFF)
    assert EventName.canError not in events.names

  def test_a_real_fault_in_park_shows_after_the_hold(self):
    for _ in range(HOLD):
      assert EventName.canError not in self.frame(Gear.park, ON, EventName.canError)
    assert EventName.canError in self.frame(Gear.park, ON, EventName.canError)

  def test_out_of_park_nothing_is_held(self):
    for gear in (Gear.drive, Gear.reverse, Gear.neutral, Gear.unknown):
      assert EventName.accFaulted in self.frame(gear, OFF, EventName.accFaulted), gear

  def test_ignition_on_on_any_panda_or_no_panda_is_not_a_shutdown(self):
    for pandas in (panda_states((False, False), (True, False)), panda_states((False, True)), panda_states()):
      self.setUp()
      for _ in range(HOLD):
        self.frame(Gear.park, pandas, EventName.canError)
      assert EventName.canError in self.frame(Gear.park, pandas, EventName.canError)

  def test_the_hold_restarts_after_the_fault_clears(self):
    for _ in range(HOLD + 5):
      self.frame(Gear.park, ON, EventName.canError)
    self.frame(Gear.park, ON)
    assert EventName.canError not in self.frame(Gear.park, ON, EventName.canError)
