"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import DT_CTRL, structs
from openpilot.cereal import custom, log
from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP

EventName = log.OnroadEvent.EventName


FINGERPRINTS = {"hyundai": "GENESIS_GV70_2ND_GEN", "toyota": "TOYOTA_RAV4_TSS2"}


class SteerFaultDrive:
  """selfdrived steps of CarEvents then CarSpecificEventsSP on the same events, as selfdrived runs them; the steer fault event per step."""
  def __init__(self, brand="hyundai", min_steer_speed=0., steer_at_standstill=False):
    CP = structs.CarParams(brand=brand, carFingerprint=FINGERPRINTS[brand], minSteerSpeed=min_steer_speed,
                           steerAtStandstill=steer_at_standstill)
    CP_SP = custom.CarParamsSP()
    self.car_events = CarEvents(CP, CP_SP)
    self.car_events_sp = CarSpecificEventsSP(CP, CP_SP)
    self.CS_prev = structs.CarState(standstill=True)

  def step(self, v_ego=0., fault=False, n=1):
    seen = set()
    for _ in range(n):
      CS = structs.CarState(vEgo=v_ego, standstill=v_ego == 0., steerFaultTemporary=fault)
      events = self.car_events.update(CS, self.CS_prev, structs.CarControl())
      self.car_events_sp.update(CS, events)
      seen |= {e for e in (EventName.steerTempUnavailable, EventName.steerTempUnavailableSilent) if events.has(e)}
      self.CS_prev = CS
    return seen


class TestSteerFaultBelowSteerSpeed(OpenpilotTestCase):
  def test_fault_returning_as_the_car_creeps_off_is_silent(self):
    # the MDPS fault flickers at the stop, clears for 0.1 s and comes back at 0.09 m/s with the wheel speeds already off standstill
    drive = SteerFaultDrive()
    drive.step(n=int(3. / DT_CTRL))
    assert drive.step(fault=True, n=15) == {EventName.steerTempUnavailableSilent}
    assert drive.step(v_ego=0.02, n=10) == set()
    assert drive.step(v_ego=0.09, fault=True, n=10) == {EventName.steerTempUnavailableSilent}

  def test_silent_for_the_whole_fault_as_the_car_speeds_up(self):
    drive = SteerFaultDrive()
    drive.step(v_ego=0.1, n=int(3. / DT_CTRL))
    assert drive.step(v_ego=0.2, fault=True) == {EventName.steerTempUnavailableSilent}
    assert drive.step(v_ego=5., fault=True, n=50) == {EventName.steerTempUnavailableSilent}
    drive.step(v_ego=5., n=10)
    assert drive.step(v_ego=5., fault=True) == {EventName.steerTempUnavailable}

  @parameterized.expand([("hyundai", 0., 0.31), ("toyota", 0., 1.), ("hyundai", 10., 10.5)])
  def test_fault_above_the_steer_speed_is_the_loud_alert(self, brand, min_steer_speed, v_ego):
    drive = SteerFaultDrive(brand, min_steer_speed)
    drive.step(v_ego=v_ego, n=int(3. / DT_CTRL))
    assert drive.step(v_ego=v_ego, fault=True, n=10) == {EventName.steerTempUnavailable}

  def test_fault_below_a_cars_min_steer_speed_is_silent(self):
    drive = SteerFaultDrive(min_steer_speed=10.)
    drive.step(v_ego=8., n=int(3. / DT_CTRL))
    assert drive.step(v_ego=8., fault=True, n=10) == {EventName.steerTempUnavailableSilent}

  def test_fault_from_below_min_steer_speed_is_loud_once_openpilot_steers(self):
    drive = SteerFaultDrive(min_steer_speed=14.3)
    drive.step(v_ego=13., n=int(3. / DT_CTRL))
    assert drive.step(v_ego=13., fault=True, n=10) == {EventName.steerTempUnavailableSilent}
    assert drive.step(v_ego=25., fault=True, n=10) == {EventName.steerTempUnavailable}

  def test_creeping_car_that_steers_at_standstill_gets_the_loud_alert(self):
    drive = SteerFaultDrive(steer_at_standstill=True)
    drive.step(v_ego=0.2, n=int(3. / DT_CTRL))
    assert drive.step(v_ego=0.2, fault=True, n=10) == {EventName.steerTempUnavailable}
