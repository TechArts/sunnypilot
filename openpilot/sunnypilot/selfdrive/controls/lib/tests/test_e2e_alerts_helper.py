"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import dataclasses
from types import SimpleNamespace

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase

from opendbc.car import structs
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib import wait_for_green as wfg
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import (E2EAlertsHelper, GREEN_LIGHT_X_THRESHOLD, LEAD_DEPART_GO_GAIN,
                                                                           LEAD_DEPART_GO_SPEED)
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import LIGHT, Lookup
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_wait_for_green import FakeSignals, FakeSM
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

CFG = DEFAULT_PROFILE.green_light

GearShifter = structs.CarState.GearShifter
# Hyundai's drivable gears besides drive are sport and manumatic; low raises wrongGear
FORWARD_GEARS = [GearShifter.drive, GearShifter.sport, GearShifter.manumatic]
NOT_FORWARD_GEARS = [GearShifter.park, GearShifter.reverse, GearShifter.neutral, GearShifter.unknown, GearShifter.low]
GO_WAIT_FRAMES = round(CFG.go_wait_s / DT_MDL)
GREEN = GREEN_LIGHT_X_THRESHOLD + 20.0  # m: the model's path clears the stop (the green trigger)


class FakeEvents:
  def __init__(self):
    self.count = 0

  def add(self, name):
    self.count += 1


# a fixture: OpenpilotTestCase passes it to every test that takes a helper argument
def helper():
  with OpenpilotPrefix():
    p = Params()
    p.put_bool("GreenLightAlert", True, block=True)
    p.put_bool("LeadDepartAlert", True, block=True)
    yield E2EAlertsHelper(CarInterface.get_non_essential_params(CAR.GENESIS_GV70_2ND_GEN))


def disable(helper, key):
  """Turn an alert off in the settings, as the next params refresh would."""
  Params().put_bool(key, False, block=True)
  helper.green_light_alert_enabled = helper._params.get_bool("GreenLightAlert")
  helper.lead_depart_alert_enabled = helper._params.get_bool("LeadDepartAlert")


def sm(v_ego=0.0, gas=False, path_end=5.0, lead_d=None, brake=False, lead_v=0.0, gear=GearShifter.drive, long_active=False, accel=-2.0):
  cs = SimpleNamespace(standstill=v_ego < 0.1, vEgo=v_ego, gearShifter=gear, gasPressed=gas, brakePressed=brake)
  lead = SimpleNamespace(present=lead_d is not None, dRel=lead_d if lead_d is not None else 0.0, vLead=lead_v)
  return {'carState': cs, 'modelV2': SimpleNamespace(position=SimpleNamespace(x=[0.0, path_end])), 'radarState': SimpleNamespace(leadOne=lead),
          'carControl': SimpleNamespace(longActive=long_active, actuators=SimpleNamespace(accel=accel))}


def run(helper, events, frames, light_red=False, mapped_light=False, **kw):
  """Run frames model frames with the same inputs; returns the frames (index) that chimed."""
  chimed = []
  for i in range(frames):
    before = events.count
    helper.update(sm(**kw), events, light_red=light_red, mapped_light=mapped_light)
    if events.count > before:
      chimed.append(i)
  return chimed


def stop(helper, events, lead_d=None, brake=False, gear=GearShifter.drive):
  """Drive, then stand still long enough for the cue to be allowed (2 s after moving), with a short model path (red light)."""
  run(helper, events, 20, v_ego=10.0, lead_d=lead_d, gear=gear)
  assert run(helper, events, frames(3.0), lead_d=lead_d, brake=brake, gear=gear) == []


def frames(seconds):
  return round(seconds / DT_MDL)


def green_until_trigger(helper, events, brake=True):
  """Clear the path (green) with the brake in the given state until the trigger starts the wait; no chime before it."""
  for _ in range(frames(2.0)):
    assert run(helper, events, 1, path_end=GREEN, brake=brake) == []
    if helper.pending_frame is not None:
      return
  raise AssertionError("no trigger")


def lead_until_trigger(helper, events, brake=False):
  """The close lead pulls away (7.5 m at 2 m/s) with the brake in the given state until the trigger starts the wait; no chime before it."""
  for _ in range(frames(2.0)):
    assert run(helper, events, 1, lead_d=7.5, lead_v=2.0, brake=brake) == []
    if helper.pending_frame is not None:
      assert not helper.pending_green
      return
  raise AssertionError("no trigger")


class TestGreenChimeUniversal(OpenpilotTestCase):
  def test_chimes_once_if_the_car_is_still_stopped_after_the_wait(self, helper):
    events = FakeEvents()
    stop(helper, events)
    chimed = run(helper, events, frames(5.0), path_end=GREEN)
    assert len(chimed) == 1
    assert chimed[0] >= GO_WAIT_FRAMES  # not before the wait (trigger 0.3 s + CFG.go_wait_s)

  def test_no_chime_when_the_car_starts_moving_by_itself(self, helper):
    """Cruise (openpilot or the car's) or the driver pulls away within the wait: no cue."""
    events = FakeEvents()
    stop(helper, events)
    run(helper, events, frames(0.5), path_end=GREEN)
    assert run(helper, events, frames(5.0), v_ego=2.0, path_end=GREEN) == []

  def test_no_chime_when_the_driver_presses_the_gas_during_the_wait(self, helper):
    events = FakeEvents()
    stop(helper, events)
    run(helper, events, frames(0.5), path_end=GREEN)
    assert run(helper, events, frames(1.0), gas=True, path_end=GREEN) == []
    assert helper.pending_frame is None

  def test_no_chime_when_openpilot_pulls_away_within_the_wait(self, helper):
    """openpilot drives the speed and asks to go while the car is still stopped (it moves ~0.5 s later): no cue (113 28:03.4)."""
    events = FakeEvents()
    stop(helper, events)
    run(helper, events, frames(0.5), path_end=GREEN, long_active=True)
    assert helper.pending_frame is not None
    assert run(helper, events, frames(5.0), path_end=GREEN, long_active=True, accel=0.6) == []

  def test_chimes_when_openpilot_keeps_holding_the_stop(self, helper):
    """openpilot drives the speed but keeps braking on a green (a missed green, the model not going): the cue still sounds."""
    events = FakeEvents()
    stop(helper, events)
    assert len(run(helper, events, frames(5.0), path_end=GREEN, long_active=True)) == 1

  def test_chimes_when_openpilot_lets_go_briefly_then_keeps_holding(self, helper):
    """A 0.1 s release at the stop that ends in a hold again: the wait restarts, the cue still sounds once."""
    events = FakeEvents()
    stop(helper, events)
    run(helper, events, frames(0.5), path_end=GREEN, long_active=True)
    assert run(helper, events, frames(0.1), path_end=GREEN, long_active=True, accel=0.6) == []
    assert len(run(helper, events, frames(5.0), path_end=GREEN, long_active=True)) == 1

  def test_one_chime_per_stop_even_if_the_path_flickers(self, helper):
    events = FakeEvents()
    stop(helper, events)
    assert len(run(helper, events, frames(3.0), path_end=GREEN)) == 1
    run(helper, events, frames(1.0), gas=True)  # re-arms the state machine (not allowed), the car does not move
    assert run(helper, events, frames(5.0), path_end=GREEN) == []

  def test_next_stop_chimes_again(self, helper):
    events = FakeEvents()
    stop(helper, events)
    assert len(run(helper, events, frames(3.0), path_end=GREEN)) == 1
    stop(helper, events)
    assert len(run(helper, events, frames(3.0), path_end=GREEN)) == 1

  def test_published_flag_marks_the_chime_frame(self, helper):
    events = FakeEvents()
    stop(helper, events)
    flags = []
    for _ in range(frames(3.0)):
      helper.update(sm(path_end=GREEN), events)
      flags.append(helper.green_light_alert)
    assert sum(flags) == 1 and events.count == 1

  def test_lead_departure_then_green_is_one_chime(self, helper):
    """A car ahead pulls away (lead-depart cue), then the path clears (green cue) at the same stop: one chime."""
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    chimed = run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0)  # still a close lead (< 8 m), 3.5 m further away: lead-depart cue
    chimed += run(helper, events, frames(3.0), path_end=GREEN)
    assert len(chimed) == 1

  def test_green_turned_off_during_the_wait_does_not_chime(self, helper):
    events = FakeEvents()
    stop(helper, events)
    run(helper, events, frames(0.5), path_end=GREEN)
    assert helper.pending_frame is not None
    disable(helper, "GreenLightAlert")
    assert run(helper, events, frames(3.0), path_end=GREEN) == []

  def test_lead_depart_turned_off_during_the_wait_does_not_chime(self, helper):
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    lead_until_trigger(helper, events)
    disable(helper, "LeadDepartAlert")
    assert run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0) == []


class TestBrakeReleaseIsGoing(OpenpilotTestCase):
  """F32: the driver letting go of the brake means they are already going; the chime is for a driver who has not noticed."""

  @parameterized.expand([0.2, 0.5, 0.6, 0.8], names=("release_after",))  # routes 5d/5e: released 0.2-0.8 s after the trigger, the chime came after
  def test_release_during_the_wait_does_not_chime(self, helper, release_after):
    events = FakeEvents()
    stop(helper, events, brake=True)
    green_until_trigger(helper, events)
    assert run(helper, events, frames(release_after), path_end=GREEN, brake=True) == []
    assert run(helper, events, frames(3.0), path_end=GREEN) == []

  def test_release_after_the_chime_keeps_the_chime(self, helper):
    """Route 5d 3:25.6: the chime came 0.4 s before the driver let go."""
    events = FakeEvents()
    stop(helper, events, brake=True)
    green_until_trigger(helper, events)
    assert len(run(helper, events, frames(CFG.go_wait_s + 0.2), path_end=GREEN, brake=True)) == 1
    assert run(helper, events, frames(3.0), path_end=GREEN) == []

  def test_brake_held_through_the_wait_chimes(self, helper):
    events = FakeEvents()
    stop(helper, events, brake=True)
    green_until_trigger(helper, events)
    assert len(run(helper, events, frames(3.0), path_end=GREEN, brake=True)) == 1

  def test_release_just_before_the_trigger_does_not_chime(self, helper):
    """The driver saw the green before the model's path cleared."""
    events = FakeEvents()
    stop(helper, events, brake=True)
    run(helper, events, frames(CFG.brake_release_lookback_s / 2), brake=False)
    assert run(helper, events, frames(5.0), path_end=GREEN) == []

  def test_foot_off_long_before_the_green_chimes(self, helper):
    """The car holds the stop (Auto Hold, openpilot cruise): no release near the green, so the chime stays."""
    events = FakeEvents()
    stop(helper, events, brake=True)
    run(helper, events, frames(CFG.brake_release_lookback_s + 2.0), brake=False)
    assert len(run(helper, events, frames(5.0), path_end=GREEN)) == 1

  def test_no_brake_at_all_chimes(self, helper):
    """openpilot cruise holding the stop: the brake is never pressed (a press ends cruise)."""
    events = FakeEvents()
    stop(helper, events)
    assert len(run(helper, events, frames(5.0), path_end=GREEN)) == 1

  def test_release_then_brake_again_chimes(self, helper):
    """A release followed by a new press before the trigger: the driver is not going."""
    events = FakeEvents()
    stop(helper, events, brake=True)
    run(helper, events, frames(0.2), brake=False)
    green_until_trigger(helper, events, brake=True)
    assert len(run(helper, events, frames(3.0), path_end=GREEN, brake=True)) == 1

  def test_release_then_brake_again_during_the_wait_chimes(self, helper):
    """Released 0.2 s after the trigger, pressed again at 0.4 s, the car never moved: the driver is not going."""
    events = FakeEvents()
    stop(helper, events, brake=True)
    green_until_trigger(helper, events)
    assert run(helper, events, frames(0.2), path_end=GREEN, brake=True) == []
    assert run(helper, events, frames(0.2), path_end=GREEN) == []
    assert len(run(helper, events, frames(3.0), path_end=GREEN, brake=True)) == 1

  def test_lead_departure_release_during_the_wait_does_not_chime(self, helper):
    """Route 5d 3:07.4: the car ahead pulled away, the driver let go of the brake before the chime."""
    events = FakeEvents()
    stop(helper, events, lead_d=4.0, brake=True)
    lead_until_trigger(helper, events, brake=True)
    run(helper, events, frames(0.2), lead_d=7.5, brake=True, lead_v=2.0)
    assert run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0) == []


class TestLeadDepartNeedsAMovingLead(OpenpilotTestCase):
  """b4 3:04.6, 14:28.9: stopped behind a stopped lead (vLead 0), its radar distance jumped ~1.1 m for > 0.3 s: no departure."""
  @parameterized.expand([0.0, 0.4], names=("lead_v",))
  def test_distance_jump_of_a_stopped_lead_does_not_chime(self, helper, lead_v):
    events = FakeEvents()
    stop(helper, events, lead_d=1.6)
    assert run(helper, events, frames(5.0), lead_d=2.7, lead_v=lead_v) == []
    assert helper.pending_frame is None

  def test_moving_lead_chimes(self, helper):
    events = FakeEvents()
    stop(helper, events, lead_d=1.6)
    assert len(run(helper, events, frames(5.0), lead_d=3.7, lead_v=1.0)) == 1

  def test_queue_creep_does_not_chime_until_the_lead_drives_off(self, helper):
    """14e 7:05.9: the stopped lead creeps ~2 m at <= 0.77 m/s and stops again: no chime; it drives off later: one chime."""
    events = FakeEvents()
    stop(helper, events, lead_d=4.5)
    assert run(helper, events, frames(2.0), lead_d=6.6, lead_v=0.75) == []
    assert run(helper, events, frames(5.0), lead_d=6.7) == []
    chimed = run(helper, events, frames(5.0), lead_d=7.9, lead_v=1.1)
    assert chimed == [0]  # held since the creep (its wait is over): it chimes the frame the lead goes

  def test_slow_pull_away_chimes_as_soon_as_the_lead_is_going(self, helper):
    """188 20:04.3: on the brake 5.5 m behind a lead that pulls away slowly (its radar dRel, vLead every 0.1 s from 20:02.5); it is going
    by the driver's rule (past the creep speed and 2 m off) at 20:04.0, the chime came at 20:04.3 (the trigger 20:03.36 + a 1.0 s wait)."""
    radar = [(5.90, 0.47), (5.95, 0.52), (6.10, 0.58), (6.20, 0.62), (6.25, 0.64), (6.40, 0.73), (6.55, 0.83), (6.55, 0.79), (6.65, 0.88),
             (6.75, 1.05), (6.85, 1.09), (6.95, 1.15), (7.05, 1.18), (7.25, 1.21), (7.35, 1.24), (7.50, 1.36), (7.60, 1.45), (7.65, 1.63),
             (7.80, 1.83), (7.95, 1.98), (8.35, 2.28), (8.65, 2.58)]
    events = FakeEvents()
    stop(helper, events, lead_d=5.5, brake=True)
    going = next(i * 0.1 for i, (d, v) in enumerate(radar) if v > LEAD_DEPART_GO_SPEED and d - 5.5 >= LEAD_DEPART_GO_GAIN)
    chimed = [i * 0.1 for i, (d, v) in enumerate(radar) if run(helper, events, frames(0.1), lead_d=d, lead_v=v, brake=True)]
    assert len(chimed) == 1 and 0 <= chimed[0] - going <= 0.1  # 20a: 0.3 s after

  def test_lurch_under_two_metres_does_not_chime(self, helper):
    """The driver's rule: a lead that lurches (here 1.1 s past LEAD_DEPART_GO_SPEED, up to 1.5 m/s) and stops again within 2 m is not leaving."""
    speeds = [0.5, 0.9, 1.2, 1.4] + [1.5] * 7 + [1.4, 1.2, 0.9, 0.5, 0.2]
    events = FakeEvents()
    stop(helper, events, lead_d=4.0, brake=True)
    d = 4.0
    for v in speeds:
      d += v * 0.1
      assert run(helper, events, frames(0.1), lead_d=d, lead_v=v, brake=True) == []
    assert d - 4.0 < 2.0
    assert run(helper, events, frames(3.0), lead_d=d, brake=True) == []

  def test_trigger_waits_for_the_lead_to_move(self, helper):
    """Distance grown first (radar noise), the lead pulls away later: the trigger counts from its speed."""
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    run(helper, events, frames(1.0), lead_d=5.2)
    assert helper.pending_frame is None
    run(helper, events, frames(0.4), lead_d=5.5, lead_v=1.0)
    assert helper.pending_frame is not None


class TestForwardGearOnly(OpenpilotTestCase):
  """Backing out of a parking spot (a lead moving away, a long path) is not a cue to drive off."""
  @parameterized.expand(FORWARD_GEARS, names=("gear",))
  def test_green_chimes_in_a_forward_gear(self, helper, gear):
    events = FakeEvents()
    stop(helper, events, gear=gear)
    assert len(run(helper, events, frames(5.0), path_end=GREEN, gear=gear)) == 1

  @parameterized.expand(FORWARD_GEARS, names=("gear",))
  def test_lead_depart_chimes_in_a_forward_gear(self, helper, gear):
    events = FakeEvents()
    stop(helper, events, lead_d=1.6, gear=gear)
    assert len(run(helper, events, frames(5.0), lead_d=3.7, lead_v=1.0, gear=gear)) == 1

  @parameterized.expand(NOT_FORWARD_GEARS, names=("gear",))
  def test_no_chime_when_not_in_a_forward_gear(self, helper, gear):
    events = FakeEvents()
    stop(helper, events, gear=gear)
    assert run(helper, events, frames(5.0), path_end=GREEN, gear=gear) == []
    stop(helper, events, lead_d=1.6, gear=gear)
    assert run(helper, events, frames(5.0), lead_d=3.7, lead_v=1.0, gear=gear) == []


class TestLeadDepartOnlyWithoutOpenpilotLong(OpenpilotTestCase):
  """Route f5 15:03.7: openpilot cruise held the stop, the lead crept 2.8 m, openpilot rightly stayed put, and the chime rang anyway."""
  def test_no_lead_depart_chime_while_openpilot_drives(self, helper):
    events = FakeEvents()
    run(helper, events, 20, v_ego=10.0, lead_d=4.0, long_active=True)
    run(helper, events, frames(3.0), lead_d=4.0, long_active=True)
    assert run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0, long_active=True) == []

  def test_openpilot_engaging_during_the_wait_drops_the_chime(self, helper):
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    lead_until_trigger(helper, events)
    assert run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0, long_active=True) == []


class TestRedHoldsTheChime(OpenpilotTestCase):
  """No 'go' chime while traffic_lightd reads red: the model's go with no car ahead (a parked car's brake lights read as red), a lead that
  pulls away at a mapped light (turning on red). The chime waits for the red to go."""
  def test_green_cue_waits_for_the_red(self, helper):
    events = FakeEvents()
    stop(helper, events)
    assert run(helper, events, frames(5.0), path_end=GREEN, light_red=True) == []
    chimed = run(helper, events, frames(3.0), path_end=GREEN)
    assert chimed == [GO_WAIT_FRAMES - 1]  # go_wait_s after the last red frame

  def test_lead_departure_at_a_mapped_red_does_not_chime(self, helper):
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    assert run(helper, events, frames(5.0), lead_d=7.5, lead_v=2.0, light_red=True, mapped_light=True) == []

  def test_lead_departure_with_a_red_read_and_no_mapped_light_chimes(self, helper):
    """Behind a lead with no mapped light the red read is mostly its brake lights: a true departure still chimes."""
    events = FakeEvents()
    stop(helper, events, lead_d=4.0)
    assert len(run(helper, events, frames(3.0), lead_d=7.5, lead_v=2.0, light_red=True)) == 1

  def test_a_red_read_after_the_trigger_restarts_the_wait(self, helper):
    events = FakeEvents()
    stop(helper, events)
    green_until_trigger(helper, events, brake=False)
    assert run(helper, events, frames(3.0), path_end=GREEN, light_red=True) == []
    assert helper.pending_frame is not None
    assert len(run(helper, events, frames(3.0), path_end=GREEN)) == 1

  def test_no_chime_during_the_red_with_no_wait(self, helper):
    helper.cfg = dataclasses.replace(helper.cfg, go_wait_s=0.0)
    events = FakeEvents()
    stop(helper, events)
    assert run(helper, events, frames(5.0), path_end=GREEN, light_red=True) == []
    assert run(helper, events, frames(1.0), path_end=GREEN) == [0]

  def test_a_red_read_only_behind_the_lead_holds_the_chime_until_the_lead_has_gone(self, helper):
    """At a mapped light, a stop whose red heads were all inside the lead's box (traffic_lightd noRed with redHeads: a van's STOP decal,
    colour_13c_2720) holds the lead-departure chime while the lead is close, then lets it sound once the lead is gone (planner path:
    WaitForGreen.light_red_behind_lead)."""
    signals, fsm, events = FakeSignals(), FakeSM(), FakeEvents()
    signals.result = Lookup(True, near_stop=LIGHT)
    w = wfg.WaitForGreen(signals)
    fsm.light.state, fsm.light.redHeads = wfg.TrafficLightState.noRed, 1

    def drive(seconds, v=0.0, lead_d=None, lead_v=0.0):
      fsm.cs.vEgo = v
      fsm.lead = SimpleNamespace(present=lead_d is not None, dRel=lead_d or 0.0, radarTrackId=1)
      chimed = []
      for i in range(frames(seconds)):
        w.update(fsm, 30.0 if v > 0.0 else None)
        fsm.step()
        before = events.count
        helper.update(sm(v_ego=v, lead_d=lead_d, lead_v=lead_v), events, light_red=w.mapped_light and w.light_red_behind_lead,
                      mapped_light=w.mapped_light)
        chimed += [i] if events.count > before else []
      return chimed

    drive(1.0, v=10.0, lead_d=15.0)
    assert drive(3.0, lead_d=4.0) == [] and w.mapped_light and w.light_red_behind_lead
    assert drive(1.5, lead_d=7.5, lead_v=2.0) == []  # it pulls away: still close, held
    assert len(drive(3.0, lead_d=20.0, lead_v=4.0)) == 1  # gone: BOXED_LEAD_S, then the chime


def test_unknown_fingerprint_allows_drive_only():
  with OpenpilotPrefix():
    assert E2EAlertsHelper(structs.CarParams()).drivable_gears == (GearShifter.drive,)
