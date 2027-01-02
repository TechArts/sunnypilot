from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.tests.test_early_stop import _step, stop_plan
from openpilot.selfdrive.test.longitudinal_maneuvers.harness import gv70_planner, planner_sm


class FakePubMaster:
  def __init__(self):
    self.sent = {}

  def send(self, service, msg):
    self.sent[service] = msg


def no_map():
  return SimpleNamespace(stop_sign_ahead_m=lambda: None, cue_sign_ahead_m=lambda: None, signal_ahead_m=lambda: None, light_ahead=lambda: False)


class FailingWaitForGreen:
  """A WaitForGreen whose update or fill raises."""
  def __init__(self, stage):
    self.stage = stage
    self.map_ahead = no_map()
    self.hold = self.mapped_light = self.cross_alert = self.green_ahead = False
    self.light_state = custom.TrafficLightSP.State.none

  def update(self, sm, stop_dist):
    if self.stage == "update":
      raise RuntimeError("update")

  def red_light_ahead_m(self):
    return None

  def flashing_red_ahead_m(self):
    return None

  def fill(self, wfg):
    if self.stage == "fill":
      raise RuntimeError("fill")
    wfg.mapValid = True


class TestWaitForGreenFailure(OpenpilotTestCase):
  def test_a_raise_turns_it_off_and_the_plan_goes_on(self):
    for stage in ("update", "fill"):
      planner = gv70_planner(init_v=1.0)
      planner.wait_for_green = FailingWaitForGreen(stage)
      assert _step(planner, 0.8, stop_plan(0.8, 1.0))  # the early stop still fires on the frame the update raised
      pm = FakePubMaster()
      planner.publish(planner_sm(), pm)
      assert planner.wait_for_green is None, stage
      assert pm.sent['longitudinalPlan'].longitudinalPlan.shouldStop
      assert not pm.sent['longitudinalPlanSP'].longitudinalPlanSP.waitForGreen.mapValid
      assert _step(planner, 0.55, stop_plan(0.55, 3.5))  # off for the drive: later frames run without it, the stop still holds


class TestPublishPlanSP(OpenpilotTestCase):
  def test_alerts_and_wait_for_green_land_in_the_message(self):
    planner = gv70_planner()
    planner.wait_for_green = FailingWaitForGreen(None)
    planner.red_light_alert_helper.red_light_alert = True
    planner.cruise_gain.hold = True
    planner.cruise_gain.even_stop.accel = -0.7
    planner.cruise_gain.green_lift = True
    pm = FakePubMaster()
    planner.publish_longitudinal_plan_sp(planner_sm(), pm)
    sp = pm.sent['longitudinalPlanSP'].longitudinalPlanSP
    assert sp.e2eAlerts.redLightAlert
    assert sp.waitForGreen.mapValid and sp.waitForGreen.mapHold and sp.waitForGreen.greenLift
    assert abs(sp.waitForGreen.evenStopAccel + 0.7) < 1e-6

  def test_without_wait_for_green_the_hold_fields_stay_default(self):
    planner = gv70_planner()
    planner.cruise_gain.hold = True
    pm = FakePubMaster()
    planner.publish_longitudinal_plan_sp(planner_sm(), pm)
    sp = pm.sent['longitudinalPlanSP'].longitudinalPlanSP
    assert not sp.waitForGreen.mapHold and not sp.e2eAlerts.redLightAlert
