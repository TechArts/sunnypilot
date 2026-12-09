"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import unittest
from types import SimpleNamespace

from opendbc.sunnypilot.car.hyundai.cluster_alert import ClusterAlertCarController
from openpilot.cereal import custom
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import fired_e2e_alert

ClusterAlert = custom.CarControlSP.ClusterAlert


class FakeSM:
  """The longitudinalPlanSP e2eAlerts fired_e2e_alert reads (also the UI's alert-bookmark test)."""
  def __init__(self, updated=True, red=False, green=False, lead_depart=False):
    self.updated = {'longitudinalPlanSP': updated}
    self._plan = SimpleNamespace(e2eAlerts=SimpleNamespace(redLightAlert=red, greenLightAlert=green, leadDepartAlert=lead_depart))

  def __getitem__(self, key):
    return self._plan


class TestClusterAlertRequest(unittest.TestCase):
  def test_red(self):
    assert fired_e2e_alert(FakeSM(red=True)) == ClusterAlert.red

  def test_green_from_either_e2e_alert(self):
    assert fired_e2e_alert(FakeSM(green=True)) == ClusterAlert.green
    assert fired_e2e_alert(FakeSM(lead_depart=True)) == ClusterAlert.green

  def test_none(self):
    assert fired_e2e_alert(FakeSM()) == ClusterAlert.none

  def test_one_shot_only_on_new_plan_message(self):
    assert fired_e2e_alert(FakeSM(updated=False, red=True)) == ClusterAlert.none

  def test_red_wins_over_green(self):
    assert fired_e2e_alert(FakeSM(red=True, green=True)) == ClusterAlert.red

  def test_car_controller_latches_the_published_message(self):
    # card hands the carControlSP reader itself to CI.apply (no conversion to the opendbc struct), so the latch compares capnp enums
    for name, sm in (("red", FakeSM(red=True)), ("green", FakeSM(lead_depart=True)), ("none", FakeSM())):
      cc_sp = custom.CarControlSP.new_message(clusterAlert=fired_e2e_alert(sm)).as_reader()
      ctrl = ClusterAlertCarController()
      ctrl.update_cluster_alert(cc_sp, 100)
      assert ctrl.cluster_alert == name
