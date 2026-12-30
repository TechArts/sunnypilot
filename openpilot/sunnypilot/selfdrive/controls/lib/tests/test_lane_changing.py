import unittest

from openpilot.cereal import log
from openpilot.sunnypilot.selfdrive.controls.controlsd_ext import lane_changing

LaneChangeState = log.LaneChangeState


class TestLaneChanging(unittest.TestCase):
  def test_only_a_running_lane_change(self):
    # carControlSP.laneChanging turns off the GV70 takeover's curve rules: preLaneChange waits without a time limit (blind spot, a blinker held
    # through a curve), so it must keep them
    for state, expected in ((LaneChangeState.off, False), (LaneChangeState.preLaneChange, False),
                            (LaneChangeState.laneChangeStarting, True), (LaneChangeState.laneChangeFinishing, True)):
      model_v2 = log.ModelDataV2.new_message()
      model_v2.meta.laneChangeState = state
      self.assertEqual(lane_changing(model_v2.as_reader()), expected, state)
