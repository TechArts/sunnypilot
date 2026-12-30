"""Maneuver on the GV70 for the closed-loop studies: the GV70's planner (CarParams as card detects it, its aEgo reaching the planner, the
driver profile), optionally the real LongControl on the plan and a lossy actuator."""
from unittest import mock

import numpy as np

from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL, DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongControl
from openpilot.selfdrive.controls.radard import RADAR_TO_CAMERA
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers import maneuver
from openpilot.selfdrive.test.longitudinal_maneuvers.harness import FakeSubMaster, gv70_planner
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE


class GV70Maneuver(maneuver.Maneuver):
  """use_long_control runs the real LongControl on the plan as controlsd does; the car then delivers actuator_delivery x the requested
  decel (accel passes through) with a first-order lag of actuator_lag s. model_lead_now: the model predicts the lead at its current speed
  instead of its scripted future (a model that cannot see a stopped car start or stop again). a_req: the requested accel per step
  (LongControl's output with use_long_control, else the plan's); v_planner: the planner's v_desired filter."""

  def __init__(self, title, duration, profile=DEFAULT_PROFILE, use_long_control=False, actuator_delivery=1.0, actuator_lag=0.0,
               model_lead_now=False, **kwargs):
    super().__init__(title, duration, **kwargs)
    self.profile = profile
    self.use_long_control = use_long_control
    self.actuator_delivery = actuator_delivery
    self.actuator_lag = actuator_lag
    self.model_lead_now = model_lead_now
    self.a_req = np.zeros_like(self.t)
    self.v_planner = np.zeros_like(self.t)

  def _make_messages(self, i):
    msgs = super()._make_messages(i)
    msgs['carState'].aEgo = float(self.a_ego[i])
    if self.model_lead_now:
      v_lead = float(self.v_lead[i])
      x = (self.x_lead[i] - (self.x_ego[i] - RADAR_TO_CAMERA) + v_lead * np.asarray(ModelConstants.LEAD_T_IDXS)).tolist()
      for lead in msgs['modelV2'].leadsV3:
        lead.x, lead.v, lead.a = x, [v_lead] * len(x), [0.0] * len(x)
    return msgs

  def _step(self, i):
    self.planner.update(FakeSubMaster(self._make_messages(i)))
    a_req = self.planner.output_a_target
    if self.use_long_control:
      CS = car.CarState(vEgo=float(self.v_ego[i]), aEgo=float(self.a_ego[i]), standstill=bool(self.v_ego[i] < 0.01))
      for _ in range(round(DT_MDL / DT_CTRL)):  # controlsd runs at 100 Hz, the planner at 20 Hz
        a_req = self.long_control.update(True, CS, self.planner.output_a_target, self.planner.output_should_stop, (ACCEL_MIN, ACCEL_MAX))
    elif self.planner.output_should_stop:
      a_req = min(-0.5, a_req)
    a_ego = a_req * self.actuator_delivery if a_req < 0. else a_req
    if self.actuator_lag > 0.:
      a_ego = self.a_ego[i] + (a_ego - self.a_ego[i]) * DT_MDL / (self.actuator_lag + DT_MDL)
    v_ego = self.v_ego[i] + a_ego * DT_MDL
    if v_ego <= 0.:
      v_ego = a_ego = 0.
    self.v_ego[i + 1] = v_ego
    self.a_ego[i + 1] = a_ego
    self.x_ego[i + 1] = self.x_ego[i] + v_ego * DT_MDL
    self.a_req[i + 1] = a_req
    self.v_planner[i + 1] = self.planner.v_desired_filter.x

  def evaluate(self):
    """Maneuver.evaluate on the GV70's planner (and LongControl)."""
    from opendbc.car.hyundai.tests.gv70 import car_params
    self.long_control = LongControl(*car_params())
    with mock.patch.object(maneuver, "LongitudinalPlanner", lambda CP, CP_SP, init_v: gv70_planner(self.profile, init_v=init_v)):
      return super().evaluate()
