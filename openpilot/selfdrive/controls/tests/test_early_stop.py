import unittest
from types import SimpleNamespace

import numpy as np

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import early_stop
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.harness import fill_model_leads, gv70_planner, planner_sm, radar_lead

T = np.array(ModelConstants.T_IDXS)


def stop_plan(v0, dist, accel=None):
  """modelV2 planning a stop `dist` m ahead from v0 at constant decel (the crawl: ~0.8 m/s, stop 1-1.5 m ahead)."""
  b = v0 ** 2 / (2 * dist)
  v = np.maximum(v0 - b * T, 0.0)
  t_stop = v0 / b
  x = np.where(T < t_stop, v0 * T - b * T ** 2 / 2, dist)
  return _model(x, v, -b if accel is None else accel)


def go_plan(v0, accel=0.5):
  """modelV2 planning to pull away (green light / lead leaving)."""
  return _model(v0 * T + accel * T ** 2 / 2, v0 + accel * T, accel)


def gate_plan(v_2s, x_4s, desired_accel=-0.3, v0=0.8, v_4s=None):
  """modelV2 with exactly the speed 2 s ahead and the position 4 s ahead the rule reads (synthetic, for the gate edges)."""
  v_4s = v_2s if v_4s is None else v_4s
  v = np.interp(T, [0.0, 2.0, 4.0, 10.0], [v0, v_2s, v_4s, v_4s])
  x = np.interp(T, [0.0, 4.0, 10.0], [0.0, x_4s, x_4s + 6 * v_2s])
  return _model(x, v, desired_accel)


def _model(x, v, desired_accel):
  model = messaging.new_message('modelV2').modelV2
  model.position.x = [float(p) for p in x]
  model.position.t = [float(t) for t in T]
  model.velocity.x = [float(p) for p in v]
  model.acceleration.x = [0.0] * len(T)
  model.action.desiredAcceleration = float(desired_accel)
  fill_model_leads(model)
  return model


def lead(present=False, v_lead=0.0, d_rel=6.0):
  return radar_lead(d_rel, v_lead, present=present)


class TestEarlyStopRule(unittest.TestCase):
  def test_crawl_plan_stops(self):
    assert early_stop(0.8, -0.35, stop_plan(0.8, 1.0), lead())

  def test_stopped_lead_still_stops(self):
    assert early_stop(0.8, -0.35, stop_plan(0.8, 1.0), lead(True, -0.1))

  def test_not_at_or_above_1_mps(self):
    assert not early_stop(1.0, -0.6, stop_plan(1.0, 1.2), lead())
    assert not early_stop(1.5, -0.8, stop_plan(1.5, 1.5), lead())

  def test_not_behind_lead_pulling_away(self):
    assert not early_stop(0.8, -0.35, stop_plan(0.8, 1.0), lead(True, 0.6))
    assert not early_stop(0.8, -0.35, stop_plan(0.8, 1.0), lead(True, 2.0))

  def test_lead_gate_distance_and_hold(self):
    plan = stop_plan(0.8, 1.0)
    # a car that cleared the intersection before the red, far ahead: not a reason to keep crawling
    assert early_stop(0.8, -0.35, plan, lead(True, 2.0, 20.0))
    assert not early_stop(0.8, -0.35, plan, lead(True, 2.0, 12.0))
    # creeping lead: enters below 0.3 m/s, a latched stop holds to 0.5 m/s, then lets go
    assert early_stop(0.8, -0.35, plan, lead(True, 0.25))
    assert not early_stop(0.8, -0.35, plan, lead(True, 0.4))
    assert early_stop(0.8, -0.35, plan, lead(True, 0.4), active=True)
    assert not early_stop(0.8, -0.35, plan, lead(True, 0.5), active=True)

  def test_not_when_model_plans_to_go(self):
    # green light / launch: the model plans to pull away, the planner may still ask a little decel for a moment
    assert not early_stop(0.8, -0.1, go_plan(0.8), lead())
    assert not early_stop(0.5, -0.1, go_plan(0.5, 1.0), lead())

  def test_not_when_planner_or_model_accelerates(self):
    assert not early_stop(0.8, 0.1, stop_plan(0.8, 1.0), lead())
    assert not early_stop(0.8, -0.35, stop_plan(0.8, 1.0, accel=0.05), lead())

  def test_not_for_a_far_stop(self):
    # stop point 6 m ahead: still well before the line, keep pid
    assert not early_stop(0.9, -0.2, stop_plan(0.9, 6.0), lead())

  def test_distance_gate(self):
    # nearly stopped 2 s ahead, so only the 4 s position decides: 3 m to enter, 5 m to hold
    assert early_stop(0.8, -0.3, gate_plan(0.1, 2.9), lead())
    assert not early_stop(0.8, -0.3, gate_plan(0.1, 3.5), lead())
    assert early_stop(0.8, -0.3, gate_plan(0.1, 3.5), lead(), active=True)
    assert not early_stop(0.8, -0.3, gate_plan(0.1, 5.5), lead(), active=True)
    assert not early_stop(0.8, -0.3, gate_plan(0.1, 5.5), lead())

  def test_plan_speed_gate(self):
    assert early_stop(0.8, -0.3, gate_plan(0.15, 1.0), lead())
    assert not early_stop(0.8, -0.3, gate_plan(0.3, 1.0), lead())
    assert early_stop(0.8, -0.3, gate_plan(0.3, 1.0), lead(), active=True)
    # stopped only 4 s ahead: the 2 s point is what counts
    assert not early_stop(0.8, -0.3, gate_plan(0.4, 1.5, v_4s=0.0), lead())
    # green light: the plan already goes (0.6 m/s 2 s ahead) while the lagging action still asks -0.1
    assert not early_stop(0.8, -0.1, gate_plan(0.6, 1.5, desired_accel=-0.1), lead(), active=True)

  def test_hold_band(self):
    # the plan wobbles to a softer stop (0.46 m/s 2 s ahead): not enough to enter, but holds an early stop already in progress
    model = stop_plan(0.55, 3.5)
    assert not early_stop(0.55, -0.3, model, lead(), active=False)
    assert early_stop(0.55, -0.3, model, lead(), active=True)
    # a plan to go releases it even when active
    assert not early_stop(0.55, -0.1, go_plan(0.55), lead(), active=True)

  def test_no_plan(self):
    model = messaging.new_message('modelV2').modelV2
    model.action.desiredAcceleration = -0.4
    assert not early_stop(0.8, -0.4, model, lead())


def _planner(car):
  if car == 'gv70':
    return gv70_planner(init_v=1.0)
  CP = HondaInterface.get_non_essential_params(HONDA.HONDA_CIVIC)
  CP_SP = HondaInterface.get_non_essential_params_sp(CP, HONDA.HONDA_CIVIC)
  CP.openpilotLongitudinalControl = True
  return LongitudinalPlanner(CP, CP_SP, init_v=1.0)


def _step(planner, v_ego, model, ld=None, a_ego=-0.2, long_control_state=LongCtrlState.pid):
  radar = messaging.new_message('radarState').radarState
  radar.leadOne = ld if ld is not None else lead()
  radar.leadTwo = lead()
  cs = messaging.new_message('carState').carState
  cs.vEgo = float(v_ego)
  cs.aEgo = float(a_ego)
  cs.vCruise = 50.0
  controls = messaging.new_message('controlsState').controlsState
  controls.longControlState = long_control_state
  planner.update(planner_sm(radarState=radar, carState=cs, controlsState=controls, modelV2=model))
  return planner.output_should_stop


class TestEarlyStopPlanner(unittest.TestCase):
  def test_gv70_enters_stopping_on_crawl(self):
    planner = _planner('gv70')
    assert _step(planner, 0.8, stop_plan(0.8, 1.0))
    assert planner.output_a_target < 0.0

  def test_other_cars_keep_upstream(self):
    assert not _step(_planner('honda'), 0.8, stop_plan(0.8, 1.0))

  def test_gv70_guards(self):
    assert not _step(_planner('gv70'), 1.2, stop_plan(1.2, 1.5))
    assert not _step(_planner('gv70'), 0.8, go_plan(0.8))
    assert not _step(_planner('gv70'), 0.8, stop_plan(0.8, 1.0), lead(True, 1.0, 4.0))

  def test_gv70_holds_then_releases(self):
    planner = _planner('gv70')
    assert _step(planner, 0.8, stop_plan(0.8, 1.0))
    assert _step(planner, 0.55, stop_plan(0.55, 3.5))       # wobble inside the hold band
    assert _step(planner, 0.55, go_plan(0.55))              # the model plans to go: upstream's release debounce holds one frame
    assert not _step(planner, 0.55, go_plan(0.55))          # released on the second go frame (0.05 s later)
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5))   # released: the softer stop alone does not re-enter

  def test_gv70_latch_clears_when_long_control_off(self):
    # gas override or disengage after the rule fired: longControlState off resets the planner and drops the latch
    planner = _planner('gv70')
    assert _step(planner, 0.8, stop_plan(0.8, 1.0))
    assert _step(planner, 0.55, stop_plan(0.55, 3.5), long_control_state=LongCtrlState.off)  # debounce: shouldStop one frame longer
    assert not planner.early_stop
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5), long_control_state=LongCtrlState.off)
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5))   # back in pid: the hold band alone does not re-enter

  def test_gv70_guard_call_site(self):
    # the planner feeds this frame's raw plan through the start-on-red guard and writes the result once
    from openpilot.cereal import custom

    class Guard:
      hold = guard_hold = hold_prompt = mapped_light = cross_alert = green_ahead = False
      light_state = custom.TrafficLightSP.State.none
      map_ahead = SimpleNamespace(stop_sign_ahead_m=lambda: None, cue_sign_ahead_m=lambda: None, signal_ahead_m=lambda: None,
                                  light_ahead=lambda: False)
      def update(self, sm, stop_dist): pass
      def red_light_ahead_m(self): return None
      def flashing_red_ahead_m(self): return None

    for hold in (True, False):
      planner = _planner('gv70')
      planner.wait_for_green = Guard()
      assert _step(planner, 0.8, stop_plan(0.8, 1.0))
      planner.wait_for_green.hold = planner.wait_for_green.guard_hold = hold
      assert _step(planner, 0.55, go_plan(0.55))
      if hold:
        assert custom.OnroadEventSP.EventName.waitForGreenHold in planner.events_sp.names
        assert planner.output_a_target <= 0.0
        assert _step(planner, 0.55, go_plan(0.55))
      else:
        assert not _step(planner, 0.55, go_plan(0.55))
