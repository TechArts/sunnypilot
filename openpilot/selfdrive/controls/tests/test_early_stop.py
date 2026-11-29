import numpy as np
import pytest

from opendbc.car.honda.interface import CarInterface as HondaInterface
from opendbc.car.honda.values import CAR as HONDA
from opendbc.car.hyundai.interface import CarInterface as HyundaiInterface
from opendbc.car.hyundai.values import CAR as HYUNDAI
from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import (LongitudinalPlanner, early_stop, EARLY_STOP_SPEED, EARLY_STOP_LEAD_DIST,
                                                                   EARLY_STOP_HOLD_LEAD_SPEED)
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.test.longitudinal_maneuvers.plant import _PlantSM
from openpilot.selfdrive.test.gv70_fixtures import fixtures, replays
from openpilot.selfdrive.test.gv70_fixtures.testing import events, near, needs_fixtures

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
  model.velocity.x = [float(p) for p in v]
  model.acceleration.x = [0.0] * len(T)
  model.action.desiredAcceleration = float(desired_accel)
  return model


def lead(present=False, v_lead=0.0, d_rel=6.0):
  ld = log.RadarState.LeadData.new_message()
  ld.present = present
  ld.vLead = ld.vLeadK = float(v_lead)
  ld.dRel = float(d_rel)
  ld.modelProb = 1.0 if present else 0.0
  ld.aLeadTau = 1.5
  ld.radar = True
  return ld


class TestEarlyStopRule:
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
    CP = HyundaiInterface.get_non_essential_params(HYUNDAI.GENESIS_GV70_2ND_GEN)
    CP_SP = HyundaiInterface.get_non_essential_params_sp(CP, HYUNDAI.GENESIS_GV70_2ND_GEN)
  else:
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
  sm = _PlantSM({'radarState': radar, 'carState': cs,
                 'carControl': messaging.new_message('carControl').carControl,
                 'controlsState': controls,
                 'selfdriveState': messaging.new_message('selfdriveState').selfdriveState,
                 'modelV2': model,
                 'carStateSP': messaging.new_message('carStateSP').carStateSP,
                 'liveMapDataSP': messaging.new_message('liveMapDataSP').liveMapDataSP,
                 'gpsLocation': messaging.new_message('gpsLocation').gpsLocation})
  planner.update(sm)
  return planner.output_should_stop


class TestEarlyStopPlanner:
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
    assert not _step(planner, 0.55, go_plan(0.55))          # the model plans to go
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5))   # released: the softer stop alone does not re-enter

  def test_gv70_latch_clears_when_long_control_off(self):
    # gas override or disengage after the rule fired: longControlState off resets the planner and drops the latch
    planner = _planner('gv70')
    assert _step(planner, 0.8, stop_plan(0.8, 1.0))
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5), long_control_state=LongCtrlState.off)
    assert not planner.early_stop
    assert not _step(planner, 0.55, stop_plan(0.55, 3.5))   # back in pid: the hold band alone does not re-enter


CRAWLS = ["crawl_ae_0425", "crawl_af_0638", "crawl_29_0256", "relaunch_63_2538", "relaunch_66_0329", "relaunch_66_0215", "earlystop_b2_1757",
          "earlystop_b2_2404", "earlystop_b3_0444", "earlystop_b3_0521"]
LAUNCHES = ["launch1", "launch2", "launch3", "launch_4a_0551", "launch_66_0707", "launch_7d_1944", "launch_7d_2048", "launch_7d_2153",
            "gasrelease_91_2803"]


def latched_intervals(name):
  """[(fire t, release t or inf)] of the replayed early stop."""
  out = []
  for t, rest in events(replays.REPLAYS["early_stop"](name)):
    if rest.startswith("fires"):
      out.append([t, float("inf")])
    elif out:
      out[-1][1] = t
  return out


@needs_fixtures
class TestEarlyStopRecorded:
  """early_stop() open loop on the recorded stops (research/test-fixtures-and-tests-2026-11-28.md test 4): the recorded vEgo, aTarget, modelV2
  and lead per longitudinalPlan, latched while longActive. The synthetic tests above use a model that always plans >= v + 0.5 to go."""

  @pytest.mark.parametrize("name", CRAWLS)
  def test_enters_stopping_on_every_crawl(self, name):
    ev = events(replays.REPLAYS["early_stop"](name))
    assert ev and ev[0][1].startswith("fires") and float(ev[0][1].split()[-1]) <= EARLY_STOP_SPEED

  def test_crawl_past_the_line(self):
    # ae 4:32: crawled 2.4-4 s at 0.4-0.7 m/s past the line at a red before should_stop's 0.3 m/s (8402665f2)
    lines = replays.REPLAYS["early_stop"]("crawl_ae_0425")
    assert near(lines, "4:32.6", "fires v 1.00") and near(lines, "4:35.3", "long off")

  def test_green_during_a_crawl_releases(self):
    # a6 2:33.1: the light turned green during the crawl; the model's plan jumps to go (2.4 m/s at 2 s), the hold releases at 0.60 m/s
    assert replays.REPLAYS["early_stop"]("cue_a6_0227") == ["2:31.98 fires v 0.97", "2:33.08 releases v 0.60"]

  def test_creeping_lead_releases(self):
    # b3 5:19.9: the lead 6 m ahead creeps at 0.1-0.25 m/s (under the lead gate); the model follows it, its 2 s speed passes the hold's 0.5
    assert replays.REPLAYS["early_stop"]("earlystop_b3_0521") == ["5:19.57 fires v 0.65", "5:19.89 releases v 0.58"]

  @pytest.mark.parametrize("name", LAUNCHES)
  def test_never_holds_a_launch_behind_a_lead_that_drives_off(self, name):
    # a stop before a launch may latch, and so may a launch into a lead that is still stopped (7d 19:48.0: the car pulled up at 1.3 m/s^2 to
    # a lead 4.5 m ahead at 0.0-0.2 m/s while the model planned the stop). Once the close lead moves at the hold's lead speed, never held.
    held = latched_intervals(name)
    for t, w, m in fixtures.events(name):
      lead = m.leadOne if w == "radarState" else None
      if lead is not None and lead.present and lead.dRel < EARLY_STOP_LEAD_DIST and lead.vLead >= EARLY_STOP_HOLD_LEAD_SPEED:
        # one planner frame for the gate to see this radar frame
        assert not any(a <= t - 0.1 and t < b for a, b in held), f"{name}: held at {fixtures.fmt(t)}, lead {lead.dRel:.1f} m at {lead.vLead:.2f}"
