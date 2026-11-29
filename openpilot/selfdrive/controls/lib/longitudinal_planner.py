#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.gas_resume import GasResume
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# Below this speed the planner's own speed state may not lag the real speed by more than the margin. Under-delivered
# small decel requests make the car stay faster than the state, so the MPC plans a stop too gently (crawl, short gap).
# Only with openpilot longitudinal control, where the planner state is not reset to v_ego every step.
V_DESIRED_BOUND_SPEED = 15.0
V_DESIRED_BOUND_MARGIN = 0.0

# GV70 early stop: below 1 m/s the car delivers about 0.6 of the small decel asks and the model's stop point moves ahead with the car, so
# stops crawled 2.4-4 s at 0.4-0.7 m/s (past the line at a red) before should_stop's 0.3 m/s. Enter stopping below EARLY_STOP_SPEED once
# the model's near plan is a stop: its speed EARLY_STOP_PLAN_T ahead below EARLY_STOP_PLAN_SPEED, its position EARLY_STOP_DIST_T ahead
# within EARLY_STOP_DIST, both the planner and the model asking to slow, and no lead within EARLY_STOP_LEAD_DIST moving at
# EARLY_STOP_LEAD_SPEED or more. Once in, the bounds widen to the HOLD values so a stop the model or the lead's speed wobbles on does not
# drop back to pid; a plan to go (green, lead leaving) still releases it. The car's tuning controller keeps the stopping brake request
# until standstill on the GV70 (opendbc LongitudinalController.brake_until_standstill), since this enters stopping while still rolling.
EARLY_STOP_SPEED = 1.0
EARLY_STOP_PLAN_T = 2.0
EARLY_STOP_PLAN_SPEED = 0.2
EARLY_STOP_HOLD_PLAN_SPEED = 0.5
EARLY_STOP_DIST_T = 4.0
EARLY_STOP_DIST = 3.0
EARLY_STOP_HOLD_DIST = 5.0
EARLY_STOP_LEAD_DIST = 15.0
EARLY_STOP_LEAD_SPEED = 0.3
EARLY_STOP_HOLD_LEAD_SPEED = 0.5


def early_stop(v_ego, a_target, model, lead, active=False) -> bool:
  if v_ego >= EARLY_STOP_SPEED or a_target >= 0.0 or model.action.desiredAcceleration >= 0.0:
    return False
  if len(model.velocity.x) != len(ModelConstants.T_IDXS) or len(model.position.x) != len(ModelConstants.T_IDXS):
    return False
  lead_speed, plan_speed, dist = ((EARLY_STOP_HOLD_LEAD_SPEED, EARLY_STOP_HOLD_PLAN_SPEED, EARLY_STOP_HOLD_DIST) if active else
                                  (EARLY_STOP_LEAD_SPEED, EARLY_STOP_PLAN_SPEED, EARLY_STOP_DIST))
  if lead.present and lead.dRel < EARLY_STOP_LEAD_DIST and lead.vLead >= lead_speed:
    return False
  return bool(np.interp(EARLY_STOP_PLAN_T, ModelConstants.T_IDXS, model.velocity.x) < plan_speed and
              np.interp(EARLY_STOP_DIST_T, ModelConstants.T_IDXS, model.position.x) < dist)


# GV70 launch hold: from a stop, the model's plan can flip to "go" while the light is still red. Two logged cases, no car ahead: route 66
# 3:36.6 (old build, video: red the whole time) and bf 28:41.7 (2026-11-29, Pop v2: the car rolled, the driver braked at 4 mph). In both
# the rest of the model's output did not back the plan:
# - its driver prediction (meta.disengagePredictions gasPressProbs / brakePressProbs index 0: the chance a driver would be pressing the gas /
#   the brake now): bf stayed at gas 0.11-0.22 / brake 0.55-0.64 until the car had rolled (66 agreed: gas 0.69 / brake 0.13);
# - its lead hypothesis (leadsV3[0], whatever its prob), the traffic ahead: under 1 m/s in both, where at greens it moves at 2.6-5 m/s.
# At the 14 logged no-lead starts the driver let run (routes 48-c0, three models) both agreed within 0.24-0.79 s of the plan's go with the
# car still at a standstill on 13; on c0 28:12.7 the traffic gate never did before the driver's own gas at +0.74 s. So a stop is only left
# once both agree. A radar lead within LAUNCH_LEAD_DIST pulling away at LAUNCH_LEAD_SPEED is a go of its own (the MPC follows it), but only
# after LAUNCH_CONFIRM_TIME in a row: at a standstill radard takes the closest radar track without the model's confirmation, and one noisy
# frame of a stationary target must not end the hold (it never latches again). The model's agreement is not debounced: its margins at the
# logged reds are wide, and at greens it wavers around the gates while the car pulls away (b2 18:18). The driver's gas press overrides at
# once (long control off). Study: the driver's notes, tools/analysis/oneoff/launch_confidence.py.
LAUNCH_SPEED = 0.3
LAUNCH_GAS_PROB = 0.4
LAUNCH_BRAKE_PROB = 0.3
LAUNCH_AHEAD_SPEED = 2.0
LAUNCH_LEAD_DIST = 15.0
LAUNCH_LEAD_SPEED = 0.5
LAUNCH_CONFIRM_TIME = 0.3


def model_agrees_to_go(model) -> bool:
  """The rest of the model backs its plan's start: a driver would be pressing the gas, not the brake, and the traffic ahead moves.
  A model without these outputs keeps the plain plan."""
  pred = model.meta.disengagePredictions
  if not len(pred.gasPressProbs) or not len(pred.brakePressProbs) or not len(model.leadsV3) or not len(model.leadsV3[0].v):
    return True
  return bool(pred.gasPressProbs[0] >= LAUNCH_GAS_PROB and pred.brakePressProbs[0] <= LAUNCH_BRAKE_PROB and
              model.leadsV3[0].v[0] >= LAUNCH_AHEAD_SPEED)


def lead_pulling_away(lead) -> bool:
  return bool(lead.present and lead.dRel < LAUNCH_LEAD_DIST and lead.vLead >= LAUNCH_LEAD_SPEED)


def launch_hold(v_ego, model, lead) -> bool:
  """True while a start from a stop waits for the rest of the model, or a lead pulling away, to back its plan to go (one frame)."""
  return v_ego < LAUNCH_SPEED and not lead_pulling_away(lead) and not model_agrees_to_go(model)


class LaunchHold:
  """launch_hold() over time: the model's agreement releases at once, a lead pulling away after LAUNCH_CONFIRM_TIME in a row. Only
  extends a stop that was already held (stopped_before: the previous output shouldStop), so once released it does not latch again."""

  def __init__(self, dt):
    self.dt = dt
    self.active = False
    self.lead_t = 0.0

  def update(self, stopped_before, stop_now, v_ego, model, lead) -> bool:
    if not stopped_before or stop_now or v_ego >= LAUNCH_SPEED or model_agrees_to_go(model):
      self.lead_t = 0.0
      self.active = False
      return False
    self.lead_t = self.lead_t + self.dt if lead_pulling_away(lead) else 0.0
    self.active = self.lead_t < LAUNCH_CONFIRM_TIME - 1e-6
    return self.active


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, dt):
  target_accel = np.clip(v_cruise - v_ego, A_CRUISE_MIN, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, a_cruise_prev - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL, profile: DriverProfile = DEFAULT_PROFILE):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc, profile)
    self.fcw = False
    self.dt = dt
    self.accel_boost = AccelBoost()
    self.gas_resume = GasResume(dt, profile.gas_resume)
    self.soft_stop = profile.soft_stop

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self.early_stop = False
    self.launch = LaunchHold(dt)
    self.launch_hold = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _soft_stop_fix(self) -> bool:
    return self.soft_stop_car

  def _bound_v_desired(self, v_ego):
    if self._soft_stop_fix() and v_ego < V_DESIRED_BOUND_SPEED:
      self.v_desired_filter.x = max(self.v_desired_filter.x, v_ego - V_DESIRED_BOUND_MARGIN)

  def _low_speed_decel_gain(self, v_ego):
    # Low-speed decel feed-forward: the car delivers only part of small decel requests, so scale the published decel target by up to
    # DriverProfile.soft_stop.low_speed_decel_gain below low_speed_decel_speed_mps (full gain one m/s below, linear ramp above; 1.0 = off).
    if not self._soft_stop_fix():
      return 1.0
    frac = np.clip((self.soft_stop.low_speed_decel_speed_mps - v_ego) / 1.0, 0.0, 1.0)
    return 1.0 + (self.soft_stop.low_speed_decel_gain - 1.0) * float(frac)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0

    long_control_off = sm['controlsState'].longControlState == LongCtrlState.off

    # Reset current state when not engaged, or user is controlling the speed
    reset_state = long_control_off if self.CP.openpilotLongitudinalControl else not sm['selfdriveState'].enabled
    # PCM cruise speed may be updated a few cycles later, check if initialized
    v_cruise_initialized = sm['carState'].vCruise != V_CRUISE_UNSET
    reset_state = reset_state or not v_cruise_initialized

    if reset_state:
      self.v_desired_filter.x = v_ego
      self.output_a_target = np.clip(sm['carState'].aEgo, ACCEL_MIN, ACCEL_MAX)
      self.a_cruise = self.output_a_target

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    self._bound_v_desired(v_ego)

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=sm['selfdriveState'].personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
    self.mpc.update(sm['radarState'], personality=sm['selfdriveState'].personality)

    self.v_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.v_solution)
    self.a_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC, self.mpc.a_solution)
    self.j_desired_trajectory = np.interp(CONTROL_N_T_IDX, T_IDXS_MPC[:-1], self.mpc.j_solution)

    # TODO counter is only needed because radar is glitchy, remove once radar is gone
    self.fcw = self.mpc.crash_cnt > 2 and not sm['carState'].standstill
    if self.fcw:
      cloudlog.info("FCW triggered")

    # Save starting point for next iteration
    a_prev = self.output_a_target

    action_t =  self.CP.longitudinalActuatorDelay + DT_MDL
    output_a_target_mpc = get_accel_from_plan(self.v_desired_trajectory, self.a_desired_trajectory, CONTROL_N_T_IDX,
                                              action_t=action_t)
    output_should_stop_mpc = should_stop(v_ego, output_a_target_mpc)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, v_ego, self.a_cruise, self.dt)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.accel_boost.update(sm, output_a_target_e2e, output_a_target_mpc, self.a_cruise)

    # after a gas override: the cruise-speed candidate coasts down to the set speed, and the MPC (lead) candidate brakes gently unless the lead is
    # urgent (gas_resume.py); the model candidate (stops, lights) is never eased
    cruise_a_target = self.gas_resume.update(sm['carState'].gasPressed, v_ego, v_cruise, self.a_cruise, sm['controlsState'].forceDecel)
    output_a_target_mpc = self.gas_resume.ease_lead(output_a_target_mpc, (sm['radarState'].leadOne, sm['radarState'].leadTwo), v_ego,
                                                    get_T_FOLLOW(sm['selfdriveState'].personality), sm['controlsState'].forceDecel)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (cruise_a_target, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.early_stop = (self._soft_stop_fix() and not reset_state and
                       early_stop(v_ego, output_a_target, sm['modelV2'], sm['radarState'].leadOne, self.early_stop))
    should_stop_now = any(should_stop for _, _, should_stop in candidates) or self.early_stop
    held = self.launch_hold
    self.launch_hold = self.launch.update(self._soft_stop_fix() and not reset_state and self.output_should_stop, should_stop_now, v_ego,
                                          sm['modelV2'], sm['radarState'].leadOne)
    if self.launch_hold != held:
      cloudlog.info(f"launch hold {'on' if self.launch_hold else 'off'} v_ego {v_ego:.2f}")
    self.output_should_stop = should_stop_now or self.launch_hold
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, 0.0 if self.launch_hold else ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

    if self.output_a_target < 0.0:
      self.output_a_target = max(self.output_a_target * self._low_speed_decel_gain(v_ego), ACCEL_MIN)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime / 1e9) - sm.logMonoTime['modelV2']
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.accelBoost = float(self.accel_boost.total_boost)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
