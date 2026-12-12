#!/usr/bin/env python3
import numpy as np

import openpilot.cereal.messaging as messaging
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc, LongitudinalPlanSource, get_T_FOLLOW
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import T_IDXS as T_IDXS_MPC
from openpilot.selfdrive.controls.lib.drive_helpers import CONTROL_N, get_accel_from_plan, should_stop
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
from openpilot.common.swaglog import cloudlog

from openpilot.sunnypilot.selfdrive.controls.lib.cruise_gain import CruiseGain
from openpilot.sunnypilot.selfdrive.controls.lib.gas_resume import GasResume
from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile

J_CRUISE_VALS = [1.6, 1.2, 0.8, 0.6]
J_CRUISE_BP = [0., 10.0, 25., 40.]
A_CRUISE_MIN = -0.5
A_FORCE_DECEL_MIN = -1.2  # unresponsive driver, soft disable
CONTROL_N_T_IDX = ModelConstants.T_IDXS[:CONTROL_N]

# Below this speed the planner's own speed state may not lag the real speed. Under-delivered small decel requests make the car stay
# faster than the state, so the MPC plans a stop too gently (crawl, short gap).
# Only with openpilot longitudinal control, where the planner state is not reset to v_ego every step.
V_DESIRED_BOUND_SPEED = 15.0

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


def get_cruise_accel(v_cruise, v_ego, a_cruise_prev, a_target_prev, dt, a_min=A_CRUISE_MIN):
  target_accel = np.clip(v_cruise - v_ego, a_min, ACCEL_MAX)
  j_cruise = np.interp(v_ego, J_CRUISE_BP, J_CRUISE_VALS)
  target_accel = float(np.clip(target_accel, min(a_cruise_prev, a_target_prev) - j_cruise * dt, a_cruise_prev + j_cruise * dt))

  return target_accel


class LongitudinalPlanner(LongitudinalPlannerSP):
  def __init__(self, CP, CP_SP, init_v=0.0, init_a=0.0, dt=DT_MDL, profile: DriverProfile = DEFAULT_PROFILE, wait_for_green: bool = False):
    self.CP = CP
    self.mpc = LongitudinalMpc(dt=dt)
    LongitudinalPlannerSP.__init__(self, self.CP, CP_SP, self.mpc, profile, wait_for_green)
    self.fcw = False
    self.dt = dt
    self.cruise_gain = CruiseGain()
    self.curve_speed = CurveSpeed(dt)
    self.gas_resume = GasResume(dt, profile.gas_resume)
    self.soft_stop = profile.soft_stop

    self.v_desired_filter = FirstOrderFilter(init_v, 2.0, self.dt)
    self.a_cruise = init_a
    self.output_a_target = init_a
    self.output_should_stop = False
    self.early_stop = False

    self.v_desired_trajectory = np.zeros(CONTROL_N)
    self.a_desired_trajectory = np.zeros(CONTROL_N)
    self.j_desired_trajectory = np.zeros(CONTROL_N)

  def _bound_v_desired(self, v_ego):
    if self.soft_stop_car and v_ego < V_DESIRED_BOUND_SPEED:
      self.v_desired_filter.x = max(self.v_desired_filter.x, v_ego)

  def _low_speed_decel_gain(self, v_ego):
    # Low-speed decel feed-forward: the car delivers only part of small decel requests, so scale the published decel target by up to
    # DriverProfile.soft_stop.low_speed_decel_gain below low_speed_decel_speed_mps (full gain one m/s below, linear ramp above; 1.0 = off).
    if not self.soft_stop_car:
      return 1.0
    frac = np.clip(self.soft_stop.low_speed_decel_speed_mps - v_ego, 0.0, 1.0)
    return 1.0 + (self.soft_stop.low_speed_decel_gain - 1.0) * float(frac)

  def update(self, sm):
    LongitudinalPlannerSP.update(self, sm)

    v_ego = sm['carState'].vEgo
    personality = sm['selfdriveState'].personality
    v_cruise_kph = min(sm['carState'].vCruise, V_CRUISE_MAX)
    v_cruise = v_cruise_kph * CV.KPH_TO_MS
    a_cruise_min = A_CRUISE_MIN
    if sm['controlsState'].forceDecel:
      v_cruise = 0.0
      a_cruise_min = A_FORCE_DECEL_MIN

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
      self.cruise_gain.reset()
      self.curve_speed.reset()

    # Prevent divergence, smooth in current v_ego
    self.v_desired_filter.x = max(0.0, self.v_desired_filter.update(v_ego))
    self._bound_v_desired(v_ego)

    # No change cost when user is controlling the speed, or when standstill
    prev_accel_constraint = not (reset_state or sm['carState'].standstill)

    # Get new v_cruise and a_target from Smart Cruise Control and Speed Limit Assist
    prev_output_a_target = self.output_a_target  # the cruise law's lower bound, before update_targets reseeds it
    v_cruise, self.output_a_target = LongitudinalPlannerSP.update_targets(self, sm, self.v_desired_filter.x, self.output_a_target, v_cruise)

    self.mpc.set_weights(prev_accel_constraint, personality=personality)
    if self.CP.openpilotLongitudinalControl:
      self.mpc.set_cur_state(self.v_desired_filter.x, self.output_a_target)
      self.mpc.update(sm['modelV2'], sm['radarState'], personality=personality)
    else:
      self.mpc.set_cur_state(v_ego, sm['carState'].aEgo)
      self.mpc.update(None, sm['radarState'], personality=personality)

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
    curve_offset = self.curve_speed.update(sm['modelV2'], sm['vehicleParameters'].roll)
    output_a_target_e2e = sm['modelV2'].action.desiredAcceleration + curve_offset
    output_should_stop_e2e = sm['modelV2'].action.shouldStop

    self.a_cruise = get_cruise_accel(v_cruise, self.v_desired_filter.x, self.a_cruise, prev_output_a_target, self.dt, a_cruise_min)
    cruise_should_stop = should_stop(v_ego, self.a_cruise)

    output_a_target_e2e = self.cruise_gain.update(sm, output_a_target_e2e, curve_offset, v_cruise, self.map_signal_ahead_m(),
                                                  self.map_light_ahead())

    # after a gas override: the cruise-speed candidate coasts down to the set speed, and the MPC (lead) candidate brakes gently unless the lead is
    # urgent (gas_resume.py); the model candidate (stops, lights) is never eased
    cruise_a_target = self.gas_resume.update(sm['carState'].gasPressed, v_ego, v_cruise, self.a_cruise, sm['controlsState'].forceDecel)
    if self.cruise_gain.hold:  # near a mapped light past the comfortable-stop distance: no more speed (cruise_gain.map_hold)
      cruise_a_target, output_a_target_e2e = min(cruise_a_target, 0.0), min(output_a_target_e2e, 0.0)
    if self.wait_for_green is not None:
      self.wait_for_green.map_hold = self.cruise_gain.hold
      self.wait_for_green.even_stop_accel = self.cruise_gain.even_stop.accel
    model_leads = sm['modelV2'].leadsV3 if self.CP.openpilotLongitudinalControl else ()  # what the MPC planned with (mpc.update above)
    output_a_target_mpc = self.gas_resume.ease_lead(output_a_target_mpc, (sm['radarState'].leadOne, sm['radarState'].leadTwo), v_ego,
                                                    get_T_FOLLOW(sm['selfdriveState'].personality), sm['controlsState'].forceDecel,
                                                    model_leads)

    candidates = [(output_a_target_mpc, self.mpc.source, output_should_stop_mpc),
                  (cruise_a_target, LongitudinalPlanSource.cruise, cruise_should_stop),
                  (output_a_target_e2e, LongitudinalPlanSource.e2e, output_should_stop_e2e)]

    output_a_target, self.mpc.source, _ = min(candidates, key=lambda c: c[0])
    self.early_stop = (self.soft_stop_car and not reset_state and
                       early_stop(v_ego, output_a_target, sm['modelV2'], sm['radarState'].leadOne, self.early_stop))
    should_stop_raw = any(should_stop for _, _, should_stop in candidates) or self.early_stop
    # start-on-red guard (wait_for_green.py): at a mapped red with no car ahead the plan stays a stop until green, gas or RES+.
    # One write per frame: the setter is upstream's release debounce (stop_hold.py), a second write would re-latch its held value.
    self.output_should_stop, output_a_target = self.start_on_red_guard(should_stop_raw, output_a_target)
    self.output_a_target = np.clip(output_a_target, ACCEL_MIN, ACCEL_MAX)

    self.v_desired_filter.x = self.v_desired_filter.x + self.dt * (self.output_a_target + a_prev) / 2.0

    if self.output_a_target < 0.0:
      self.output_a_target = max(self.output_a_target * self._low_speed_decel_gain(v_ego), ACCEL_MIN)

  def publish(self, sm, pm):
    plan_send = messaging.new_message('longitudinalPlan')

    plan_send.valid = sm.all_checks()

    longitudinalPlan = plan_send.longitudinalPlan
    longitudinalPlan.modelMonoTime = sm.logMonoTime['modelV2']
    longitudinalPlan.processingDelay = (plan_send.logMonoTime - sm.logMonoTime['modelV2']) / 1e9
    longitudinalPlan.solverExecutionTime = self.mpc.solve_time

    longitudinalPlan.speeds = self.v_desired_trajectory.tolist()
    longitudinalPlan.accels = self.a_desired_trajectory.tolist()
    longitudinalPlan.jerks = self.j_desired_trajectory.tolist()

    longitudinalPlan.hasLead = sm['radarState'].leadOne.present or sm['radarState'].leadTwo.present
    longitudinalPlan.longitudinalPlanSource = self.mpc.source
    longitudinalPlan.fcw = self.fcw

    longitudinalPlan.aTarget = float(self.output_a_target)
    longitudinalPlan.shouldStop = bool(self.output_should_stop)
    longitudinalPlan.allowBrake = True

    pm.send('longitudinalPlan', plan_send)

    self.publish_longitudinal_plan_sp(sm, pm)
