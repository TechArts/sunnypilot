"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The GV70 soft-stop calibration of the longitudinal planner (Hyundai SOFT_STOP flag, LongitudinalPlannerSP.soft_stop_car): the early stop,
the v_desired bound and the low-speed decel gain. Other cars keep upstream's planner.
"""
import numpy as np

from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.driver_profile import SoftStop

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


def low_speed_decel_gain(cfg: SoftStop, v_ego: float) -> float:
  # Low-speed decel feed-forward: the car delivers only part of small decel requests, so scale the published decel target by up to
  # DriverProfile.soft_stop.low_speed_decel_gain below low_speed_decel_speed_mps (full gain one m/s below, linear ramp above; 1.0 = off).
  frac = np.clip(cfg.low_speed_decel_speed_mps - v_ego, 0.0, 1.0)
  return 1.0 + (cfg.low_speed_decel_gain - 1.0) * float(frac)
