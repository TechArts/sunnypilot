"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP
from openpilot.common.swaglog import cloudlog
from openpilot.common.constants import CV
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.curve_speed import CurveSpeed
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollowAlert
from openpilot.sunnypilot.selfdrive.controls.lib.cruise_gain import CruiseGain
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.gas_resume import GasResume
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import RedLightAlertHelper
from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import OverSpeedAlertHelper
from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import StopCueHelper
from openpilot.sunnypilot.selfdrive.controls.lib.wait_for_green import WaitForGreen
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.soft_stop import V_DESIRED_BOUND_SPEED, early_stop, low_speed_decel_gain
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.controls.lib.stop_hold import StopHold
from openpilot.sunnypilot.selfdrive.controls.lib.stop_sign_stop import DECEL as STOP_SIGN_DECEL, StopSignStop
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource
EventNameSP = custom.OnroadEventSP.EventName
TrafficLightState = custom.TrafficLightSP.State


class NoCurveSpeed:
  def reset(self):
    pass

  def update(self, model, roll) -> float:
    return 0.0


class LongitudinalPlannerSP:
  dt: float
  v_desired_filter: FirstOrderFilter  # LongitudinalPlanner's

  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc, dt: float = DT_MDL, profile: DriverProfile = DEFAULT_PROFILE,
               wait_for_green: bool = False):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver(profile.speed_limit)
    self.scc = SmartCruiseControl()
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper(CP, profile.green_light)
    self.red_light_alert_helper = RedLightAlertHelper(CP.openpilotLongitudinalControl, profile.red_light)
    self.stop_cue_helper = StopCueHelper(CP.openpilotLongitudinalControl, profile)
    self.over_speed_alert_helper = OverSpeedAlertHelper(profile.over_speed, profile.speed_limit)
    # the map lookup (the light / stop sign ahead: the cruise gain's gate and map hold in cruise_gain.py, the stop cue's map half) and the
    # start-on-red guard (it holds only with the profile's wait_for_green.hold; logged either way), plus logged-only fields;
    # plannerd turns it on (it subscribes the services it reads)
    self.wait_for_green = WaitForGreen(config=profile.wait_for_green) if wait_for_green else None
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    # the car's soft-stop calibration (Hyundai SOFT_STOP flag: early stop, low-speed decel gain, v_desired bound, soft_stop.py); other cars
    # keep upstream's
    self.soft_stop_car = bool(CP.openpilotLongitudinalControl and CP.brand == "hyundai" and CP_SP.flags & HyundaiFlagsSP.SOFT_STOP)
    self.soft_stop = profile.soft_stop
    self.early_stop = False
    self.cruise_gain = CruiseGain()
    self.stop_sign_stop = StopSignStop()
    self.gas_resume = GasResume(dt, profile.gas_resume)
    self.follow_alert = SpeedLimitFollowAlert()

    self.output_v_target = 0.
    self.output_a_target = 0.
    self.stop_hold = StopHold()

  # LongitudinalPlanner assigns this every frame: a release shorter than the debounce keeps the stop
  @property
  def output_should_stop(self) -> bool:
    return self.stop_hold.should_stop

  @output_should_stop.setter
  def output_should_stop(self, should_stop: bool) -> None:
    self.stop_hold.update(should_stop)

  def _bound_v_desired(self, v_ego: float) -> None:
    if self.soft_stop_car and v_ego < V_DESIRED_BOUND_SPEED:
      self.v_desired_filter.x = max(self.v_desired_filter.x, v_ego)

  def _low_speed_decel_gain(self, v_ego: float) -> float:
    return low_speed_decel_gain(self.soft_stop, v_ego) if self.soft_stop_car else 1.0

  def update_targets(self, sm: messaging.SubMaster, v_ego: float, a_ego: float, v_cruise: float) -> tuple[float, float]:
    CS = sm['carState']
    v_cruise_cluster_kph = min(CS.vCruiseCluster, V_CRUISE_MAX)
    v_cruise_cluster = v_cruise_cluster_kph * CV.KPH_TO_MS

    long_enabled = sm['carControl'].enabled
    long_override = sm['carControl'].cruiseControl.override

    # Smart Cruise Control
    self.scc.update(sm, long_enabled, long_override, v_ego, a_ego, v_cruise)

    # Speed Limit Resolver
    self.resolver.update(v_ego, sm)

    # Speed Limit Assist
    has_speed_limit = self.resolver.speed_limit_valid or self.resolver.speed_limit_last_valid
    self.sla.update(long_enabled, long_override, v_ego, a_ego, v_cruise_cluster, self.resolver.speed_limit,
                    self.resolver.speed_limit_final_last, has_speed_limit, self.resolver.distance, self.events_sp)

    targets = {
      LongitudinalPlanSource.cruise: (v_cruise, a_ego),
      LongitudinalPlanSource.sccVision: (self.scc.vision.output_v_target, self.scc.vision.output_a_target),
      LongitudinalPlanSource.sccMap: (self.scc.map.output_v_target, self.scc.map.output_a_target),
      LongitudinalPlanSource.speedLimitAssist: (self.sla.output_v_target, self.sla.output_a_target),
    }

    self.source = min(targets, key=lambda k: targets[k][0])
    self.output_v_target, self.output_a_target = targets[self.source]
    return self.output_v_target, self.output_a_target

  def _update_curve_speed(self) -> None:
    # with Smart Cruise Control vision on, curve slowdown is its job, not upstream's e2e curve offset
    scc_curves = self.scc.vision.enabled and self.openpilot_longitudinal
    if scc_curves != isinstance(self.curve_speed, NoCurveSpeed):
      self.curve_speed = NoCurveSpeed() if scc_curves else CurveSpeed(self.dt)

  def update(self, sm: messaging.SubMaster) -> None:
    self._update_curve_speed()

    self.events_sp.clear()
    red = self.red_light_alert_helper
    # the last frame's lookup and light: this frame's needs red.stop_dist
    red.update(sm, self.events_sp, self.map_cue_stop_ahead_m(), self.map_red_light_ahead_m())
    if self.wait_for_green is not None:
      try:
        self.wait_for_green.update(sm, red.stop_dist)
      except Exception:
        self._wait_for_green_failed("update")
    w = self.wait_for_green  # this frame's light at the stop: a green / lead-departure chime waits for a red to go
    if w is not None and w.cross_alert:
      self.events_sp.add(EventNameSP.crossTrafficAlert)
    # at a mapped light a red seen only behind the lead counts: it may be the signal's head over the lead's roof
    light_red = w is not None and (w.light_state == TrafficLightState.red or (w.mapped_light and w.light_red_behind_lead))
    self.e2e_alerts_helper.update(sm, self.events_sp, light_red=light_red, mapped_light=w is not None and w.mapped_light)
    # this frame's lookup, a parking lot's stop sign left out; a flashing red is a stop sign (driver 2027-01-02)
    sign_m = None if w is None else w.map_ahead.cue_sign_ahead_m()
    if w is not None and sign_m is None:
      sign_m = w.flashing_red_ahead_m()
    light_m = w.map_ahead.signal_ahead_m() if w is not None and w.map_ahead.light_ahead() else None
    self.stop_cue_helper.update(sm, self.events_sp, red.stop_dist, red.enabled, sign_m, light_m,
                                w is not None and w.light_state == TrafficLightState.green)
    self.over_speed_alert_helper.update(sm, self.resolver.speed_limit_in_force, self.events_sp, self.resolver.speed_limit_last)
    if self.follow_alert.update(sm['carStateSP'], sm['carControl'].enabled):
      self.events_sp.add(EventNameSP.speedLimitFollowActive)

  def _wait_for_green_failed(self, stage: str) -> None:
    cloudlog.exception(f"wait_for_green: {stage} failed, off for this drive (no map lookup, map hold or guard; the cruise gain runs near lights)")
    self.wait_for_green = None

  def shape_candidates(self, sm: messaging.SubMaster, candidates, reset: bool, v_ego: float, v_cruise: float, curve_offset: float):
    """upstream's (mpc, cruise, e2e) candidates with the cruise gain on the model candidate, the gas-resume easing of the cruise and MPC
    candidates, the map-hold cap and the stop-sign stop (stop_sign_stop.py). Positional, upstream's order."""
    (a_mpc, s_mpc, st_mpc), (a_cruise, s_cruise, st_cruise), (a_e2e, s_e2e, st_e2e) = candidates
    if reset:
      self.cruise_gain.reset()
    a_e2e = self.cruise_gain.update(sm, a_e2e, curve_offset, v_cruise, self.map_signal_ahead_m(), self.map_light_ahead(),
                                    self.wait_for_green is not None and self.wait_for_green.green_ahead)
    # after a gas override: the cruise-speed candidate coasts down to the set speed, and the MPC (lead) candidate brakes gently unless the lead is
    # urgent (gas_resume.py); the model candidate (stops, lights) is never eased
    force_decel = sm['controlsState'].forceDecel
    a_cruise = self.gas_resume.update(sm['carState'].gasPressed, v_ego, v_cruise, a_cruise, force_decel)
    if self.cruise_gain.hold:  # near a mapped light (not read green) past the comfortable-stop distance: no more speed (cruise_gain.map_hold)
      a_cruise, a_e2e = min(a_cruise, 0.0), min(a_e2e, 0.0)
    if self.stop_sign_stop.update(v_ego, self.map_stop_sign_ahead_m()):  # crawling at a mapped stop sign, not stopped yet: finish the stop
      a_cruise, a_e2e = min(a_cruise, -STOP_SIGN_DECEL), min(a_e2e, -STOP_SIGN_DECEL)
    rs = sm['radarState']
    model_leads = sm['modelV2'].leadsV3 if self.openpilot_longitudinal else ()  # what the MPC planned with
    a_mpc = self.gas_resume.ease_lead(a_mpc, (rs.leadOne, rs.leadTwo), v_ego, get_T_FOLLOW(sm['selfdriveState'].personality), force_decel,
                                      model_leads)
    return [(a_mpc, s_mpc, st_mpc), (a_cruise, s_cruise, st_cruise), (a_e2e, s_e2e, st_e2e)]

  def plan_stop(self, sm: messaging.SubMaster, should_stop: bool, a_target: float, reset: bool, v_ego: float) -> tuple[bool, float]:
    """(shouldStop, aTarget) with the early stop and the start-on-red guard; the caller assigns output_should_stop once (its setter is
    upstream's release debounce, stop_hold.py: a second write would re-latch its held value)."""
    self.early_stop = self.soft_stop_car and not reset and early_stop(v_ego, a_target, sm['modelV2'], sm['radarState'].leadOne, self.early_stop)
    return self.start_on_red_guard(should_stop or self.early_stop, a_target)

  def start_on_red_guard(self, should_stop: bool, a_target: float) -> tuple[bool, float]:
    """The plan's (shouldStop, aTarget) with the wait-for-green hold (the start-on-red guard or the stop-sign hold): a stop with no positive
    accel while it holds. The guard's alert shows for the whole hold (the model's go comes 0.4-0.5 s before traffic_lightd's green, so shown
    only when the plan would have gone it flashed at the green); the stop-sign hold's when the plan would have gone. One prompt after the
    profile's prompt_s (the guard's)."""
    w = self.wait_for_green
    if w is None or not w.hold:
      return should_stop, a_target
    if w.guard_hold:
      self.events_sp.add(EventNameSP.waitForGreenHold)
    elif not should_stop:
      self.events_sp.add(EventNameSP.crossTrafficHold)
    if w.hold_prompt:
      self.events_sp.add(EventNameSP.waitForGreenPrompt)
    return True, min(a_target, 0.0)

  def map_signal_ahead_m(self) -> float | None:
    """m to a mapped light or stop sign ahead (the wait-for-green map lookup), None without one or without the lookup."""
    return None if self.wait_for_green is None else self.wait_for_green.map_ahead.signal_ahead_m()

  def map_light_ahead(self) -> bool:
    """The signal map_signal_ahead_m gives is a light (not a stop sign)."""
    return self.wait_for_green is not None and self.wait_for_green.map_ahead.light_ahead()

  def map_stop_sign_ahead_m(self) -> float | None:
    """m to a mapped stop sign ahead on a stopping approach, None without one or without the lookup."""
    return None if self.wait_for_green is None else self.wait_for_green.map_ahead.stop_sign_ahead_m()

  def map_cue_stop_ahead_m(self) -> float | None:
    """map_stop_sign_ahead_m, or m to a mapped light ahead that flashes red (WaitForGreen.flashing_red_ahead_m): the stops the stop-sign cue
    takes, so a model stop there is not the red cue's. Cues only: the stop-sign hold and stop (stop_sign_stop.py) take mapped signs alone."""
    if self.wait_for_green is None:
      return None
    sign_m = self.wait_for_green.map_ahead.stop_sign_ahead_m()
    return sign_m if sign_m is not None else self.wait_for_green.flashing_red_ahead_m()

  def map_red_light_ahead_m(self) -> float | None:
    """m to the mapped light ahead while traffic_lightd reads it red on the approach, None without one or without the lookup."""
    return None if self.wait_for_green is None else self.wait_for_green.red_light_ahead_m()

  def publish_longitudinal_plan_sp(self, sm: messaging.SubMaster, pm: messaging.PubMaster) -> None:
    plan_sp_send = messaging.new_message('longitudinalPlanSP')

    plan_sp_send.valid = sm.all_checks(service_list=['carState', 'controlsState'])

    longitudinalPlanSP = plan_sp_send.longitudinalPlanSP
    longitudinalPlanSP.longitudinalPlanSource = self.source
    longitudinalPlanSP.vTarget = float(self.output_v_target)
    longitudinalPlanSP.aTarget = float(self.output_a_target)
    longitudinalPlanSP.events = self.events_sp.to_msg()

    # Smart Cruise Control
    smartCruiseControl = longitudinalPlanSP.smartCruiseControl
    # Vision Control
    sccVision = smartCruiseControl.vision
    sccVision.state = self.scc.vision.state
    sccVision.vTarget = float(self.scc.vision.output_v_target)
    sccVision.aTarget = float(self.scc.vision.output_a_target)
    sccVision.currentLateralAccel = float(self.scc.vision.current_lat_acc)
    sccVision.maxPredictedLateralAccel = float(self.scc.vision.max_pred_lat_acc)
    sccVision.enabled = self.scc.vision.is_enabled
    sccVision.active = self.scc.vision.is_active
    # Map Control
    sccMap = smartCruiseControl.map
    sccMap.state = self.scc.map.state
    sccMap.vTarget = float(self.scc.map.output_v_target)
    sccMap.aTarget = float(self.scc.map.output_a_target)
    sccMap.enabled = self.scc.map.is_enabled
    sccMap.active = self.scc.map.is_active

    # Speed Limit
    speedLimit = longitudinalPlanSP.speedLimit
    resolver = speedLimit.resolver
    resolver.speedLimit = float(self.resolver.speed_limit)
    resolver.speedLimitLast = float(self.resolver.speed_limit_last)
    resolver.speedLimitFinal = float(self.resolver.speed_limit_final)
    resolver.speedLimitFinalLast = float(self.resolver.speed_limit_final_last)
    resolver.speedLimitValid = self.resolver.speed_limit_valid
    resolver.speedLimitLastValid = self.resolver.speed_limit_last_valid
    resolver.speedLimitOffset = float(self.resolver.speed_limit_offset)
    resolver.distToSpeedLimit = float(self.resolver.distance)
    resolver.source = self.resolver.source
    assist = speedLimit.assist
    assist.state = self.sla.state
    assist.enabled = self.sla.is_enabled
    assist.active = self.sla.is_active
    assist.vTarget = float(self.sla.output_v_target)
    assist.aTarget = float(self.sla.output_a_target)

    # E2E Alerts
    e2eAlerts = longitudinalPlanSP.e2eAlerts
    e2eAlerts.greenLightAlert = self.e2e_alerts_helper.green_light_alert
    e2eAlerts.leadDepartAlert = self.e2e_alerts_helper.lead_depart_alert
    e2eAlerts.redLightAlert = self.red_light_alert_helper.red_light_alert
    if self.wait_for_green is not None:
      try:
        self.wait_for_green.fill(longitudinalPlanSP.waitForGreen)
      except Exception:
        self._wait_for_green_failed("fill")
      else:
        longitudinalPlanSP.waitForGreen.mapHold = self.cruise_gain.hold
        longitudinalPlanSP.waitForGreen.evenStopAccel = float(self.cruise_gain.even_stop.accel)
        longitudinalPlanSP.waitForGreen.greenLift = self.cruise_gain.green_lift

    pm.send('longitudinalPlanSP', plan_sp_send)
