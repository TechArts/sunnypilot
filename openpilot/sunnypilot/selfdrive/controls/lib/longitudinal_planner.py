"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import V_CRUISE_MAX
from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
from openpilot.sunnypilot.selfdrive.controls.lib.accel_boost import AccelBoostSP
from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import RedLightAlertHelper
from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import OverSpeedAlertHelper
from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import StopCueHelper
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control.smart_cruise_control import SmartCruiseControl
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_assist import SpeedLimitAssist
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import SpeedLimitResolver
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
from openpilot.sunnypilot.models.helpers import get_active_bundle

LongitudinalPlanSource = custom.LongitudinalPlanSP.LongitudinalPlanSource


class LongitudinalPlannerSP:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, mpc, profile: DriverProfile = DEFAULT_PROFILE):
    self.events_sp = EventsSP()
    self.resolver = SpeedLimitResolver(profile.speed_limit)
    self.scc = SmartCruiseControl()
    self.resolver = SpeedLimitResolver(profile.speed_limit)
    self.sla = SpeedLimitAssist(CP, CP_SP)
    self.generation = int(model_bundle.generation) if (model_bundle := get_active_bundle()) else None
    self.source = LongitudinalPlanSource.cruise
    self.e2e_alerts_helper = E2EAlertsHelper(profile.green_light)
    self.red_light_alert_helper = RedLightAlertHelper(CP.openpilotLongitudinalControl, profile.red_light)
    self.stop_cue_helper = StopCueHelper(CP.openpilotLongitudinalControl, profile)
    self.over_speed_alert_helper = OverSpeedAlertHelper(profile.over_speed, profile.speed_limit)
    self.accel_boost_sp = AccelBoostSP()
    self.openpilot_longitudinal = CP.openpilotLongitudinalControl
    self._follow_prev = False
    self._follow_offset_prev = 0
    self._follow_class_prev = "none"
    self._follow_feedback_prev = 0

    self.output_v_target = 0.
    self.output_a_target = 0.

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

  def update(self, sm: messaging.SubMaster) -> None:
    if self.accel_boost_sp.update_params():
      self.accel_boost = self.accel_boost_sp if self.accel_boost_sp.enabled and self.openpilot_longitudinal else AccelBoost()

    self.events_sp.clear()
    self.e2e_alerts_helper.update(sm, self.events_sp)
    self.red_light_alert_helper.update(sm, self.events_sp)
    self.stop_cue_helper.update(sm, self.events_sp)
    self.over_speed_alert_helper.update(sm, self.resolver.speed_limit_in_force, self.events_sp, self.resolver.speed_limit_last)
    self.update_speed_limit_follow_events(sm)

  def update_speed_limit_follow_events(self, sm: messaging.SubMaster) -> None:
    """Speed-limit follow (card, speed_limit_follow.py): an alert when it starts, when its first limit arrives, when its offset changes, and
    again when the card drops a tap at the low-limit offset's range (feedback); also while a school-zone limit waits for the driver's SET- tap.
    No alert when the offset changes only because the limit went street <-> low (the low-limit cap: +11 on a 40, +5 on the 25 after it), as
    on every residential street."""
    cs_sp = sm['carStateSP']
    follow = cs_sp.speedLimitFollow and sm['carControl'].enabled
    offset = round(cs_sp.speedLimitFollowOffset)
    limit_class = str(cs_sp.speedLimitFollowClass) if follow else "none"
    feedback = cs_sp.speedLimitFollowFeedback
    offset_changed = offset != self._follow_offset_prev and {self._follow_class_prev, limit_class} != {"street", "low"}
    first_limit = self._follow_class_prev == "none" and limit_class != "none"
    if follow and (not self._follow_prev or first_limit or offset_changed or feedback != self._follow_feedback_prev):
      self.events_sp.add(custom.OnroadEventSP.EventName.speedLimitFollowActive)
    if follow and cs_sp.speedLimitSchoolPending:
      self.events_sp.add(custom.OnroadEventSP.EventName.speedLimitSchoolZone)
    self._follow_prev, self._follow_offset_prev, self._follow_class_prev, self._follow_feedback_prev = follow, offset, limit_class, feedback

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
    resolver.schoolZone = self.resolver.school_zone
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

    pm.send('longitudinalPlanSP', plan_sp_send)
