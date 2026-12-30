"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The cluster cue: which e2e alert of the planner (RedLightAlertHelper, E2EAlertsHelper) controlsd asks the car to show
(CarControlSP.clusterAlert, latched and drawn by opendbc's cluster_alert.py / ccnc.py), and the UI bookmarks.
"""
from openpilot.cereal import messaging, custom


def fired_e2e_alert(sm: messaging.SubMaster) -> custom.CarControlSP.ClusterAlert:
  """The e2e alert the newest longitudinalPlanSP raised, as the cluster shows it: red (red light) wins over green (green light, lead depart).
  One-shot: the planner raises each alert for a single message (the car controller latches it), so a stale message is none."""
  if not sm.updated['longitudinalPlanSP']:
    return custom.CarControlSP.ClusterAlert.none
  e2e_alerts = sm['longitudinalPlanSP'].e2eAlerts
  if e2e_alerts.redLightAlert:
    return custom.CarControlSP.ClusterAlert.red
  if e2e_alerts.greenLightAlert or e2e_alerts.leadDepartAlert:
    return custom.CarControlSP.ClusterAlert.green
  return custom.CarControlSP.ClusterAlert.none
