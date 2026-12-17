"""The longitudinal planner off the messaging stack, for tests and studies: its input messages, a SubMaster stand-in and the GV70 planner."""
import collections

import numpy as np

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile

PLANNER_SERVICES = ("carState", "carControl", "controlsState", "radarState", "modelV2", "selfdriveState", "vehicleParameters", "carStateSP",
                    "liveMapDataSP", "gpsLocation", "selfdriveStateSP")


class FakeSubMaster(dict):
  """The planner's inputs as a dict plus the SubMaster fields it reads: every service alive, updated and valid; recv_time 0 (the speed-limit
  resolver takes the map data as stale); logMonoTime per service (default 0)."""
  def __init__(self, msgs, log_mono_time=None):
    super().__init__(msgs)
    self.logMonoTime = log_mono_time if log_mono_time is not None else collections.defaultdict(int)
    self.recv_time = collections.defaultdict(float)
    self.updated = collections.defaultdict(lambda: True)
    self.valid = collections.defaultdict(lambda: True)
    self.alive = collections.defaultdict(lambda: True)
    self.frame = 0

  def all_checks(self, *a, **k):
    return True


def planner_sm(log_mono_time=None, **msgs) -> FakeSubMaster:
  """The planner's input services (PLANNER_SERVICES), each a default message unless given: planner_sm(carState=cs, modelV2=model)."""
  return FakeSubMaster({s: getattr(messaging.new_message(s), s) for s in PLANNER_SERVICES if s not in msgs} | msgs, log_mono_time)


def fill_model_leads(model, prob=0.0, d_rel=0.0, v_lead=0.0, a_lead=0.0):
  """The model's lead predictions, which the MPC reads (leadsV3[0] / [1]) when the radar lead's modelProb > 0.5: a lead d_rel ahead,
  moving at v_lead with constant a_lead, at every lead prediction time."""
  t = np.asarray(ModelConstants.LEAD_T_IDXS)
  v = np.maximum(v_lead + a_lead * t, 0.0)
  for j, lead in enumerate(model.init('leadsV3', len(ModelConstants.LEAD_T_OFFSETS))):
    lead.prob = float(prob)
    lead.probTime = ModelConstants.LEAD_T_OFFSETS[j]
    lead.t = t.tolist()
    lead.x = (d_rel + v_lead * t + 0.5 * a_lead * t ** 2).tolist()
    lead.v = v.tolist()
    lead.a = [float(a_lead)] * len(t)


def radar_lead(d_rel=0.0, v_lead=0.0, a_lead=0.0, present=False):
  """A radarState lead: a radar track (with modelProb 1) when present."""
  ld = log.RadarState.LeadData.new_message()
  ld.present = present
  ld.dRel, ld.vLead, ld.vLeadK, ld.aLeadK, ld.vRel = float(d_rel), float(v_lead), float(v_lead), float(a_lead), 0.0
  ld.modelProb = 1.0 if present else 0.0
  ld.aLeadTau = 1.5
  ld.radar = present
  return ld


def gv70_planner(profile: DriverProfile = DEFAULT_PROFILE, init_v: float = 0.0, init_a: float = 0.0, signals=None):
  """The GV70's LongitudinalPlanner as plannerd builds it: CarParams as card detects the car (openpilot longitudinal, LFA_ALT, CCNC).
  signals: a map_signals.MapSignals for its wait-for-green lookup, as plannerd runs it (without: no WaitForGreen)."""
  from opendbc.car.hyundai.tests.gv70 import car_params
  from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
  from openpilot.sunnypilot.selfdrive.controls.lib.wait_for_green import WaitForGreen
  CP, CP_SP = car_params()
  planner = LongitudinalPlanner(CP, CP_SP, init_v=init_v, init_a=init_a, profile=profile)
  if signals is not None:
    planner.wait_for_green = WaitForGreen(signals, config=profile.wait_for_green)
  return planner
