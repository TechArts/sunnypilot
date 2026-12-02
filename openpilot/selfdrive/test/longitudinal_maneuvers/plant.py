#!/usr/bin/env python3
import collections
import time
import numpy as np

from openpilot.cereal import log
import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import Ratekeeper, DT_MDL, DT_CTRL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.modeld.constants import ModelConstants
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile
from openpilot.selfdrive.controls.radard import _LEAD_ACCEL_TAU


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


class Plant:
  messaging_initialized = False

  def __init__(self, lead_relevancy=False, speed=0.0, distance_lead=2.0,
               enabled=True, only_lead2=False, only_radar=False, personality=0, force_decel=False,
               actuator_delivery=1.0, actuator_lag=0.0, car='honda', use_long_control=False, profile: DriverProfile = DEFAULT_PROFILE):
    self.rate = 1. / DT_MDL

    if not Plant.messaging_initialized:
      Plant.radar = messaging.pub_sock('radarState')
      Plant.controls_state = messaging.pub_sock('controlsState')
      Plant.selfdrive_state = messaging.pub_sock('selfdriveState')
      Plant.car_state = messaging.pub_sock('carState')
      Plant.plan = messaging.sub_sock('longitudinalPlan')
      Plant.messaging_initialized = True

    self.v_lead_prev = 0.0

    self.distance = 0.
    self.speed = speed
    self.should_stop = False
    self.acceleration = 0.0

    # lead car
    self.lead_relevancy = lead_relevancy
    self.distance_lead = distance_lead
    self.enabled = enabled
    self.only_lead2 = only_lead2
    self.only_radar = only_radar
    self.personality = personality
    self.force_decel = force_decel
    # optional actuator model: the car delivers `actuator_delivery` x the requested decel (accel requests pass
    # through unchanged), then a first-order lag with time constant `actuator_lag` s. Defaults = ideal car.
    self.actuator_delivery = actuator_delivery
    self.actuator_lag = actuator_lag
    # opt-in: run the real LongControl on the planner output (as controlsd does) before the actuator model
    self.use_long_control = use_long_control

    self.rk = Ratekeeper(self.rate, print_delay_threshold=100.0)
    self.ts = 1. / self.rate
    time.sleep(0.1)
    self.sm = messaging.SubMaster(['longitudinalPlan'])

    self.car = car
    if car == 'gv70':
      from opendbc.car.hyundai.values import CAR
      from opendbc.car.hyundai.interface import CarInterface
      model = CAR.GENESIS_GV70_2ND_GEN
    else:
      from opendbc.car.honda.values import CAR
      from opendbc.car.honda.interface import CarInterface
      model = CAR.HONDA_CIVIC

    CP = CarInterface.get_non_essential_params(model)
    CP_SP = CarInterface.get_non_essential_params_sp(CP, model)
    if car == 'gv70':
      # not set by the non-essential params; without it the planner resets its speed state every step
      CP.openpilotLongitudinalControl = True
    self.CP = CP
    self.CP_SP = CP_SP
    if use_long_control:
      from openpilot.selfdrive.controls.lib.longcontrol import LongControl
      self.long_control = LongControl(CP, CP_SP)
    self.planner = LongitudinalPlanner(CP, CP_SP, init_v=self.speed, profile=profile)

  @property
  def current_time(self):
    return float(self.rk.frame) / self.rate

  def step(self, v_lead=0.0, prob_lead=1.0, v_cruise=50.):
    # ******** publish a fake model going straight and fake calibration ********
    # note that this is worst case for MPC, since model will delay long mpc by one time step
    radar = messaging.new_message('radarState')
    control = messaging.new_message('controlsState')
    ss = messaging.new_message('selfdriveState')
    car_state = messaging.new_message('carState')
    model = messaging.new_message('modelV2')
    car_state_sp = messaging.new_message('carStateSP')
    live_map_data_sp = messaging.new_message('liveMapDataSP')
    gps_data = messaging.new_message('gpsLocation')
    car_control = messaging.new_message('carControl')
    vehicle_params = messaging.new_message('vehicleParameters')
    a_lead = (v_lead - self.v_lead_prev)/self.ts
    self.v_lead_prev = v_lead

    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
      if self.only_radar:
        status = True
      elif prob_lead > .5:
        status = True
      else:
        status = False
    else:
      d_rel = 200.
      v_rel = 0.
      prob_lead = 0.0
      status = False

    lead = log.RadarState.LeadData.new_message()
    lead.dRel = float(d_rel)
    lead.yRel = 0.0
    lead.vRel = float(v_rel)
    lead.vLead = float(v_lead)
    lead.vLeadK = float(v_lead)
    lead.aLeadK = float(a_lead)
    # TODO use real radard logic for this
    lead.aLeadTau = float(_LEAD_ACCEL_TAU)
    lead.present = status
    lead.modelProb = float(prob_lead)
    lead.radar = True
    if not self.only_lead2:
      radar.radarState.leadOne = lead
    radar.radarState.leadTwo = lead

    # Simulate model predicting slightly faster speed
    # this is to ensure lead policy is effective when model
    # does not predict slowdown
    position = log.XYZTData.new_message()
    position.x = [float(x) for x in (self.speed + 0.5) * np.array(ModelConstants.T_IDXS)]
    position.t = [float(t) for t in ModelConstants.T_IDXS]  # AccelBoost reads the plan's average speed x[-1] / t[-1]
    model.modelV2.position = position
    model.modelV2.action.desiredAcceleration = float(self.acceleration + 0.5)
    velocity = log.XYZTData.new_message()
    velocity.x = [float(x) for x in (self.speed + 0.5) * np.ones_like(ModelConstants.T_IDXS)]
    velocity.x[0] = float(self.speed) # always start at current speed
    model.modelV2.velocity = velocity
    acceleration = log.XYZTData.new_message()
    acceleration.x = [float(x) for x in np.zeros_like(ModelConstants.T_IDXS)]
    model.modelV2.acceleration = acceleration
    # the model sees the same lead (constant speed) when the radar lead is one it is confident in
    fill_model_leads(model.modelV2, prob_lead if status else 0.0, d_rel, v_lead)

    control.controlsState.longControlState = LongCtrlState.pid if self.enabled else LongCtrlState.off
    ss.selfdriveState.personality = self.personality
    control.controlsState.forceDecel = self.force_decel
    car_state.carState.vEgo = float(self.speed)
    car_state.carState.standstill = bool(self.speed < 0.01)
    if self.car == 'gv70':
      car_state.carState.aEgo = float(self.acceleration)
    car_state.carState.vCruise = float(v_cruise * 3.6)

    # ******** get controlsState messages for plotting ***
    sm = FakeSubMaster({'radarState': radar.radarState,
                   'carState': car_state.carState,
                   'carControl': car_control.carControl,
                   'controlsState': control.controlsState,
                   'selfdriveState': ss.selfdriveState,
                   'modelV2': model.modelV2,
                   'carStateSP': car_state_sp.carStateSP,
                   'liveMapDataSP': live_map_data_sp.liveMapDataSP,
                   'gpsLocation': gps_data.gpsLocation,
                   'vehicleParameters': vehicle_params.vehicleParameters})
    self.planner.update(sm)
    self.requested_acceleration = self.planner.output_a_target
    if self.use_long_control:
      from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX
      CS = messaging.new_message('carState').carState
      CS.vEgo = float(self.speed)
      CS.aEgo = float(self.acceleration)
      CS.standstill = bool(self.speed < 0.01)
      CS.brakePressed = False
      for _ in range(round(self.ts / DT_CTRL)):  # controlsd runs at 100 Hz, the planner at 20 Hz
        self.requested_acceleration = self.long_control.update(True, CS, self.planner.output_a_target,
                                                               self.planner.output_should_stop, (ACCEL_MIN, ACCEL_MAX))
    elif self.planner.output_should_stop:
      self.requested_acceleration = min(-0.5, self.requested_acceleration)
    if self.actuator_delivery == 1.0 and self.actuator_lag == 0.0:
      self.acceleration = self.requested_acceleration
    else:
      a_target = self.requested_acceleration * (self.actuator_delivery if self.requested_acceleration < 0 else 1.0)
      self.acceleration += (a_target - self.acceleration) * self.ts / (self.actuator_lag + self.ts)
    self.speed = self.speed + self.acceleration * self.ts
    self.should_stop = self.planner.output_should_stop
    fcw = self.planner.fcw
    self.distance_lead = self.distance_lead + v_lead * self.ts

    # ******** run the car ********
    #print(self.distance, speed)
    if self.speed <= 0:
      self.speed = 0
      self.acceleration = 0
    self.distance = self.distance + self.speed * self.ts

    # *** radar model ***
    if self.lead_relevancy:
      d_rel = np.maximum(0., self.distance_lead - self.distance)
      v_rel = v_lead - self.speed
    else:
      d_rel = 200.
      v_rel = 0.

    # print at 5hz
    # if (self.rk.frame % (self.rate // 5)) == 0:
    #   print("%2.2f sec   %6.2f m  %6.2f m/s  %6.2f m/s2   lead_rel: %6.2f m  %6.2f m/s"
    #         % (self.current_time, self.distance, self.speed, self.acceleration, d_rel, v_rel))


    # ******** update prevs ********
    self.rk.monitor_time()

    return {
      "distance": self.distance,
      "speed": self.speed,
      "acceleration": self.acceleration,
      "should_stop": self.should_stop,
      "distance_lead": self.distance_lead,
      "fcw": fcw,
      "requested_acceleration": self.requested_acceleration,
      "v_planner": float(self.planner.v_desired_filter.x),
    }

# simple engage in standalone mode
def plant_thread():
  plant = Plant()
  while 1:
    plant.step()


if __name__ == "__main__":
  plant_thread()
