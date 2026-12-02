"""Shared fixtures for the GV70 (CCNC LFA_ALT camera SCC) car tests."""
from opendbc.can import CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.carstate import CarState
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, DBC

DBC_NAME = "hyundai_canfd_generated"


def dbc_defaults(msg):
  return dict(CANParser(DBC_NAME, [(msg, 0)], 0).vl[msg])


def car_params(candidate=CAR.GENESIS_GV70_2ND_GEN, alpha_long=True, lfa_alt=True, fingerprint=None, ccnc=True):
  """(CP, CP_SP) of the GV70 as the fingerprint detects it: LFA_ALT (0xCB) and the CCNC messages on the camera bus. A recorded fingerprint
  ({bus: {address: length}}) replaces the minimal one (route replay)."""
  if fingerprint is None:
    fingerprint = gen_empty_fingerprint()
    can = CanBus(None, fingerprint)
    fingerprint[can.ECAN] = {0x1CF: 8}
    fingerprint[can.CAM] = {0x161: 32, 0x162: 32} if ccnc else {}
    if lfa_alt:
      fingerprint[can.CAM][0xCB] = 24
  cp = CarInterface.get_params(candidate, fingerprint, [], alpha_long, False, False)
  return cp, CarInterface.get_params_sp(cp, candidate, fingerprint, [], alpha_long, False, False)


def start_panda(cp, cp_sp):
  """libsafety in the car's own configuration (SP flags with the angle model id, and the car's param)."""
  from opendbc.safety.tests.libsafety import libsafety_py
  safety = libsafety_py.libsafety
  safety.set_current_safety_param_sp(cp_sp.safetyParam)
  safety.set_safety_hooks(structs.CarParams.SafetyModel.hyundaiCanfd, int(cp.safetyConfigs[-1].safetyParam))
  safety.init_tests()
  return safety


def stop_panda(test):
  """tearDown: the redundant safety copies still agree (as SafetyTestBase checks), then no SP param leaks into the next test."""
  from opendbc.safety.tests.common import state_buffer
  from opendbc.safety.tests.libsafety import libsafety_py
  safety = libsafety_py.libsafety
  test.assertFalse(safety.safety_redundancy_fault)
  test.assertEqual(state_buffer("safety_a")[:], state_buffer("safety_b")[:])
  safety.set_current_safety_param_sp(0)


def gv70_controller(alpha_long=True, tweak_sp=None, candidate=CAR.GENESIS_GV70_2ND_GEN):
  """(CP, CP_SP, CarController, CarState); tweak_sp(CP_SP) may change the params before the controller is built."""
  cp, cp_sp = car_params(candidate, alpha_long=alpha_long)
  if tweak_sp is not None:
    tweak_sp(cp_sp)
  return cp, cp_sp, CarController(DBC[cp.carFingerprint], cp, cp_sp), CarState(cp, cp_sp)


# --- replay of a recorded drive through the current code ---

FINGERPRINT_SECONDS = 10.0


def fingerprint(can_events, seconds=FINGERPRINT_SECONDS):
  """card.py's fingerprint: {bus: {address: length}} of the first frames of the drive (buses 0-2). can_events: (logMonoTime, [(address, src,
  dat)]) in log order."""
  fp, t_first = gen_empty_fingerprint(), None
  for ns, frames in can_events:
    t_first = ns if t_first is None else t_first
    if ns - t_first > seconds * 1e9:
      break
    for addr, src, dat in frames:
      if src <= 2:
        fp[src][addr] = len(dat)
  return fp


class _CI:
  @staticmethod
  def get_longitudinal_tuning_sp(CP, CP_SP):
    return CP_SP


def make_interface(params, fp, alpha_long):
  """(CP, CP_SP, CarInterface) of the current code for a recorded fingerprint and recorded params (as card builds them)."""
  from opendbc.sunnypilot.car.interfaces import _initialize_custom_longitudinal_tuning, _initialize_hyundai_steering
  cp, cp_sp = car_params(alpha_long=alpha_long, fingerprint=fp)
  _initialize_custom_longitudinal_tuning(_CI, cp, cp_sp, params)
  _initialize_hyundai_steering(cp, cp_sp, params)
  return cp, cp_sp, CarInterface(cp, cp_sp)


def fill_carcontrol(c, force_lat_off=False):
  """CarControl from a recorded carControl (or any object with its fields); force_lat_off clears latActive."""
  CC = structs.CarControl()
  CC.enabled = bool(c.enabled)
  CC.latActive = bool(c.latActive) and not force_lat_off
  CC.longActive = bool(c.longActive)
  a, k, h = c.actuators, c.cruiseControl, c.hudControl
  CC.actuators.steeringAngleDeg = float(a.steeringAngleDeg)
  CC.actuators.accel = float(a.accel)
  CC.actuators.torque = float(a.torque)
  CC.actuators.curvature = float(a.curvature)
  CC.cruiseControl.cancel = bool(k.cancel)
  CC.cruiseControl.resume = bool(k.resume)
  CC.cruiseControl.override = bool(k.override)
  CC.hudControl.setSpeed = float(h.setSpeed)
  CC.hudControl.speedVisible = bool(h.speedVisible)
  CC.hudControl.leadDistanceBars = int(h.leadDistanceBars)
  return CC


def fill_carcontrol_sp(c):
  """CarControlSP from a recorded carControlSP (None: not logged, defaults)."""
  CC_SP = structs.CarControlSP()
  if c is not None:
    CC_SP.mads.available = bool(c.mads.available)
    CC_SP.mads.enabled = bool(c.mads.enabled)
    CC_SP.mads.active = bool(c.mads.active)
  return CC_SP
