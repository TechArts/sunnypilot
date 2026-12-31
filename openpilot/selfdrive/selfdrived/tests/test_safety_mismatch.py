from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.selfdrive.selfdrived.selfdrived import panda_safety_mismatch

SafetyModel = car.CarParams.SafetyModel


def make_cp():
  return car.CarParams(safetyConfigs=[car.CarParams.SafetyConfig(safetyModel=SafetyModel.hyundaiCanfd, safetyParam=12)])


def make_ps(model, param, ignition_line=False, ignition_can=False):
  ps = log.PandaState.new_message()
  ps.safetyModel = model
  ps.safetyParam = param
  ps.ignitionLine = ignition_line
  ps.ignitionCan = ignition_can
  return ps


def test_engine_off_panda_shutdown_is_not_a_mismatch():
  # route 188 21:27: ignition off, panda falls to noOutput while selfdrived is still running
  assert not panda_safety_mismatch(make_ps(SafetyModel.noOutput, 0), 0, make_cp())
  assert not panda_safety_mismatch(make_ps(SafetyModel.silent, 0), 0, make_cp())


def test_wrong_safety_with_ignition_on_is_a_mismatch():
  CP = make_cp()
  assert panda_safety_mismatch(make_ps(SafetyModel.noOutput, 0, ignition_line=True), 0, CP)
  assert panda_safety_mismatch(make_ps(SafetyModel.noOutput, 0, ignition_can=True), 0, CP)
  assert panda_safety_mismatch(make_ps(SafetyModel.hyundaiCanfd, 0, ignition_line=True), 0, CP)


def test_ignition_off_with_a_car_safety_model_still_checked():
  CP = make_cp()
  assert panda_safety_mismatch(make_ps(SafetyModel.hyundai, 12), 0, CP)
  assert not panda_safety_mismatch(make_ps(SafetyModel.hyundaiCanfd, 12), 0, CP)


def test_extra_panda_must_be_silent():
  CP = make_cp()
  assert panda_safety_mismatch(make_ps(SafetyModel.hyundaiCanfd, 0, ignition_line=True), 1, CP)
  assert not panda_safety_mismatch(make_ps(SafetyModel.silent, 0, ignition_line=True), 1, CP)
