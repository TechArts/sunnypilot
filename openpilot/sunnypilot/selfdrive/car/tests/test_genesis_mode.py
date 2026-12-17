from types import SimpleNamespace

from opendbc.car import structs
from openpilot.common.params import Params
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.genesis_mode import GenesisModeButton, RELEASE_TIME
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

GearShifter = structs.CarState.GearShifter
HOLD_FRAMES = round(DEFAULT_PROFILE.wheel_button.hold_s / DT_CTRL)
RELEASE_FRAMES = round(RELEASE_TIME / DT_CTRL)
GV70 = SimpleNamespace(carFingerprint="GENESIS_GV70_2ND_GEN")


def cs(gear=GearShifter.park, v=0.0):
  return SimpleNamespace(gearShifter=gear, vEgo=v)


def hold(btn, frames, state=None, engaged=False):
  return [btn.update(True, state or cs(), engaged) for _ in range(frames)]


def release(btn, frames=RELEASE_FRAMES):
  for _ in range(frames):
    btn.update(False, cs(), False)


def armed(params, CP=GV70):
  btn = GenesisModeButton(CP, params)
  release(btn)
  return btn


class TestGenesisModeButton(OpenpilotTestCase):
  def setup_method(self):
    self.params = Params()
    self.params.put_bool("OpenpilotEnabledToggle", True, block=True)
    self.params.put_bool("ControlsReady", True, block=True)
    self.btn = armed(self.params)

  def state(self):
    return self.params.get_bool("OpenpilotEnabledToggle"), self.params.get_bool("OnroadCycleRequested"), self.params.get("ControlsReady")

  def test_long_press_in_park_switches_once(self):
    res = hold(self.btn, HOLD_FRAMES + 200)
    assert res.count(True) == 1 and res.index(True) == HOLD_FRAMES - 1
    # ControlsReady removed so pandad cannot re-apply the old CarParams (relay closed) after the onroad cycle
    assert self.state() == (False, True, None)

  def test_short_press_does_nothing(self):
    hold(self.btn, HOLD_FRAMES - 2)
    release(self.btn)
    hold(self.btn, HOLD_FRAMES - 2)
    assert self.state()[:2] == (True, False)

  def test_second_hold_switches_back(self):
    hold(self.btn, HOLD_FRAMES)
    release(self.btn)
    hold(self.btn, HOLD_FRAMES)
    assert self.params.get_bool("OpenpilotEnabledToggle")

  def test_held_through_restart_does_not_switch_back(self):
    """A new card (after the onroad cycle) must not count a button still held from the switch."""
    hold(self.btn, HOLD_FRAMES)
    new = GenesisModeButton(GV70, self.params)
    release(new, 20)  # SWRC_01 not arrived yet / one stale gap: reads released briefly
    assert not any(hold(new, HOLD_FRAMES * 2))
    release(new)
    assert any(hold(new, HOLD_FRAMES))

  def test_entering_while_driving_not_engaged(self):
    assert any(hold(self.btn, HOLD_FRAMES, cs(GearShifter.drive, v=30.0)))
    assert self.state() == (False, True, None)

  def test_engaged_never_switches(self):
    for state in (cs(), cs(GearShifter.drive, v=30.0)):
      btn = armed(self.params)
      assert not any(hold(btn, HOLD_FRAMES * 2, state, engaged=True))
    assert self.params.get_bool("OpenpilotEnabledToggle")

  def test_leaving_only_in_park_at_standstill(self):
    self.params.put_bool("OpenpilotEnabledToggle", False, block=True)
    for state in (cs(GearShifter.drive), cs(v=0.5), cs(GearShifter.drive, v=30.0)):
      btn = armed(self.params)
      assert not any(hold(btn, HOLD_FRAMES * 2, state))
    assert not self.params.get_bool("OpenpilotEnabledToggle")
    assert any(hold(armed(self.params), HOLD_FRAMES))
    assert self.params.get_bool("OpenpilotEnabledToggle")

  def test_engaging_during_hold_blocks_until_release(self):
    hold(self.btn, HOLD_FRAMES // 2)
    self.btn.update(True, cs(), True)
    assert not any(hold(self.btn, HOLD_FRAMES * 2))  # not engaged again, same hold
    release(self.btn)
    assert any(hold(self.btn, HOLD_FRAMES))

  def test_leaving_park_during_return_hold_blocks_until_release(self):
    self.params.put_bool("OpenpilotEnabledToggle", False, block=True)
    btn = armed(self.params)
    hold(btn, HOLD_FRAMES // 2)
    btn.update(True, cs(GearShifter.drive), False)
    assert not any(hold(btn, HOLD_FRAMES * 2))  # back in Park, same hold
    release(btn)
    assert any(hold(btn, HOLD_FRAMES))
    assert self.params.get_bool("OpenpilotEnabledToggle")

  def test_other_cars_inactive(self):
    btn = armed(self.params, SimpleNamespace(carFingerprint="HYUNDAI_IONIQ_5"))
    assert not any(hold(btn, HOLD_FRAMES * 2))
