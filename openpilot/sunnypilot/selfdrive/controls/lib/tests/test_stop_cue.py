"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import dataclasses
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import OneShotCue
from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import StopCueHelper, stop_sign_not_slowing, brake_now_needed
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

CFG = DEFAULT_PROFILE.stop_cue
BRAKE_NOW_MIN_SPEED_MS = CFG.brake_now_min_speed_mph * CV.MPH_TO_MS

V = 12.0


def make_helper(**stop_cue):
  """stop_cue: profile keys to replace."""
  profile = dataclasses.replace(DEFAULT_PROFILE, stop_cue=dataclasses.replace(DEFAULT_PROFILE.stop_cue, **stop_cue))
  return StopCueHelper(True, profile)


def frames(t):
  return round(t / DT_MDL)


class TestStopSignNotSlowing(OpenpilotTestCase):
  def test_baseline(self):
    self.assertTrue(stop_sign_not_slowing(True, True, V, 0.0, False))

  def test_each_gate(self):
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False))  # openpilot longitudinal not active
    self.assertFalse(stop_sign_not_slowing(True, False, V, 0.0, False))  # no sign
    self.assertFalse(stop_sign_not_slowing(True, True, CFG.stop_sign_min_speed_mps - 0.1, 0.0, False))  # too slow
    self.assertFalse(stop_sign_not_slowing(True, True, V, -0.6, False))  # already slowing
    self.assertFalse(stop_sign_not_slowing(True, True, V, 0.0, True))  # braking


class TestStopSignLatch(OpenpilotTestCase):
  def test_fires_after_hold_time_only(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    self.assertFalse(any(cue.step(True, True, V) for _ in range(frames(CFG.stop_sign_hold_s) - 1)))
    self.assertTrue(cue.step(True, True, V))

  def test_once_per_sign(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    self.assertEqual(sum(cue.step(True, True, V) for _ in range(frames(9.0))), 1)

  def test_flag_flicker_does_not_refire(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    for _ in range(frames(CFG.stop_sign_hold_s)):
      cue.step(True, True, V)
    # the flag drops for 1 s and returns: still the same sign
    self.assertFalse(any(cue.step(False, False, V) for _ in range(frames(1.0))))
    self.assertFalse(any(cue.step(True, True, V) for _ in range(frames(2.0))))

  def test_rearms_after_flag_clear(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    for _ in range(frames(CFG.stop_sign_hold_s)):
      cue.step(True, True, V)
    for _ in range(frames(CFG.stop_sign_rearm_clear_s)):
      cue.step(False, False, V)
    self.assertEqual(sum(cue.step(True, True, V) for _ in range(frames(CFG.stop_sign_hold_s))), 1)

  def test_rearms_when_car_stops(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    for _ in range(frames(CFG.stop_sign_hold_s)):
      cue.step(True, True, V)
    cue.step(True, True, 0.0)
    self.assertFalse(cue.fired)

  def test_driver_slowing_resets_hold(self):
    cue = OneShotCue(CFG.stop_sign_hold_s, CFG.stop_sign_rearm_clear_s)
    for _ in range(5):
      self.assertFalse(any(cue.step(True, True, V) for _ in range(frames(CFG.stop_sign_hold_s) - 1)))
      self.assertFalse(cue.step(False, True, V))


class TestBrakeNowNeeded(OpenpilotTestCase):
  def args(self, **kw):
    a = dict(long_active=True, v_ego=BRAKE_NOW_MIN_SPEED_MS + 1.0, model_accel=CFG.brake_now_accel_mps2 - 0.5, brake_pressed=False,
             model_should_stop=True, stop_planned=False)
    a.update(kw)
    return a

  def test_baseline(self):
    self.assertTrue(brake_now_needed(**self.args()))

  def test_stop_planned_is_enough(self):
    self.assertTrue(brake_now_needed(**self.args(model_should_stop=False, stop_planned=True)))

  def test_hard_braking_without_stop_source_is_lead_following(self):
    self.assertFalse(brake_now_needed(**self.args(model_should_stop=False, stop_planned=False)))

  def test_each_gate(self):
    self.assertFalse(brake_now_needed(**self.args(long_active=False)))
    self.assertFalse(brake_now_needed(**self.args(v_ego=BRAKE_NOW_MIN_SPEED_MS - 0.1)))
    self.assertFalse(brake_now_needed(**self.args(model_accel=CFG.brake_now_accel_mps2 + 0.1)))
    self.assertFalse(brake_now_needed(**self.args(brake_pressed=True)))

  def test_debounce_and_once(self):
    cue = OneShotCue(CFG.brake_now_hold_s, CFG.brake_now_rearm_clear_s)
    self.assertFalse(any(cue.step(True, True, 15.0) for _ in range(frames(CFG.brake_now_hold_s) - 1)))
    self.assertTrue(cue.step(True, True, 15.0))
    self.assertFalse(any(cue.step(True, True, 15.0) for _ in range(frames(5.0))))


class TestUpdateReadsRealSchema(OpenpilotTestCase):
  @staticmethod
  def sm(sign=True, accel=0.0, long_enabled=True, desired=0.0, should_stop=False, v_ego=V):
    return {'carState': SimpleNamespace(vEgo=v_ego, aEgo=accel, brakePressed=False),
            'carControl': SimpleNamespace(enabled=long_enabled),
            'carStateSP': SimpleNamespace(cameraStopSign=sign),
            'modelV2': SimpleNamespace(action=SimpleNamespace(desiredAcceleration=desired, shouldStop=should_stop))}

  @staticmethod
  def events():
    ev = SimpleNamespace(names=[])
    ev.add = lambda name: ev.names.append(name)
    return ev

  def test_stop_sign_cue_fires_once(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm()
    for _ in range(frames(CFG.stop_sign_hold_s) * 10):
      helper.update(sm, ev, False, True)
    self.assertEqual(len(ev.names), 1)

  def test_no_cue_when_openpilot_longitudinal_off(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(long_enabled=False)
    for _ in range(frames(2.0)):
      helper.update(sm, ev, False, True)
    self.assertEqual(ev.names, [])

  def test_brake_now_fires_for_model_stop(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0)
    for _ in range(frames(CFG.brake_now_hold_s)):
      helper.update(sm, ev, False, True)
    self.assertTrue(helper.brake_now_alert)
    self.assertEqual(len(ev.names), 1)

  def test_brake_now_not_for_lead_braking(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=False, v_ego=18.0)
    for _ in range(frames(2.0)):
      helper.update(sm, ev, False, True)
    self.assertEqual(ev.names, [])

  def test_brake_now_fires_for_the_red_light_helpers_stop(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=False, v_ego=18.0)
    for _ in range(frames(CFG.brake_now_hold_s)):
      helper.update(sm, ev, True, True)
    self.assertTrue(helper.brake_now_alert)

  def test_red_light_alert_param_off_silences_both(self):
    helper = make_helper()
    ev = self.events()
    for _ in range(frames(2.0)):
      helper.update(self.sm(), ev, False, False)
      helper.update(self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0), ev, False, False)
    self.assertEqual(ev.names, [])

  def test_profile_timers_reach_the_cues(self):
    helper = make_helper(stop_sign_hold_s=1.0, stop_sign_rearm_clear_s=2.0)
    ev = self.events()
    fired = [helper.update(self.sm(), ev, False, True) or helper.stop_sign_alert for _ in range(frames(1.0))]
    self.assertEqual(fired.index(True), frames(1.0) - 1)
    for _ in range(frames(2.0)):  # the sign flag off for the profile's 2 s re-arms the cue
      helper.update(self.sm(sign=False), ev, False, True)
    self.assertTrue(any(helper.update(self.sm(), ev, False, True) or helper.stop_sign_alert for _ in range(frames(1.0))))

    helper = make_helper(brake_now_hold_s=0.8)
    sm = self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0)
    fired = [helper.update(sm, ev, False, True) or helper.brake_now_alert for _ in range(frames(0.8))]
    self.assertEqual(fired.index(True), frames(0.8) - 1)
